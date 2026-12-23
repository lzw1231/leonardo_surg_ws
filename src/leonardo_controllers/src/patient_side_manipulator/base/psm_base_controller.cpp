#include "leonardo_controllers/patient_side_manipulator/base/psm_base_controller.hpp"

#include <array>
#include <cmath>
#include <exception>
#include <pluginlib/class_list_macros.hpp>
#include <utility>

namespace leonardo_controllers {

namespace {

constexpr std::array<const char *, PSMBaseController::DATA_SIZE> DATA_INTERFACE_NAMES = {
    "x", "y", "z", "roll", "pitch", "yaw", "gripper"};

} // namespace

PSMBaseController::PSMBaseController(std::string device_name, std::size_t message_offset,
                                     std::string hardware_component_name)
    : device_name_(std::move(device_name)), message_offset_(message_offset),
      hardware_component_name_(std::move(hardware_component_name)) {}

PSMBaseController::CallbackReturn PSMBaseController::on_init() {

    try {
        auto_declare<std::string>("teleop_command_topic", "/leonardo/teleop/teleop_command");

    } catch (const std::exception &exception) {

        RCLCPP_ERROR(get_node()->get_logger(), "%s 参数声明失败：%s", device_name_.c_str(), exception.what());

        return CallbackReturn::ERROR;
    }

    return CallbackReturn::SUCCESS;
}

PSMBaseController::CallbackReturn PSMBaseController::on_configure(const rclcpp_lifecycle::State & /*previous_state*/) {

    try {
        teleop_command_topic_ = get_node()->get_parameter("teleop_command_topic").as_string();

        if (teleop_command_topic_.empty()) {

            RCLCPP_ERROR(get_node()->get_logger(), "%s 的 teleop_command_topic 不能为空。", device_name_.c_str());

            return CallbackReturn::ERROR;
        }

        // 确保七维数据完全位于消息数据区间内。
        if (message_offset_ + DATA_SIZE > MESSAGE_DATA_SIZE - 1U) {

            RCLCPP_ERROR(get_node()->get_logger(), "%s 的消息数据区间越界：offset=%zu。", device_name_.c_str(),
                         message_offset_);

            return CallbackReturn::ERROR;
        }

        TopicSnapshot initial;
        initial.command_data.fill(INVALID_VALUE);
        initial.received = false;

        topic_buffer_.writeFromNonRT(initial);

        teleop_command_subscription_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
            teleop_command_topic_, rclcpp::QoS(1).reliable().durability_volatile(),
            [this](const std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) { topic_callback(msg); });

    } catch (const std::exception &exception) {

        RCLCPP_ERROR(get_node()->get_logger(), "%s 配置失败：%s", device_name_.c_str(), exception.what());

        teleop_command_subscription_.reset();

        return CallbackReturn::ERROR;
    }

    RCLCPP_INFO(get_node()->get_logger(), "%s 遥操作控制器配置完成，订阅话题：%s，数据起始索引：%zu，硬件组件：%s。",
                device_name_.c_str(), teleop_command_topic_.c_str(), message_offset_, hardware_component_name_.c_str());

    return CallbackReturn::SUCCESS;
}

PSMBaseController::CallbackReturn PSMBaseController::on_activate(const rclcpp_lifecycle::State & /*previous_state*/) {

    if (command_interfaces_.size() != DATA_SIZE) {

        RCLCPP_ERROR(get_node()->get_logger(), "%s 命令接口数量错误：command=%zu，应为 7。", device_name_.c_str(),
                     command_interfaces_.size());

        return CallbackReturn::ERROR;
    }

    write_nan_commands();

    return CallbackReturn::SUCCESS;
}

PSMBaseController::CallbackReturn PSMBaseController::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {

    write_nan_commands();

    return CallbackReturn::SUCCESS;
}

PSMBaseController::CallbackReturn PSMBaseController::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/) {

    teleop_command_subscription_.reset();

    TopicSnapshot empty;
    empty.command_data.fill(INVALID_VALUE);
    empty.received = false;

    topic_buffer_.writeFromNonRT(empty);

    return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration PSMBaseController::command_interface_configuration() const {

    controller_interface::InterfaceConfiguration config;

    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    config.names.reserve(DATA_SIZE);

    for (const char *name : DATA_INTERFACE_NAMES) {

        config.names.push_back(hardware_component_name_ + "/" + name);
    }

    return config;
}

controller_interface::InterfaceConfiguration PSMBaseController::state_interface_configuration() const {

    controller_interface::InterfaceConfiguration config;

    // 不再申请硬件状态接口。
    config.type = controller_interface::interface_configuration_type::NONE;

    return config;
}

void PSMBaseController::topic_callback(const std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {

    if (!msg || msg->data.size() != MESSAGE_DATA_SIZE) {

        RCLCPP_WARN(get_node()->get_logger(), "%s 收到长度无效的遥操作消息，要求 29 个元素。", device_name_.c_str());

        return;
    }

    TopicSnapshot snapshot;
    snapshot.received = true;

    // 直接提取当前设备对应的七维数据。
    for (std::size_t i = 0; i < DATA_SIZE; ++i) {

        snapshot.command_data[i] = msg->data[message_offset_ + i];
    }

    topic_buffer_.writeFromNonRT(snapshot);
}

void PSMBaseController::write_nan_commands() {

    if (command_interfaces_.size() != DATA_SIZE) {
        return;
    }

    for (std::size_t i = 0; i < DATA_SIZE; ++i) {

        command_interfaces_[i].set_value(INVALID_VALUE);
    }
}

controller_interface::return_type PSMBaseController::update(const rclcpp::Time & /*time*/,
                                                            const rclcpp::Duration & /*period*/) {

    if (command_interfaces_.size() != DATA_SIZE) {
        return controller_interface::return_type::ERROR;
    }

    const TopicSnapshot *snapshot = topic_buffer_.readFromRT();

    if (snapshot == nullptr || !snapshot->received) {

        write_nan_commands();

        return controller_interface::return_type::OK;
    }

    // 直接写入硬件命令接口，不进行任何位置补偿。
    for (std::size_t i = 0; i < DATA_SIZE; ++i) {

        const double value = snapshot->command_data[i];

        command_interfaces_[i].set_value(std::isfinite(value) ? value : INVALID_VALUE);
    }

    return controller_interface::return_type::OK;
}

} // namespace leonardo_controllers
