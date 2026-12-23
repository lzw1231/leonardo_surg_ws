#include "leonardo_controllers/endoscopic_camera_manipulator/ecm1_controller.hpp"

#include <array>
#include <cmath>
#include <exception>
#include <pluginlib/class_list_macros.hpp>
#include <string>

namespace leonardo_controllers {

namespace {

constexpr std::array<const char *, ECM1Controller::DATA_SIZE> ECM_DATA_INTERFACE_NAMES = {
    "x", "y", "z", "roll", "pitch", "yaw", "gripper"};

} // namespace

ECM1Controller::CallbackReturn ECM1Controller::on_init() {
    try {
        auto_declare<std::string>("teleop_command_topic", "/leonardo/teleop/teleop_command");

    } catch (const std::exception &exception) {
        RCLCPP_ERROR(get_node()->get_logger(), "ECM1 参数声明失败：%s", exception.what());

        return CallbackReturn::ERROR;
    }

    return CallbackReturn::SUCCESS;
}

ECM1Controller::CallbackReturn ECM1Controller::on_configure(const rclcpp_lifecycle::State & /*previous_state*/) {

    try {
        teleop_command_topic_ = get_node()->get_parameter("teleop_command_topic").as_string();

        if (teleop_command_topic_.empty()) {
            RCLCPP_ERROR(get_node()->get_logger(), "ECM1 的 teleop_command_topic 不能为空。");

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
        RCLCPP_ERROR(get_node()->get_logger(), "ECM1 配置失败：%s", exception.what());

        teleop_command_subscription_.reset();

        return CallbackReturn::ERROR;
    }

    RCLCPP_INFO(get_node()->get_logger(), "ECM1 遥操作控制器配置完成，订阅话题：%s。", teleop_command_topic_.c_str());

    return CallbackReturn::SUCCESS;
}

ECM1Controller::CallbackReturn ECM1Controller::on_activate(const rclcpp_lifecycle::State & /*previous_state*/) {

    if (command_interfaces_.size() != DATA_SIZE) {
        RCLCPP_ERROR(get_node()->get_logger(), "ECM1 命令接口数量错误：command=%zu，应为 7。",
                     command_interfaces_.size());

        return CallbackReturn::ERROR;
    }

    write_nan_commands();

    return CallbackReturn::SUCCESS;
}

ECM1Controller::CallbackReturn ECM1Controller::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {

    write_nan_commands();

    return CallbackReturn::SUCCESS;
}

ECM1Controller::CallbackReturn ECM1Controller::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/) {

    teleop_command_subscription_.reset();

    TopicSnapshot empty;
    empty.command_data.fill(INVALID_VALUE);
    empty.received = false;

    topic_buffer_.writeFromNonRT(empty);

    return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration ECM1Controller::command_interface_configuration() const {

    controller_interface::InterfaceConfiguration config;

    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    config.names.reserve(DATA_SIZE);

    for (const char *name : ECM_DATA_INTERFACE_NAMES) {
        config.names.push_back(std::string("ecm1_teleop_data/") + name);
    }

    return config;
}

controller_interface::InterfaceConfiguration ECM1Controller::state_interface_configuration() const {

    controller_interface::InterfaceConfiguration config;

    config.type = controller_interface::interface_configuration_type::NONE;

    return config;
}

void ECM1Controller::topic_callback(const std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {

    if (!msg || msg->data.size() != MESSAGE_DATA_SIZE) {
        RCLCPP_WARN(get_node()->get_logger(), "ECM1 收到长度无效的遥操作消息，要求 29 个元素。");

        return;
    }

    TopicSnapshot snapshot;
    snapshot.received = true;

    for (std::size_t i = 0; i < DATA_SIZE; ++i) {
        snapshot.command_data[i] = msg->data[DATA_OFFSET + i];
    }

    topic_buffer_.writeFromNonRT(snapshot);
}

void ECM1Controller::write_nan_commands() {

    if (command_interfaces_.size() != DATA_SIZE) {
        return;
    }

    for (std::size_t i = 0; i < DATA_SIZE; ++i) {
        command_interfaces_[i].set_value(INVALID_VALUE);
    }
}

controller_interface::return_type ECM1Controller::update(const rclcpp::Time & /*time*/,
                                                         const rclcpp::Duration & /*period*/) {

    if (command_interfaces_.size() != DATA_SIZE) {
        return controller_interface::return_type::ERROR;
    }

    const TopicSnapshot *snapshot = topic_buffer_.readFromRT();

    if (snapshot == nullptr || !snapshot->received) {
        write_nan_commands();

        return controller_interface::return_type::OK;
    }

    // 直接将接收到的七维数据写入硬件命令接口。
    for (std::size_t i = 0; i < DATA_SIZE; ++i) {

        const double value = snapshot->command_data[i];

        command_interfaces_[i].set_value(std::isfinite(value) ? value : INVALID_VALUE);
    }

    return controller_interface::return_type::OK;
}

} // namespace leonardo_controllers

PLUGINLIB_EXPORT_CLASS(leonardo_controllers::ECM1Controller, controller_interface::ControllerInterface)
