
#include "leonardo_hardware/patient_side_manipulator/base/psm_base_hardware_interface.hpp"

#include <algorithm>
#include <exception>
#include <memory>
#include <mutex>
#include <utility>

namespace leonardo_hardware {

namespace {

/**
 * @brief 获取进程内共享的 CAN 管理器。
 *
 * 使用 weak_ptr 保存共享管理器的非拥有引用。
 *
 * 第一个 PSM 激活时：
 * - 创建 CanManager；
 * - 打开 CAN 总线；
 * - 返回共享管理器。
 *
 * 后续 PSM 激活时：
 * - 直接复用已有 CanManager；
 * - 不重复配置和打开 CAN 总线。
 *
 * 当所有 PSM 均释放共享管理器后：
 * - CanManager 自动析构；
 * - 关闭 CAN 总线。
 */
std::shared_ptr<can::CanManager> acquire_shared_can_manager() {

    static std::mutex manager_mutex;
    static std::weak_ptr<can::CanManager> weak_manager;

    std::lock_guard<std::mutex> lock(manager_mutex);

    // 如果共享管理器仍然存在，则直接复用。
    if (auto manager = weak_manager.lock()) {
        return manager;
    }

    // 创建新的共享 CAN 管理器。
    auto manager = std::make_shared<can::CanManager>();

    // 初始化并打开 CAN 总线。
    // 初始化失败时异常向上传递，不保存无效实例。
    manager->open();

    weak_manager = manager;

    return manager;
}

} // namespace

const std::vector<std::string> PSMBaseHardwareInterface::GPIO_INTERFACE_NAMES = {"x",     "y",   "z",      "roll",
                                                                                 "pitch", "yaw", "gripper"};

PSMBaseHardwareInterface::PSMBaseHardwareInterface(std::vector<std::string> joint_names, std::string gpio_name,
                                                   can::CanChannel can_channel, std::uint32_t can_id)
    : joint_names_(std::move(joint_names)), gpio_name_(std::move(gpio_name)), can_channel_(can_channel),
      can_id_(can_id) {}

hardware_interface::CallbackReturn PSMBaseHardwareInterface::on_init(const hardware_interface::HardwareInfo &info) {

    // 执行 ros2_control 基类初始化。
    if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {

        RCLCPP_ERROR(rclcpp::get_logger("PSMBaseHardwareInterface"), "PSM 硬件接口基类初始化失败。");

        return hardware_interface::CallbackReturn::ERROR;
    }

    // 校验 URDF 中的机械关节和 GPIO 配置。
    if (!validate_hardware_info(info)) {

        RCLCPP_ERROR(rclcpp::get_logger("PSMBaseHardwareInterface"),
                     "PSM 硬件接口初始化失败，URDF 配置与硬件接口要求不一致。");

        return hardware_interface::CallbackReturn::ERROR;
    }

    // 初始化机械关节命令和状态缓存。
    joint_position_commands_.assign(joint_names_.size(), 0.0);

    joint_position_states_.assign(joint_names_.size(), 0.0);

    // 初始化遥操作 GPIO 命令和状态缓存。
    teleop_commands_.assign(GPIO_INTERFACE_COUNT, 0.0);

    teleop_states_.assign(GPIO_INTERFACE_COUNT, 0.0);

    RCLCPP_INFO(rclcpp::get_logger("PSMBaseHardwareInterface"), "PSM 硬件接口初始化完成：%s。", gpio_name_.c_str());

    RCLCPP_INFO(rclcpp::get_logger("PSMBaseHardwareInterface"), "机械关节数量：%zu，遥操作 GPIO 接口数量：%zu。",
                joint_names_.size(), GPIO_INTERFACE_COUNT);

    RCLCPP_INFO(rclcpp::get_logger("PSMBaseHardwareInterface"), "CAN 配置：通道=%s，CAN ID=0x%03X。",
                can_channel_ == can::CanChannel::CAN0 ? "can0" : "can1", can_id_);

    return hardware_interface::CallbackReturn::SUCCESS;
}

bool PSMBaseHardwareInterface::validate_hardware_info(const hardware_interface::HardwareInfo &info) const {

    // 检查机械关节数量。
    if (info.joints.size() != joint_names_.size()) {

        RCLCPP_ERROR(rclcpp::get_logger("PSMBaseHardwareInterface"), "机械关节数量错误：期望 %zu，实际 %zu。",
                     joint_names_.size(), info.joints.size());

        return false;
    }

    // 逐一检查 URDF 中的机械关节。
    for (const auto &expected_name : joint_names_) {

        const auto joint_it = std::find_if(info.joints.begin(), info.joints.end(),
                                           [&expected_name](const auto &joint) { return joint.name == expected_name; });

        if (joint_it == info.joints.end()) {

            RCLCPP_ERROR(rclcpp::get_logger("PSMBaseHardwareInterface"), "URDF 中缺少机械关节：%s。",
                         expected_name.c_str());

            return false;
        }

        // 检查 position 命令接口。
        const bool has_position_command = std::any_of(
            joint_it->command_interfaces.begin(), joint_it->command_interfaces.end(),
            [](const auto &interface_info) { return interface_info.name == hardware_interface::HW_IF_POSITION; });

        // 检查 position 状态接口。
        const bool has_position_state = std::any_of(
            joint_it->state_interfaces.begin(), joint_it->state_interfaces.end(),
            [](const auto &interface_info) { return interface_info.name == hardware_interface::HW_IF_POSITION; });

        if (!has_position_command || !has_position_state) {

            RCLCPP_ERROR(rclcpp::get_logger("PSMBaseHardwareInterface"), "关节 %s 缺少 position 命令接口或状态接口。",
                         expected_name.c_str());

            return false;
        }
    }

    // 当前每个 PSM 必须且只能包含一组遥操作 GPIO。
    if (info.gpios.size() != 1) {

        RCLCPP_ERROR(rclcpp::get_logger("PSMBaseHardwareInterface"), "GPIO 数量错误：期望 1，实际 %zu。",
                     info.gpios.size());

        return false;
    }

    const auto &gpio = info.gpios.front();

    // 检查 GPIO 名称。
    if (gpio.name != gpio_name_) {

        RCLCPP_ERROR(rclcpp::get_logger("PSMBaseHardwareInterface"), "GPIO 名称错误：期望 %s，实际 %s。",
                     gpio_name_.c_str(), gpio.name.c_str());

        return false;
    }

    // 检查七个 GPIO 命令接口和状态接口。
    for (const auto &interface_name : GPIO_INTERFACE_NAMES) {

        const bool has_command = std::any_of(
            gpio.command_interfaces.begin(), gpio.command_interfaces.end(),
            [&interface_name](const auto &interface_info) { return interface_info.name == interface_name; });

        const bool has_state = std::any_of(
            gpio.state_interfaces.begin(), gpio.state_interfaces.end(),
            [&interface_name](const auto &interface_info) { return interface_info.name == interface_name; });

        if (!has_command || !has_state) {

            RCLCPP_ERROR(rclcpp::get_logger("PSMBaseHardwareInterface"), "GPIO %s 缺少命令接口或状态接口。",
                         interface_name.c_str());

            return false;
        }
    }

    return true;
}

std::vector<hardware_interface::StateInterface> PSMBaseHardwareInterface::export_state_interfaces() {

    std::vector<hardware_interface::StateInterface> state_interfaces;

    state_interfaces.reserve(joint_names_.size() + GPIO_INTERFACE_COUNT);

    // 导出机械关节 position 状态接口。
    for (std::size_t i = 0; i < joint_names_.size(); ++i) {

        state_interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_POSITION, &joint_position_states_[i]);
    }

    // 导出遥操作 GPIO 状态接口。
    for (std::size_t i = 0; i < GPIO_INTERFACE_COUNT; ++i) {

        state_interfaces.emplace_back(gpio_name_, GPIO_INTERFACE_NAMES[i], &teleop_states_[i]);
    }

    RCLCPP_INFO(rclcpp::get_logger("PSMBaseHardwareInterface"), "%s 已导出 %zu 个状态接口。", gpio_name_.c_str(),
                state_interfaces.size());

    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> PSMBaseHardwareInterface::export_command_interfaces() {

    std::vector<hardware_interface::CommandInterface> command_interfaces;

    command_interfaces.reserve(joint_names_.size() + GPIO_INTERFACE_COUNT);

    // 导出机械关节 position 命令接口。
    for (std::size_t i = 0; i < joint_names_.size(); ++i) {

        command_interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_POSITION,
                                        &joint_position_commands_[i]);
    }

    // 导出遥操作 GPIO 命令接口。
    for (std::size_t i = 0; i < GPIO_INTERFACE_COUNT; ++i) {

        command_interfaces.emplace_back(gpio_name_, GPIO_INTERFACE_NAMES[i], &teleop_commands_[i]);
    }

    RCLCPP_INFO(rclcpp::get_logger("PSMBaseHardwareInterface"), "%s 已导出 %zu 个命令接口。", gpio_name_.c_str(),
                command_interfaces.size());

    return command_interfaces;
}

hardware_interface::CallbackReturn
PSMBaseHardwareInterface::on_activate(const rclcpp_lifecycle::State & /*previous_state*/) {

    try {

        // 获取进程内共享的 CAN 管理器。
        can_manager_ = acquire_shared_can_manager();

        // 获取当前 PSM 对应的 CAN 总线。
        auto &can_bus = can_manager_->get_bus(can_channel_);

        // 创建当前 PSM 专属的命令发送器。
        command_sender_ = std::make_unique<can::PSMCommandSender>(can_bus, can_id_);

        RCLCPP_INFO(rclcpp::get_logger("PSMBaseHardwareInterface"), "%s 硬件接口已激活，CAN ID=0x%03X。",
                    gpio_name_.c_str(), can_id_);

        return hardware_interface::CallbackReturn::SUCCESS;

    } catch (const std::exception &e) {

        // 激活失败时释放当前实例持有的资源。
        command_sender_.reset();
        can_manager_.reset();

        RCLCPP_ERROR(rclcpp::get_logger("PSMBaseHardwareInterface"), "%s CAN 初始化失败：%s。", gpio_name_.c_str(),
                     e.what());

        return hardware_interface::CallbackReturn::ERROR;
    }
}

hardware_interface::CallbackReturn
PSMBaseHardwareInterface::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {

    // 先销毁发送器，避免其继续引用 CAN 总线。
    command_sender_.reset();

    // 释放当前 PSM 持有的共享 CAN 管理器。
    // 只有最后一个共享持有者释放时，CAN 总线才会关闭。
    can_manager_.reset();

    RCLCPP_INFO(rclcpp::get_logger("PSMBaseHardwareInterface"), "%s 硬件接口已停用。", gpio_name_.c_str());

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type PSMBaseHardwareInterface::read(const rclcpp::Time & /*time*/,
                                                               const rclcpp::Duration & /*period*/) {

    // 当前阶段不处理从站返回报文。
    // 后续需要时再实现机械关节和 GPIO 状态读取。

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type PSMBaseHardwareInterface::write(const rclcpp::Time & /*time*/,
                                                                const rclcpp::Duration & /*period*/) {

    if (!command_sender_) {

        RCLCPP_ERROR(rclcpp::get_logger("PSMBaseHardwareInterface"), "%s CAN 命令发送器尚未初始化。",
                     gpio_name_.c_str());

        return hardware_interface::return_type::ERROR;
    }

    try {

        // GPIO 命令接口顺序：
        // 0: x
        // 1: y
        // 2: z
        // 3: roll
        // 4: pitch
        // 5: yaw
        // 6: gripper

        const can::PSMPosition position{teleop_commands_[0], teleop_commands_[1], teleop_commands_[2]};

        const can::PSMOrientation orientation{teleop_commands_[3], teleop_commands_[4], teleop_commands_[5]};

        const can::PSMToolParameters tool_parameters{teleop_commands_[3], teleop_commands_[4], teleop_commands_[5]};

        // 每个 ros2_control write 周期发送一组 A4、A5、A6。
        command_sender_->send_end_effector_command(position, orientation, tool_parameters);

        return hardware_interface::return_type::OK;

    } catch (const std::exception &e) {

        RCLCPP_ERROR(rclcpp::get_logger("PSMBaseHardwareInterface"), "%s CAN 命令发送失败：%s。", gpio_name_.c_str(),
                     e.what());

        return hardware_interface::return_type::ERROR;
    }
}

} // namespace leonardo_hardware
