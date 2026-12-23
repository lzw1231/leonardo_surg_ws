
#include "leonardo_hardware/patient_side_manipulator/base/psm_base_hardware_interface.hpp"

#include <algorithm>
#include <utility>

namespace leonardo_hardware {

const std::vector<std::string> PSMBaseHardwareInterface::GPIO_INTERFACE_NAMES = {"x",     "y",   "z",      "roll",
                                                                                 "pitch", "yaw", "gripper"};

PSMBaseHardwareInterface::PSMBaseHardwareInterface(std::vector<std::string> joint_names, std::string gpio_name)
    : joint_names_(std::move(joint_names)), gpio_name_(std::move(gpio_name)) {}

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
    RCLCPP_INFO(rclcpp::get_logger("PSMBaseHardwareInterface"), "%s 硬件接口已激活。", gpio_name_.c_str());

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
PSMBaseHardwareInterface::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {
    RCLCPP_INFO(rclcpp::get_logger("PSMBaseHardwareInterface"), "%s 硬件接口已停用。", gpio_name_.c_str());

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type PSMBaseHardwareInterface::read(const rclcpp::Time & /*time*/,
                                                               const rclcpp::Duration & /*period*/) {
    // TODO: 后续实现 PSM 机械关节状态读取。
    // TODO: 后续实现 PSM 遥操作 GPIO 状态更新。

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type PSMBaseHardwareInterface::write(const rclcpp::Time & /*time*/,
                                                                const rclcpp::Duration & /*period*/) {
    // TODO: 后续实现 PSM 机械关节命令写入。
    // TODO: 后续实现 PSM 遥操作 GPIO 命令处理。

    return hardware_interface::return_type::OK;
}

} // namespace leonardo_hardware
