#include "leonardo_hardware/endoscopic_camera_manipulator/ecm1_hardware_interface.hpp"

#include <algorithm>
#include <array>
#include <pluginlib/class_list_macros.hpp>
#include <string>

namespace leonardo_hardware {

namespace {

/**
 * @brief ECM 六个公转关节名称。
 *
 * 顺序必须与硬件接口缓存顺序保持一致。
 */
constexpr std::array<const char *, 6> ECM_JOINT_NAMES = {"ecm_joint_02_orbit", "ecm_joint_03_orbit",
                                                         "ecm_joint_06_orbit", "ecm_joint_07_orbit",
                                                         "ecm_joint_08_orbit", "ecm_joint_09_orbit"};

/**
 * @brief ECM 遥操作 GPIO 接口名称。
 */
constexpr std::array<const char *, 7> ECM_GPIO_INTERFACE_NAMES = {"x", "y", "z", "roll", "pitch", "yaw", "gripper"};

} // namespace

hardware_interface::CallbackReturn ECM1HardwareInterface::on_init(const hardware_interface::HardwareInfo &info) {
    // 首先执行基类初始化，解析并保存 URDF 中的硬件描述。
    if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    // 检查 URDF 中的关节和 GPIO 配置是否符合当前硬件接口要求。
    if (!validate_hardware_info(info)) {
        RCLCPP_ERROR(rclcpp::get_logger("ECM1HardwareInterface"),
                     "ECM 硬件接口初始化失败：URDF 中的关节或 GPIO 接口配置不符合预期。");

        return hardware_interface::CallbackReturn::ERROR;
    }

    // 初始化所有命令缓存和状态缓存。
    joint_position_commands_.fill(0.0);
    joint_position_states_.fill(0.0);

    teleop_commands_.fill(0.0);
    teleop_states_.fill(0.0);

    RCLCPP_INFO(rclcpp::get_logger("ECM1HardwareInterface"), "ECM 1 硬件接口初始化完成。");

    RCLCPP_INFO(rclcpp::get_logger("ECM1HardwareInterface"), "机械关节数量：%zu，遥操作 GPIO 接口数量：%zu。",
                JOINT_COUNT, GPIO_INTERFACE_COUNT);

    return hardware_interface::CallbackReturn::SUCCESS;
}

bool ECM1HardwareInterface::validate_hardware_info(const hardware_interface::HardwareInfo &info) const {
    // 检查机械关节数量。
    if (info.joints.size() != JOINT_COUNT) {
        RCLCPP_ERROR(rclcpp::get_logger("ECM1HardwareInterface"), "URDF 机械关节数量错误：期望 %zu，实际 %zu。",
                     JOINT_COUNT, info.joints.size());

        return false;
    }

    // 检查六个机械关节名称及其接口。
    for (std::size_t i = 0; i < JOINT_COUNT; ++i) {
        const auto &joint = info.joints[i];

        if (joint.name != ECM_JOINT_NAMES[i]) {
            RCLCPP_ERROR(rclcpp::get_logger("ECM1HardwareInterface"), "第 %zu 个关节名称错误：期望 %s，实际 %s。", i,
                         ECM_JOINT_NAMES[i], joint.name.c_str());

            return false;
        }

        const bool has_position_command = std::any_of(
            joint.command_interfaces.begin(), joint.command_interfaces.end(),
            [](const auto &interface_info) { return interface_info.name == hardware_interface::HW_IF_POSITION; });

        const bool has_position_state =
            std::any_of(joint.state_interfaces.begin(), joint.state_interfaces.end(), [](const auto &interface_info) {
                return interface_info.name == hardware_interface::HW_IF_POSITION;
            });

        if (!has_position_command || !has_position_state) {
            RCLCPP_ERROR(rclcpp::get_logger("ECM1HardwareInterface"), "关节 %s 缺少 position 命令接口或状态接口。",
                         joint.name.c_str());

            return false;
        }
    }

    // 检查 GPIO 数量。
    if (info.gpios.size() != 1) {
        RCLCPP_ERROR(rclcpp::get_logger("ECM1HardwareInterface"), "URDF GPIO 数量错误：期望 1，实际 %zu。",
                     info.gpios.size());

        return false;
    }

    const auto &gpio = info.gpios.front();

    // 检查 GPIO 名称。
    if (gpio.name != "ecm1_teleop_data") {
        RCLCPP_ERROR(rclcpp::get_logger("ECM1HardwareInterface"), "GPIO 名称错误：期望 ecm1_teleop_data，实际 %s。",
                     gpio.name.c_str());

        return false;
    }

    // 检查七个 GPIO 命令接口和状态接口。
    for (const auto *interface_name : ECM_GPIO_INTERFACE_NAMES) {
        const bool has_command =
            std::any_of(gpio.command_interfaces.begin(), gpio.command_interfaces.end(),
                        [interface_name](const auto &interface_info) { return interface_info.name == interface_name; });

        const bool has_state =
            std::any_of(gpio.state_interfaces.begin(), gpio.state_interfaces.end(),
                        [interface_name](const auto &interface_info) { return interface_info.name == interface_name; });

        if (!has_command || !has_state) {
            RCLCPP_ERROR(rclcpp::get_logger("ECM1HardwareInterface"), "GPIO %s 缺少命令接口或状态接口。",
                         interface_name);

            return false;
        }
    }

    return true;
}

std::vector<hardware_interface::StateInterface> ECM1HardwareInterface::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> state_interfaces;

    state_interfaces.reserve(JOINT_COUNT + GPIO_INTERFACE_COUNT);

    // 导出六个机械关节的 position 状态接口。
    for (std::size_t i = 0; i < JOINT_COUNT; ++i) {
        state_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION,
                                      &joint_position_states_[i]);
    }

    // 导出七个 GPIO 状态接口。
    const auto &gpio = info_.gpios.front();

    for (std::size_t i = 0; i < GPIO_INTERFACE_COUNT; ++i) {
        state_interfaces.emplace_back(gpio.name, ECM_GPIO_INTERFACE_NAMES[i], &teleop_states_[i]);
    }

    RCLCPP_INFO(rclcpp::get_logger("ECM1HardwareInterface"), "已导出 %zu 个状态接口。", state_interfaces.size());

    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> ECM1HardwareInterface::export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface> command_interfaces;

    command_interfaces.reserve(JOINT_COUNT + GPIO_INTERFACE_COUNT);

    // 导出六个机械关节的 position 命令接口。
    for (std::size_t i = 0; i < JOINT_COUNT; ++i) {
        command_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION,
                                        &joint_position_commands_[i]);
    }

    // 导出七个 GPIO 命令接口。
    const auto &gpio = info_.gpios.front();

    for (std::size_t i = 0; i < GPIO_INTERFACE_COUNT; ++i) {
        command_interfaces.emplace_back(gpio.name, ECM_GPIO_INTERFACE_NAMES[i], &teleop_commands_[i]);
    }

    RCLCPP_INFO(rclcpp::get_logger("ECM1HardwareInterface"), "已导出 %zu 个命令接口。", command_interfaces.size());

    return command_interfaces;
}

hardware_interface::CallbackReturn
ECM1HardwareInterface::on_activate(const rclcpp_lifecycle::State & /*previous_state*/) {
    RCLCPP_INFO(rclcpp::get_logger("ECM1HardwareInterface"), "ECM 1 硬件接口已激活。");

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
ECM1HardwareInterface::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {
    RCLCPP_INFO(rclcpp::get_logger("ECM1HardwareInterface"), "ECM 1 硬件接口已停用。");

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type ECM1HardwareInterface::read(const rclcpp::Time & /*time*/,
                                                            const rclcpp::Duration & /*period*/) {

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type ECM1HardwareInterface::write(const rclcpp::Time & /*time*/,
                                                             const rclcpp::Duration & /*period*/) {

    return hardware_interface::return_type::OK;
}

} // namespace leonardo_hardware

// 注册 ROS 2 Control 硬件插件。
PLUGINLIB_EXPORT_CLASS(leonardo_hardware::ECM1HardwareInterface, hardware_interface::SystemInterface)