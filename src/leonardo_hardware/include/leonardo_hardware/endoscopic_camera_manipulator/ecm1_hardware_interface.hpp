#pragma once

#include <array>
#include <cstddef>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <vector>

namespace leonardo_hardware {

/**
 * @brief ECM 1 硬件接口。
 *
 * 负责管理 ECM 机械关节接口以及遥操作数据 GPIO 接口。
 *
 * 机械关节：
 * - ecm_joint_02_orbit
 * - ecm_joint_03_orbit
 * - ecm_joint_06_orbit
 * - ecm_joint_07_orbit
 * - ecm_joint_08_orbit
 * - ecm_joint_09_orbit
 *
 * 遥操作数据 GPIO：
 * - ecm1_teleop_data/x
 * - ecm1_teleop_data/y
 * - ecm1_teleop_data/z
 * - ecm1_teleop_data/roll
 * - ecm1_teleop_data/pitch
 * - ecm1_teleop_data/yaw
 * - ecm1_teleop_data/gripper
 *
 * 当前版本仅完成接口导出和内部缓存管理。
 * 实际硬件通信逻辑暂不实现。
 */
class ECM1HardwareInterface : public hardware_interface::SystemInterface {
  public:
    ECM1HardwareInterface() = default;

    ~ECM1HardwareInterface() override = default;

    /**
     * @brief 根据 URDF 中的 ros2_control 配置初始化硬件接口。
     */
    hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo &info) override;

    /**
     * @brief 导出全部状态接口。
     */
    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

    /**
     * @brief 导出全部命令接口。
     */
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    /**
     * @brief 激活硬件接口。
     */
    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

    /**
     * @brief 停用硬件接口。
     */
    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

    /**
     * @brief 读取硬件状态。
     *
     * 当前暂不实现实际读取逻辑。
     */
    hardware_interface::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override;

    /**
     * @brief 写入硬件命令。
     *
     * 当前暂不实现实际写入逻辑。
     */
    hardware_interface::return_type write(const rclcpp::Time &time, const rclcpp::Duration &period) override;

  private:
    static constexpr std::size_t JOINT_COUNT = 6;
    static constexpr std::size_t GPIO_INTERFACE_COUNT = 7;

    /**
     * @brief ECM 六个公转关节的命令缓存。
     *
     * 顺序与 URDF 中的关节定义一致。
     */
    std::array<double, JOINT_COUNT> joint_position_commands_{};

    /**
     * @brief ECM 六个公转关节的状态缓存。
     */
    std::array<double, JOINT_COUNT> joint_position_states_{};

    /**
     * @brief ECM 遥操作 GPIO 命令缓存。
     *
     * 顺序：
     * x、y、z、roll、pitch、yaw、gripper。
     */
    std::array<double, GPIO_INTERFACE_COUNT> teleop_commands_{};

    /**
     * @brief ECM 遥操作 GPIO 状态缓存。
     *
     * 顺序：
     * x、y、z、roll、pitch、yaw、gripper。
     */
    std::array<double, GPIO_INTERFACE_COUNT> teleop_states_{};

    /**
     * @brief 校验 URDF 中的关节和 GPIO 接口配置。
     */
    bool validate_hardware_info(const hardware_interface::HardwareInfo &info) const;
};

} // namespace leonardo_hardware