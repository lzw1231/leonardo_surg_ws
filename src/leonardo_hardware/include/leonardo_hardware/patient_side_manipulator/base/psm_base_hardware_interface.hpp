
#pragma once

#include <cstddef>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <string>
#include <vector>

namespace leonardo_hardware {

/**
 * @brief PSM 硬件接口公共基类。
 *
 * 统一管理三个 PSM 的机械关节接口和遥操作 GPIO 接口。
 *
 * 每个 PSM 包含：
 * - 10 个机械关节，每个关节提供 position 命令接口和状态接口；
 * - 1 组遥操作 GPIO，包含 7 个命令接口和 7 个状态接口。
 *
 * 当前版本仅实现接口导出和内部缓存管理，
 * 暂不实现实际硬件通信逻辑。
 */
class PSMBaseHardwareInterface : public hardware_interface::SystemInterface {
  public:
    explicit PSMBaseHardwareInterface(std::vector<std::string> joint_names, std::string gpio_name);

    ~PSMBaseHardwareInterface() override = default;

    /**
     * @brief 初始化硬件接口。
     */
    hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo &info) override;

    /**
     * @brief 导出机械关节和 GPIO 状态接口。
     */
    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

    /**
     * @brief 导出机械关节和 GPIO 命令接口。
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
     * 当前暂不实现实际硬件读取逻辑。
     */
    hardware_interface::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override;

    /**
     * @brief 写入硬件命令。
     *
     * 当前暂不实现实际硬件写入逻辑。
     */
    hardware_interface::return_type write(const rclcpp::Time &time, const rclcpp::Duration &period) override;

  protected:
    static constexpr std::size_t GPIO_INTERFACE_COUNT = 7;

    /**
     * @brief 机械关节名称。
     *
     * 由 PSM1、PSM2、PSM3 派生类分别提供。
     */
    std::vector<std::string> joint_names_;

    /**
     * @brief 当前 PSM 的 GPIO 名称。
     *
     * 分别为：
     * psm1_teleop_data
     * psm2_teleop_data
     * psm3_teleop_data
     */
    std::string gpio_name_;

  private:
    /**
     * @brief 机械关节位置命令缓存。
     */
    std::vector<double> joint_position_commands_;

    /**
     * @brief 机械关节位置状态缓存。
     */
    std::vector<double> joint_position_states_;

    /**
     * @brief 遥操作 GPIO 命令缓存。
     *
     * 顺序：
     * x、y、z、roll、pitch、yaw、gripper。
     */
    std::vector<double> teleop_commands_;

    /**
     * @brief 遥操作 GPIO 状态缓存。
     *
     * 顺序：
     * x、y、z、roll、pitch、yaw、gripper。
     */
    std::vector<double> teleop_states_;

    /**
     * @brief 遥操作 GPIO 接口名称。
     */
    static const std::vector<std::string> GPIO_INTERFACE_NAMES;

    /**
     * @brief 根据 URDF 检查机械关节和 GPIO 配置。
     */
    bool validate_hardware_info(const hardware_interface::HardwareInfo &info) const;
};

} // namespace leonardo_hardware
