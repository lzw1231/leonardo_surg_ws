
#pragma once

#include "leonardo_hardware/can_utils/can_manager.hpp"
#include "leonardo_hardware/can_utils/psm_command_sender.hpp"
#include <cstddef>
#include <cstdint>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <memory>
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
 * - 10 个机械关节 position 命令接口和状态接口；
 * - 7 个遥操作 GPIO 命令接口和状态接口。
 *
 * 当前阶段：
 * - 保留机械关节接口及内部缓存；
 * - 通过 GPIO 命令接口读取末端数据；
 * - 将数据封装为 A4、A5、A6 三帧；
 * - 通过 SocketCAN 发送至对应 PSM。
 */
class PSMBaseHardwareInterface : public hardware_interface::SystemInterface {

  public:
    explicit PSMBaseHardwareInterface(std::vector<std::string> joint_names, std::string gpio_name,
                                      can::CanChannel can_channel, std::uint32_t can_id);

    ~PSMBaseHardwareInterface() override = default;

    hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo &info) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

    hardware_interface::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override;

    hardware_interface::return_type write(const rclcpp::Time &time, const rclcpp::Duration &period) override;

  protected:
    static constexpr std::size_t GPIO_INTERFACE_COUNT = 7;

    /// 机械关节名称。
    std::vector<std::string> joint_names_;

    /// 当前 PSM 的 GPIO 名称。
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

    /// 当前 PSM 使用的 CAN 通道。
    can::CanChannel can_channel_;

    /// 当前 PSM 使用的 CAN ID。
    std::uint32_t can_id_;

    /**
     * @brief 共享 CAN 管理器。
     *
     * 多个 PSM 硬件插件共享同一个 CanManager。
     * 最后一个持有者释放时，管理器才会被销毁。
     */
    std::shared_ptr<can::CanManager> can_manager_;

    /**
     * @brief 当前 PSM 专属命令发送器。
     *
     * 通过 can_manager_ 获取对应 CAN 总线。
     */
    std::unique_ptr<can::PSMCommandSender> command_sender_;

    /// 遥操作 GPIO 接口名称。
    static const std::vector<std::string> GPIO_INTERFACE_NAMES;

    /**
     * @brief 根据 URDF 检查机械关节和 GPIO 配置。
     */
    bool validate_hardware_info(const hardware_interface::HardwareInfo &info) const;
};

} // namespace leonardo_hardware
