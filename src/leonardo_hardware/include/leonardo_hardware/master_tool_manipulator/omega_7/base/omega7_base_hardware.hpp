#pragma once

#include "leonardo_hardware/visibility_control.hpp"
#include <array>
#include <cstddef>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <limits>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <string>
#include <vector>

namespace leonardo_hardware {

/**
 * @brief Omega 7 主手设备公共硬件接口基类。
 *
 * 该类封装左右 Omega 7 设备共用的 DHD/DRD SDK 操作、
 * ROS 2 ros2_control 接口导出、设备生命周期管理以及状态读写逻辑。
 *
 * 左右设备的差异通过派生类构造时传入的 side 参数区分。
 *
 * 关节顺序固定为：
 * 0: x
 * 1: y
 * 2: z
 * 3: roll
 * 4: pitch
 * 5: yaw
 * 6: gripper
 */
class LEONARDO_HARDWARE_PUBLIC Omega7BaseHardware : public hardware_interface::SystemInterface {
  public:
    RCLCPP_SHARED_PTR_DEFINITIONS(Omega7BaseHardware)

    ~Omega7BaseHardware() override;

    hardware_interface::CallbackReturn
    on_init(const hardware_interface::HardwareComponentInterfaceParams &params) override;

    hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;

    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

    std::vector<hardware_interface::StateInterface::ConstSharedPtr> on_export_state_interfaces() override;

    std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_command_interfaces() override;

    hardware_interface::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override;

    hardware_interface::return_type write(const rclcpp::Time &time, const rclcpp::Duration &period) override;

  protected:
    /**
     * @brief 构造 Omega 7 公共硬件接口。
     * @param side 设备侧别，取值为 "left" 或 "right"。
     */
    explicit Omega7BaseHardware(const std::string &side);

  private:
    // --------------------------------------------------------------------------
    // 常量定义
    // --------------------------------------------------------------------------

    static constexpr std::size_t DOF = 7U;
    static constexpr std::size_t CARTESIAN_DOF = 6U;
    static constexpr std::size_t INERTIA_SIZE = 21U;

    static constexpr double INITIAL_VALUE = std::numeric_limits<double>::quiet_NaN();

    static constexpr double MAX_LINEAR_FORCE = 12.0;

    // --------------------------------------------------------------------------
    // 设备生命周期管理
    // --------------------------------------------------------------------------

    bool connectToDevice();
    bool disconnectFromDevice();

    // --------------------------------------------------------------------------
    // 参数及接口校验
    // --------------------------------------------------------------------------

    bool validateJointInterfaces() const;
    bool parseHardwareParameters();

    // --------------------------------------------------------------------------
    // 设备状态及命令处理
    // --------------------------------------------------------------------------

    bool readDeviceState();
    bool writeDeviceCommand();

    bool validateAndClampCommand();

    // --------------------------------------------------------------------------
    // 辅助函数
    // --------------------------------------------------------------------------

    static constexpr std::size_t inertiaMatrixUpperTriangleIndex(std::size_t row, std::size_t col) {
        return row * CARTESIAN_DOF - (row * (row - 1U)) / 2U + (col - row);
    }

    // --------------------------------------------------------------------------
    // 设备配置
    // --------------------------------------------------------------------------

    std::string side_;
    rclcpp::Logger logger_;

    int interface_sn_{-1};
    char interface_id_{-1};

    std::string inertia_interface_name_{"fd_inertia"};

    double effector_mass_{-1.0};

    bool isConnected_{false};
    bool isDrdOpen_{false};

    // --------------------------------------------------------------------------
    // 硬件状态缓存
    // --------------------------------------------------------------------------

    std::array<double, DOF> hw_states_position_{};
    std::array<double, DOF> hw_states_velocity_{};
    std::array<double, DOF> hw_states_effort_{};

    std::array<double, INERTIA_SIZE> hw_states_inertia_{};

    // --------------------------------------------------------------------------
    // 硬件命令缓存
    // --------------------------------------------------------------------------

    std::array<double, DOF> hw_commands_effort_{};
};

} // namespace leonardo_hardware