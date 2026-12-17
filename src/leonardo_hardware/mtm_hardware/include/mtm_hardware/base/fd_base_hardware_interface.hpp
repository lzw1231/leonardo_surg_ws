#pragma once

#include "mtm_hardware/common/visibility_control.hpp"

#include <fd_vendor/fd_sdk.hpp>
#include <hardware_interface/system_interface.hpp>

#include <cstddef>
#include <limits>
#include <string>
#include <vector>

namespace mtm_hardware_interface
{

/**
 * @brief Force Dimension 硬件接口公共基类。
 *
 * 负责 ROS 2 ros2_control 生命周期、DHD/DRD 设备资源管理、
 * 状态/命令接口导出，以及 Omega 7 通用读写逻辑。
 *
 * 左右设备目前使用相同的 DHD 数据接口，因此 read()/write()
 * 在基类中实现。左右派生类保留为独立 pluginlib 插件。
 */
class MTM_HARDWARE_PUBLIC FDBaseHardwareInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(FDBaseHardwareInterface);

  ~FDBaseHardwareInterface() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_configure(    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface::ConstSharedPtr>  on_export_state_interfaces() override;


  std::vector<hardware_interface::CommandInterface::SharedPtr>  on_export_command_interfaces() override;


  hardware_interface::return_type read(    const rclcpp::Time & time, const rclcpp::Duration & period) override;


  hardware_interface::return_type write(    const rclcpp::Time & time, const rclcpp::Duration & period) override;

protected:
  bool connectToDevice();
  bool disconnectFromDevice();

  bool readDeviceState();
  bool writeDeviceCommand();

  // Omega 7: xyz + rpy + gripper。
  std::vector<double> hw_commands_effort_;
  std::vector<double> hw_states_position_;
  std::vector<double> hw_states_velocity_;
  std::vector<double> hw_states_effort_;

  // 6x6 对称惯性矩阵的上三角扁平化存储。
  std::vector<double> hw_states_inertia_;

  // interface_id_ 是 DHD/DRD SDK 使用的设备 ID，不是 ROS 参数索引。
  char interface_id_{-1};
  int interface_sn_{-1};

  std::string inertia_interface_name_{"fd_inertia"};
  double effector_mass_{-1.0};

  // 资源状态分别记录，避免初始化中途失败时漏关设备。
  bool isConnected_{false};
  bool isDrdOpen_{false};

  static constexpr std::size_t EXPECTED_DOF = 7U;
  static constexpr std::size_t INERTIA_MATRIX_FLATTEN_SIZE = 21U;
  static constexpr double BUF_INIT_NAN = std::numeric_limits<double>::quiet_NaN();
  static constexpr double DEFAULT_MAX_FORCE = 12.0;  // N，限制平移力合力模长

  std::vector<hardware_interface::StateInterface::SharedPtr> state_if_storage_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_storage_;

  std::string logger_name_{"FDHardwareBase"};

private:
  bool validateJointInterfaces(const hardware_interface::ComponentInfo & joint);
  bool parseHardwareParameters();
  bool validateAndClampCommand();
};

}  // namespace mtm_hardware_interface
