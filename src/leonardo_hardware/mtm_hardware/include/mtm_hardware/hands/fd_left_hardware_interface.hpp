#pragma once

#include "mtm_hardware/base/fd_base_hardware_interface.hpp"

namespace mtm_hardware_interface
{

/**
 * @brief Force Dimension 左侧设备硬件插件。
 *
 * 当前左右设备使用相同的 Omega 7 DHD 读写 API；
 * 通用实现位于 FDBaseHardwareInterface。
 */
class MTM_HARDWARE_PUBLIC FDLeftHardwareInterface : public FDBaseHardwareInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(FDLeftHardwareInterface);
  
  ~FDLeftHardwareInterface() override = default;
};

}  // namespace mtm_hardware_interface
