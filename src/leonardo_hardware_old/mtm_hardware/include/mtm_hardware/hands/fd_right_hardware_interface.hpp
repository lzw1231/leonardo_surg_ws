#pragma once

#include "mtm_hardware/base/fd_base_hardware_interface.hpp"

namespace mtm_hardware_interface {

/**
 * @brief Force Dimension 右侧设备硬件插件。
 *
 * 当前左右设备使用相同的 Omega 7 DHD 读写 API；
 * 通用实现位于 FDBaseHardwareInterface。
 */
class MTM_HARDWARE_PUBLIC FDRightHardwareInterface : public FDBaseHardwareInterface {
  public:
    /** @brief 默认构造函数，供 pluginlib 实例化插件使用。 */
    FDRightHardwareInterface();

    RCLCPP_SHARED_PTR_DEFINITIONS(FDRightHardwareInterface);

    ~FDRightHardwareInterface() override = default;
};

} // namespace mtm_hardware_interface