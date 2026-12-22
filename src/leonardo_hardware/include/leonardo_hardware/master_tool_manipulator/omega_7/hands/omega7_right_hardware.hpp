#pragma once

#include "leonardo_hardware/master_tool_manipulator/omega_7/base/omega7_base_hardware.hpp"

namespace leonardo_hardware {

/**
 * @brief Omega 7 右侧主手硬件插件。
 *
 * 左右设备共用公共硬件接口实现，右侧设备通过 side="right" 区分。
 */
class LEONARDO_HARDWARE_PUBLIC Omega7RightHardware : public Omega7BaseHardware {
  public:
    Omega7RightHardware();
};

} // namespace leonardo_hardware