#pragma once

#include "leonardo_hardware/patient_side_manipulator/base/psm_base_hardware_interface.hpp"

namespace leonardo_hardware {

/**
 * @brief PSM 2 硬件接口。
 */
class PSM2HardwareInterface : public PSMBaseHardwareInterface {
  public:
    PSM2HardwareInterface();
};

} // namespace leonardo_hardware