#pragma once

#include "leonardo_hardware/patient_side_manipulator/base/psm_base_hardware_interface.hpp"

namespace leonardo_hardware {

/**
 * @brief PSM 1 硬件接口。
 */
class PSM1HardwareInterface : public PSMBaseHardwareInterface {
  public:
    PSM1HardwareInterface();
};

} // namespace leonardo_hardware