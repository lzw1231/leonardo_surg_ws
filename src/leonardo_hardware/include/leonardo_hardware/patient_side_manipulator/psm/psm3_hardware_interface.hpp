#pragma once

#include "leonardo_hardware/patient_side_manipulator/base/psm_base_hardware_interface.hpp"
namespace leonardo_hardware {

/**
 * @brief PSM 3 硬件接口。
 */
class PSM3HardwareInterface : public PSMBaseHardwareInterface {
  public:
    PSM3HardwareInterface();
};

} // namespace leonardo_hardware