
#include "leonardo_hardware/patient_side_manipulator/psm/psm3_hardware_interface.hpp"

#include <leonardo_hardware/can_utils/can_manager.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <utility>
#include <vector>

namespace leonardo_hardware {

PSM3HardwareInterface::PSM3HardwareInterface()
    : PSMBaseHardwareInterface({"snake_3_joint_03_orbit", "snake_3_joint_04_orbit", "snake_3_joint_07_orbit",
                                "snake_3_joint_08_orbit", "snake_3_joint_11_orbit", "snake_3_joint_12_orbit",
                                "snake_3_joint_13_orbit", "snake_3_joint_14_orbit", "snake_3_joint_17_18",
                                "snake_3_joint_20_21"},
                               "psm3_teleop_data", can::CanChannel::CAN1, can::CanDeviceIds::PSM3) {}

} // namespace leonardo_hardware

PLUGINLIB_EXPORT_CLASS(leonardo_hardware::PSM3HardwareInterface, hardware_interface::SystemInterface)
