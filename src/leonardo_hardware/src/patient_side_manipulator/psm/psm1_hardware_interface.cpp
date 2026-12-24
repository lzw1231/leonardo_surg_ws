
#include "leonardo_hardware/patient_side_manipulator/psm/psm1_hardware_interface.hpp"

#include <leonardo_hardware/can_utils/can_manager.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <utility>
#include <vector>

namespace leonardo_hardware {

PSM1HardwareInterface::PSM1HardwareInterface()
    : PSMBaseHardwareInterface({"snake_1_joint_03_orbit", "snake_1_joint_04_orbit", "snake_1_joint_07_orbit",
                                "snake_1_joint_08_orbit", "snake_1_joint_11_orbit", "snake_1_joint_12_orbit",
                                "snake_1_joint_13_orbit", "snake_1_joint_14_orbit", "snake_1_joint_17_18",
                                "snake_1_joint_20_21"},
                               "psm1_teleop_data", can::CanChannel::CAN0, can::CanDeviceIds::PSM1) {}

} // namespace leonardo_hardware

PLUGINLIB_EXPORT_CLASS(leonardo_hardware::PSM1HardwareInterface, hardware_interface::SystemInterface)
