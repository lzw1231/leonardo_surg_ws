#include "leonardo_hardware/patient_side_manipulator/psm/psm2_hardware_interface.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <string>
#include <utility>
#include <vector>

namespace leonardo_hardware {

PSM2HardwareInterface::PSM2HardwareInterface()
    : PSMBaseHardwareInterface(
          {
              "snake_2_joint_03_orbit",
              "snake_2_joint_04_orbit",
              "snake_2_joint_07_orbit",
              "snake_2_joint_08_orbit",
              "snake_2_joint_11_orbit",
              "snake_2_joint_12_orbit",
              "snake_2_joint_13_orbit",
              "snake_2_joint_14_orbit",
              "snake_2_joint_17_18",
              "snake_2_joint_20_21",
          },
          "psm2_teleop_data") {}

} // namespace leonardo_hardware

PLUGINLIB_EXPORT_CLASS(leonardo_hardware::PSM2HardwareInterface, hardware_interface::SystemInterface)