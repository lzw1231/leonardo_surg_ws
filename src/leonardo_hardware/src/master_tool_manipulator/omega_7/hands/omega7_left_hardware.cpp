#include "leonardo_hardware/master_tool_manipulator/omega_7/hands/omega7_left_hardware.hpp"

#include <pluginlib/class_list_macros.hpp>

namespace leonardo_hardware {

Omega7LeftHardware::Omega7LeftHardware() : Omega7BaseHardware("left") {}

} // namespace leonardo_hardware

PLUGINLIB_EXPORT_CLASS(leonardo_hardware::Omega7LeftHardware, hardware_interface::SystemInterface)