#include "leonardo_hardware/master_tool_manipulator/omega_7/hands/omega7_right_hardware.hpp"

#include <pluginlib/class_list_macros.hpp>

namespace leonardo_hardware {

Omega7RightHardware::Omega7RightHardware() : Omega7BaseHardware("right") {}

} // namespace leonardo_hardware

PLUGINLIB_EXPORT_CLASS(leonardo_hardware::Omega7RightHardware, hardware_interface::SystemInterface)