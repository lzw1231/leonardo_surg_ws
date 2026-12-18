#include "mtm_hardware/hands/fd_left_hardware_interface.hpp"

#include <pluginlib/class_list_macros.hpp>

namespace mtm_hardware_interface {

FDLeftHardwareInterface::FDLeftHardwareInterface() : FDBaseHardwareInterface("left") {}

} // namespace mtm_hardware_interface

PLUGINLIB_EXPORT_CLASS(mtm_hardware_interface::FDLeftHardwareInterface, hardware_interface::SystemInterface)