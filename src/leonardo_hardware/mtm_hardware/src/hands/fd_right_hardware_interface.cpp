#include "mtm_hardware/hands/fd_right_hardware_interface.hpp"

#include <pluginlib/class_list_macros.hpp>

namespace mtm_hardware_interface {

FDRightHardwareInterface::FDRightHardwareInterface() : FDBaseHardwareInterface("right") {}

} // namespace mtm_hardware_interface

PLUGINLIB_EXPORT_CLASS(mtm_hardware_interface::FDRightHardwareInterface, hardware_interface::SystemInterface)