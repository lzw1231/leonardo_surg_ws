#include "leonardo_controllers/patient_side_manipulator/psm/psm3_controller.hpp"

#include <pluginlib/class_list_macros.hpp>

namespace leonardo_controllers {

PSM3Controller::PSM3Controller() : PSMBaseController("PSM3", 14U, "psm3_teleop_data") {}

} // namespace leonardo_controllers

PLUGINLIB_EXPORT_CLASS(leonardo_controllers::PSM3Controller, controller_interface::ControllerInterface)
