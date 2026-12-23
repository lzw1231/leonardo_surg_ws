#include "leonardo_controllers/patient_side_manipulator/psm/psm1_controller.hpp"

#include <pluginlib/class_list_macros.hpp>

namespace leonardo_controllers {

PSM1Controller::PSM1Controller() : PSMBaseController("PSM1", 0U, "psm1_teleop_data") {}

} // namespace leonardo_controllers

PLUGINLIB_EXPORT_CLASS(leonardo_controllers::PSM1Controller, controller_interface::ControllerInterface)
