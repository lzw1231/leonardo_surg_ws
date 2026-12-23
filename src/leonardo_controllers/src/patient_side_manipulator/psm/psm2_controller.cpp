#include "leonardo_controllers/patient_side_manipulator/psm/psm2_controller.hpp"

#include <pluginlib/class_list_macros.hpp>

namespace leonardo_controllers {

PSM2Controller::PSM2Controller() : PSMBaseController("PSM2", 7U, "psm2_teleop_data") {}

} // namespace leonardo_controllers

PLUGINLIB_EXPORT_CLASS(leonardo_controllers::PSM2Controller, controller_interface::ControllerInterface)
