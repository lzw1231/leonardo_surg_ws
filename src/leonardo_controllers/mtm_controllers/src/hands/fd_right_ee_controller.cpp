#include "mtm_controllers/hands/fd_right_ee_controller.hpp"

namespace mtm_controllers {

FDRightEeController::FDRightEeController() : FDBaseEeController("fd_right") {}

} // namespace mtm_controllers

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mtm_controllers::FDRightEeController, controller_interface::ChainableControllerInterface)