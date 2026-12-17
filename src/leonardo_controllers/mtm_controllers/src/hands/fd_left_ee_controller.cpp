#include "mtm_controllers/hands/fd_left_ee_controller.hpp"

namespace mtm_controllers {

FDLeftEeController::FDLeftEeController() : FDBaseEeController("fd_left") {}

} // namespace mtm_controllers

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mtm_controllers::FDLeftEeController, controller_interface::ChainableControllerInterface)