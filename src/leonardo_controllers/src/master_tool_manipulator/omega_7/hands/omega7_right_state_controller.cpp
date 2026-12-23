
#include "leonardo_controllers/master_tool_manipulator/omega_7/hands/omega7_right_state_controller.hpp"

#include <pluginlib/class_list_macros.hpp>

namespace leonardo_controllers {

// =============================================================================
// 构造函数
// =============================================================================

Omega7RightStateController::Omega7RightStateController() : Omega7BaseStateController("right") {}

} // namespace leonardo_controllers

// =============================================================================
// Pluginlib 插件导出
// =============================================================================

PLUGINLIB_EXPORT_CLASS(leonardo_controllers::Omega7RightStateController,
                       controller_interface::ChainableControllerInterface)
