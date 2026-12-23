
#pragma once

#include "leonardo_controllers/master_tool_manipulator/omega_7/base/omega7_base_state_controller.hpp"
#include "leonardo_controllers/visibility_control.hpp"

namespace leonardo_controllers {

/**
 * @brief Omega 7 右侧主手状态控制器。
 *
 * 继承公共状态控制器，负责读取右侧 Omega 7 的七个关节位置状态，
 * 并将其转发至下游控制器。
 */
class LEONARDO_CONTROLLERS_PUBLIC Omega7RightStateController : public Omega7BaseStateController {
  public:
    /**
     * @brief 默认构造函数。
     *
     * 指定使用右侧 Omega 7 设备。
     */
    Omega7RightStateController();
};

} // namespace leonardo_controllers
