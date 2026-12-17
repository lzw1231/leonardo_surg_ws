#pragma once

#include "mtm_controllers/base/fd_base_ee_controller.hpp"

namespace mtm_controllers {

class MTM_CONTROLLERS_PUBLIC FDLeftEeController final : public FDBaseEeController {
  public:
    RCLCPP_SHARED_PTR_DEFINITIONS(FDLeftEeController);
    FDLeftEeController();
};

} // namespace mtm_controllers