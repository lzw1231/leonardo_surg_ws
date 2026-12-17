#pragma once

#include "mtm_controllers/base/fd_base_ee_controller.hpp"

namespace mtm_controllers {

class MTM_CONTROLLERS_PUBLIC FDRightEeController final : public FDBaseEeController {
  public:
    RCLCPP_SHARED_PTR_DEFINITIONS(FDRightEeController);
    FDRightEeController();
};

} // namespace mtm_controllers