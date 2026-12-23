#include "leonardo_controllers/master_tool_manipulator/omega_7/base/omega7_base_state_controller.hpp"

#include <array>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

namespace leonardo_controllers {

namespace {

// Omega 7 七个关节的固定名称后缀。
constexpr std::array<const char *, 7> JOINT_SUFFIXES = {"x", "y", "z", "roll", "pitch", "yaw", "gripper"};

} // namespace

// =============================================================================
// 构造函数
// =============================================================================

Omega7BaseStateController::Omega7BaseStateController(const std::string &side)
    : side_(side), logger_(rclcpp::get_logger("leonardo_controllers.omega_7." + side)) {
    // 初始化状态接口索引，表示当前尚未绑定状态接口。
    state_indices_.fill(INVALID_INDEX);
}

// =============================================================================
// 初始化
// =============================================================================

controller_interface::CallbackReturn Omega7BaseStateController::on_init() {
    // 检查设备侧别是否合法。
    if (side_ != "left" && side_ != "right") {
        RCLCPP_ERROR(logger_, "Invalid Omega 7 side: '%s'.", side_.c_str());

        return controller_interface::CallbackReturn::ERROR;
    }

    // 根据设备侧别生成七个关节的完整名称。
    for (std::size_t i = 0; i < JOINT_COUNT; ++i) {
        joint_names_[i] = "omega_7_" + side_ + "_" + JOINT_SUFFIXES[i];
    }

    /*
     * 初始化 ChainableControllerInterface 基类提供的引用接口存储。
     *
     * 必须保证内部存储元素数量与导出的引用接口数量一致。
     * 本控制器需要导出七个引用接口，因此存储空间初始化为七个元素。
     */
    reference_interfaces_.assign(JOINT_COUNT, QNAN);

    // 初始化状态接口索引。
    state_indices_.fill(INVALID_INDEX);

    return controller_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
// 配置
// =============================================================================

controller_interface::CallbackReturn
Omega7BaseStateController::on_configure(const rclcpp_lifecycle::State & /*previous_state*/) {
    // 清除之前可能存在的接口索引。
    state_indices_.fill(INVALID_INDEX);

    // 重置基类引用接口数据。
    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), QNAN);

    RCLCPP_INFO(logger_, "Omega 7 %s state controller configured.", side_.c_str());

    return controller_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
// 命令接口配置
// =============================================================================

controller_interface::InterfaceConfiguration Omega7BaseStateController::command_interface_configuration() const {
    // 本控制器只读取硬件状态，不申请硬件命令接口。
    return {controller_interface::interface_configuration_type::NONE};
}

// =============================================================================
// 状态接口配置
// =============================================================================

controller_interface::InterfaceConfiguration Omega7BaseStateController::state_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;

    // 采用单独指定接口名称的方式申请状态接口。
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    config.names.reserve(JOINT_COUNT);

    // 按固定顺序申请七个 position 状态接口。
    for (const auto &joint_name : joint_names_) {
        config.names.emplace_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
    }

    return config;
}

// =============================================================================
// 绑定状态接口
// =============================================================================

bool Omega7BaseStateController::bind_state_indices() {
    // 先将全部索引重置为无效状态。
    state_indices_.fill(INVALID_INDEX);

    // 逐个查找七个关节对应的 position 状态接口。
    for (std::size_t joint_index = 0; joint_index < JOINT_COUNT; ++joint_index) {

        for (std::size_t interface_index = 0; interface_index < state_interfaces_.size(); ++interface_index) {

            const auto &state_interface = state_interfaces_[interface_index];

            // 同时匹配关节名称和接口名称，避免接口顺序变化造成错误绑定。
            if (state_interface.get_prefix_name() == joint_names_[joint_index] &&
                state_interface.get_interface_name() == hardware_interface::HW_IF_POSITION) {

                state_indices_[joint_index] = interface_index;
                break;
            }
        }

        // 任意一个状态接口缺失，都视为绑定失败。
        if (state_indices_[joint_index] == INVALID_INDEX) {
            RCLCPP_ERROR(logger_, "Position state interface not found: %s/position", joint_names_[joint_index].c_str());

            return false;
        }
    }

    return true;
}

// =============================================================================
// 激活
// =============================================================================

controller_interface::CallbackReturn
Omega7BaseStateController::on_activate(const rclcpp_lifecycle::State & /*previous_state*/) {
    // 激活时重新绑定状态接口，确保索引与当前接口集合一致。
    if (!bind_state_indices()) {
        RCLCPP_ERROR(logger_, "Failed to bind Omega 7 %s state interfaces.", side_.c_str());

        return controller_interface::CallbackReturn::ERROR;
    }

    // 激活后先将引用接口置为 NaN，等待实时更新。
    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), QNAN);

    RCLCPP_INFO(logger_, "Omega 7 %s state controller activated.", side_.c_str());

    return controller_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
// 停用
// =============================================================================

controller_interface::CallbackReturn
Omega7BaseStateController::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {
    // 停用时清除状态接口索引。
    state_indices_.fill(INVALID_INDEX);

    // 清除引用接口数据。
    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), QNAN);

    return controller_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
// 清理
// =============================================================================

controller_interface::CallbackReturn
Omega7BaseStateController::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/) {
    // 清除状态接口索引。
    state_indices_.fill(INVALID_INDEX);

    // 清除引用接口数据。
    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), QNAN);

    return controller_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
// 读取位置状态
// =============================================================================

double Omega7BaseStateController::read_joint_position(const std::size_t joint_index) const {
    // 检查关节索引范围。
    if (joint_index >= JOINT_COUNT) {
        return QNAN;
    }

    const std::size_t interface_index = state_indices_[joint_index];

    // 检查状态接口索引是否有效。
    if (interface_index == INVALID_INDEX || interface_index >= state_interfaces_.size()) {
        return QNAN;
    }

    // 读取状态接口数据。
    const auto value = state_interfaces_[interface_index].get_optional();

    // 数据不可用时返回 NaN。
    return value.value_or(QNAN);
}

// =============================================================================
// 更新订阅者引用
// =============================================================================

controller_interface::return_type
Omega7BaseStateController::update_reference_from_subscribers(const rclcpp::Time & /*time*/,
                                                             const rclcpp::Duration & /*period*/) {
    // 本控制器没有订阅者输入，无需更新订阅者引用。
    return controller_interface::return_type::OK;
}

// =============================================================================
// 状态转发
// =============================================================================

controller_interface::return_type
Omega7BaseStateController::update_and_write_commands(const rclcpp::Time & /*time*/,
                                                     const rclcpp::Duration & /*period*/) {
    // 按固定顺序读取七个关节的位置状态并写入引用接口数据区。
    for (std::size_t i = 0; i < JOINT_COUNT; ++i) {
        reference_interfaces_[i] = read_joint_position(i);
    }

    return controller_interface::return_type::OK;
}

// =============================================================================
// 导出引用接口
// =============================================================================

std::vector<hardware_interface::CommandInterface> Omega7BaseStateController::on_export_reference_interfaces() {
    std::vector<hardware_interface::CommandInterface> interfaces;

    interfaces.reserve(JOINT_COUNT);

    // 使用控制器节点名称作为引用接口前缀。
    const std::string controller_name = get_node()->get_name();

    // 为七个关节分别创建引用接口。
    for (std::size_t i = 0; i < JOINT_COUNT; ++i) {
        interfaces.emplace_back(controller_name, joint_names_[i] + "/" + hardware_interface::HW_IF_POSITION,
                                &reference_interfaces_[i]);
    }

    return interfaces;
}

} // namespace leonardo_controllers