#include "mtm_controllers/base/fd_base_ee_controller.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <exception>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <unordered_set>

namespace mtm_controllers {

/**
 * @brief 构造主手末端状态控制器。
 *
 * @param side 主手侧名称，例如 left 或 right。
 */
FDBaseEeController::FDBaseEeController(const std::string &side)
    : side_(side), logger_(rclcpp::get_logger("FdEeController." + side)) {}

/**
 * @brief 初始化控制器。
 *
 * 这里只声明 joints 参数，并一次性分配引用接口数据。
 *
 * reference_interfaces_ 的内存地址会被导出的 CommandInterface
 * 保存，因此后续不能对其执行 resize() 或 clear()。
 */
controller_interface::CallbackReturn FDBaseEeController::on_init() {
    try {
        auto node = get_node();

        if (!node->has_parameter("joints")) {
            node->declare_parameter<std::vector<std::string>>("joints", std::vector<std::string>{});
        }

        // 为所有导出接口分配固定存储空间。
        reference_interfaces_.assign(REF_SIZE, QNAN);

        // 状态接口需要在激活阶段重新绑定。
        state_index_.clear();

    } catch (const std::exception &e) {
        RCLCPP_ERROR(logger_, "on_init 失败：%s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 配置控制器。
 *
 * 读取并检查 joints 参数：
 *
 * 1. 必须包含七个关节；
 * 2. 关节名称不能为空；
 * 3. 关节名称不能重复。
 */
controller_interface::CallbackReturn
FDBaseEeController::on_configure(const rclcpp_lifecycle::State & /* previous_state */) {
    try {
        joints_name_ = get_node()->get_parameter("joints").as_string_array();

        if (joints_name_.size() != JOINT_COUNT) {
            RCLCPP_ERROR(logger_, "joints 必须配置 %zu 个关节，当前为 %zu 个", JOINT_COUNT, joints_name_.size());

            return controller_interface::CallbackReturn::ERROR;
        }

        std::unordered_set<std::string> unique_names;

        for (std::size_t i = 0; i < joints_name_.size(); ++i) {
            const auto &joint_name = joints_name_[i];

            if (joint_name.empty()) {
                RCLCPP_ERROR(logger_, "joints[%zu] 为空字符串", i);

                return controller_interface::CallbackReturn::ERROR;
            }

            if (!unique_names.insert(joint_name).second) {
                RCLCPP_ERROR(logger_, "joints 中存在重复关节名称：%s", joint_name.c_str());

                return controller_interface::CallbackReturn::ERROR;
            }
        }

        // 状态接口下标在 on_activate() 中绑定。
        state_index_.assign(JOINT_COUNT, INVALID_INDEX);

        // 配置阶段将导出数据初始化为无效值。
        std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), QNAN);

    } catch (const std::exception &e) {
        RCLCPP_ERROR(logger_, "on_configure 失败：%s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(logger_, "%s 末端状态控制器配置完成", side_.c_str());

    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 配置命令接口。
 *
 * 本控制器只读取硬件状态，不直接向硬件写入命令，
 * 因此不申请任何硬件命令接口。
 */
controller_interface::InterfaceConfiguration FDBaseEeController::command_interface_configuration() const {
    return {controller_interface::interface_configuration_type::NONE};
}

/**
 * @brief 配置状态接口。
 *
 * 为 joints 参数中的每个关节申请 position 状态接口。
 */
controller_interface::InterfaceConfiguration FDBaseEeController::state_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;

    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    config.names.reserve(joints_name_.size());

    for (const auto &joint_name : joints_name_) {
        config.names.emplace_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
    }

    return config;
}

/**
 * @brief 查找并缓存各关节状态接口的下标。
 *
 * 该函数只在控制器激活时调用。控制周期内直接使用缓存下标，
 * 避免每个周期重复遍历状态接口。
 */
bool FDBaseEeController::bind_state_indices() {
    state_index_.assign(joints_name_.size(), INVALID_INDEX);

    for (std::size_t j = 0; j < joints_name_.size(); ++j) {
        for (std::size_t i = 0; i < state_interfaces_.size(); ++i) {
            const auto &state_interface = state_interfaces_[i];

            if (state_interface.get_prefix_name() == joints_name_[j] &&
                state_interface.get_interface_name() == hardware_interface::HW_IF_POSITION) {
                state_index_[j] = i;
                break;
            }
        }

        if (state_index_[j] == INVALID_INDEX) {
            RCLCPP_ERROR(logger_, "关节 %s 的 position 状态接口未找到", joints_name_[j].c_str());

            return false;
        }
    }

    return true;
}
/**
 * @brief 激活控制器。
 *
 * 激活时查找并缓存所有硬件状态接口的位置。
 * 如果任意一个状态接口不存在，则激活失败。
 */
controller_interface::CallbackReturn
FDBaseEeController::on_activate(const rclcpp_lifecycle::State & /* previous_state */) {
    if (!bind_state_indices()) {
        RCLCPP_ERROR(logger_, "%s 状态接口绑定失败，控制器无法激活", side_.c_str());

        return controller_interface::CallbackReturn::ERROR;
    }

    // 激活时先将所有导出数据设置为无效值。
    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), QNAN);

    RCLCPP_INFO(logger_, "%s 末端状态控制器激活成功", side_.c_str());

    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 停用控制器。
 *
 * 停用后使缓存的状态接口下标失效，
 * 同时清空已经导出的末端引用数据。
 */
controller_interface::CallbackReturn
FDBaseEeController::on_deactivate(const rclcpp_lifecycle::State & /* previous_state */) {
    std::fill(state_index_.begin(), state_index_.end(), INVALID_INDEX);

    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), QNAN);

    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 清理控制器。
 *
 * 注意：不能释放 reference_interfaces_ 的存储空间，
 * 因为已经导出的接口仍然保存着其中元素的地址。
 */
controller_interface::CallbackReturn
FDBaseEeController::on_cleanup(const rclcpp_lifecycle::State & /* previous_state */) {
    joints_name_.clear();
    state_index_.clear();

    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), QNAN);

    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 读取指定关节的位置状态。
 *
 * @param joint_index joints 参数中的关节下标。
 *
 * @return
 *   - 状态接口有效时，返回读取到的位置；
 *   - 下标无效、接口未绑定或状态不可用时，返回 NaN。
 */
double FDBaseEeController::read_joint_position(const std::size_t joint_index) const {
    if (joint_index >= state_index_.size()) {
        return QNAN;
    }

    const std::size_t interface_index = state_index_[joint_index];

    if (interface_index == INVALID_INDEX || interface_index >= state_interfaces_.size()) {
        return QNAN;
    }

    const auto value = state_interfaces_[interface_index].get_optional();

    return value.value_or(QNAN);
}

/**
 * @brief 更新订阅者输入。
 *
 * 本控制器没有订阅者命令，末端引用接口由
 * update_and_write_commands() 根据硬件状态更新。
 */
controller_interface::return_type
FDBaseEeController::update_reference_from_subscribers(const rclcpp::Time & /* time */,
                                                      const rclcpp::Duration & /* period */) {
    return controller_interface::return_type::OK;
}

/**
 * @brief 读取硬件状态并更新末端引用接口。
 *
 * 位置、欧拉角和夹爪数据经过有效性检查后直接转发。
 * 四元数根据硬件提供的 roll、pitch、yaw 计算。
 */
controller_interface::return_type FDBaseEeController::update_and_write_commands(const rclcpp::Time & /* time */,
                                                                                const rclcpp::Duration & /* period */) {
    const double x = read_joint_position(0);
    const double y = read_joint_position(1);
    const double z = read_joint_position(2);

    const double roll = read_joint_position(3);
    const double pitch = read_joint_position(4);
    const double yaw = read_joint_position(5);

    const double gripper = read_joint_position(6);

    // 位置和姿态必须全部有效，否则保持上一周期的末端数据。
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(roll) || !std::isfinite(pitch) ||
        !std::isfinite(yaw)) {
        RCLCPP_DEBUG_THROTTLE(logger_, *get_node()->get_clock(), 1000, "%s 主手位姿数据无效，本周期不更新末端引用接口",
                              side_.c_str());

        return controller_interface::return_type::OK;
    }

    // 位置数据直接转发。
    reference_interfaces_[EE_X] = x;
    reference_interfaces_[EE_Y] = y;
    reference_interfaces_[EE_Z] = z;

    // 欧拉角数据直接转发。
    reference_interfaces_[EE_ROLL] = roll;
    reference_interfaces_[EE_PITCH] = pitch;
    reference_interfaces_[EE_YAW] = yaw;

    // 根据固定的 Rx * Ry * Rz 顺序生成四元数。
    const Eigen::Quaterniond quaternion = Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()) *
                                          Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                                          Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ());

    const Eigen::Quaterniond normalized_quaternion = quaternion.normalized();

    reference_interfaces_[EE_QW] = normalized_quaternion.w();
    reference_interfaces_[EE_QX] = normalized_quaternion.x();
    reference_interfaces_[EE_QY] = normalized_quaternion.y();
    reference_interfaces_[EE_QZ] = normalized_quaternion.z();

    // 夹爪状态独立转发；无效时输出 NaN。
    reference_interfaces_[EE_GRIPPER] = std::isfinite(gripper) ? gripper : QNAN;

    return controller_interface::return_type::OK;
}
/**
 * @brief 导出末端引用接口。
 *
 * 每个导出接口都指向 reference_interfaces_ 中对应元素的地址。
 *
 * 注意：
 * reference_interfaces_ 在 on_init() 中完成内存分配后，
 * 后续不能执行 resize() 或 clear()，否则会导致接口内部保存的指针失效。
 */
std::vector<hardware_interface::CommandInterface::SharedPtr> FDBaseEeController::on_export_reference_interfaces_list() {
    using CommandInterface = hardware_interface::CommandInterface;

    std::vector<CommandInterface::SharedPtr> interfaces;
    interfaces.reserve(REF_SIZE);

    const std::string controller_name = get_node()->get_name();

    interfaces.emplace_back(std::make_shared<CommandInterface>(controller_name, "ee/x", &reference_interfaces_[0]));
    interfaces.emplace_back(std::make_shared<CommandInterface>(controller_name, "ee/y", &reference_interfaces_[1]));
    interfaces.emplace_back(std::make_shared<CommandInterface>(controller_name, "ee/z", &reference_interfaces_[2]));
    interfaces.emplace_back(std::make_shared<CommandInterface>(controller_name, "ee/qw", &reference_interfaces_[3]));
    interfaces.emplace_back(std::make_shared<CommandInterface>(controller_name, "ee/qx", &reference_interfaces_[4]));
    interfaces.emplace_back(std::make_shared<CommandInterface>(controller_name, "ee/qy", &reference_interfaces_[5]));
    interfaces.emplace_back(std::make_shared<CommandInterface>(controller_name, "ee/qz", &reference_interfaces_[6]));
    interfaces.emplace_back(std::make_shared<CommandInterface>(controller_name, "ee/roll", &reference_interfaces_[7]));
    interfaces.emplace_back(std::make_shared<CommandInterface>(controller_name, "ee/pitch", &reference_interfaces_[8]));
    interfaces.emplace_back(std::make_shared<CommandInterface>(controller_name, "ee/yaw", &reference_interfaces_[9]));
    interfaces.emplace_back(
        std::make_shared<CommandInterface>(controller_name, "ee/gripper", &reference_interfaces_[10]));

    return interfaces;
}

} // namespace mtm_controllers
