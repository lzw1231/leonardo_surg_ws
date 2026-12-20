
#include "mtm_controllers/base/fd_base_ee_controller.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <exception>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <unordered_set>

namespace mtm_controllers {

/**
 * @brief 构造 Omega 7 末端状态控制器。
 *
 * @param side 主手侧名称，例如 left 或 right。
 */
FDBaseEeController::FDBaseEeController(const std::string &side)
    : side_(side), logger_(rclcpp::get_logger("FdEeController." + side)) {}

/**
 * @brief 初始化控制器。
 *
 * 声明 joints、transform_translation 和 transform_rotation 参数。
 *
 * 同时分配固定大小的引用接口数据存储空间。
 *
 * 注意：
 * reference_interfaces_ 的地址会被导出的 CommandInterface 保存，
 * 因此后续不能对其执行 resize() 或 clear()。
 */
controller_interface::CallbackReturn FDBaseEeController::on_init() {
    try {
        auto node = get_node();

        // 声明七个硬件状态接口的名称。
        if (!node->has_parameter("joints")) {
            node->declare_parameter<std::vector<std::string>>("joints", std::vector<std::string>{});
        }

        // 外部平移参数，默认不进行平移。
        if (!node->has_parameter("transform_translation")) {
            node->declare_parameter<std::vector<double>>("transform_translation", std::vector<double>{0.0, 0.0, 0.0});
        }

        // 外部旋转参数，默认不进行旋转。
        if (!node->has_parameter("transform_rotation")) {
            node->declare_parameter<std::vector<double>>("transform_rotation", std::vector<double>{0.0, 0.0, 0.0});
        }

        // 一次性分配全部 11 个引用接口的数据空间。
        reference_interfaces_.assign(REF_SIZE, QNAN);

        // 状态接口下标在激活阶段重新绑定。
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
 * 检查 joints 参数：
 *
 * 1. 必须配置七个状态接口；
 * 2. 接口名称不能为空；
 * 3. 接口名称不能重复。
 *
 * 然后构造外部刚体变换。
 */
controller_interface::CallbackReturn
FDBaseEeController::on_configure(const rclcpp_lifecycle::State & /*previous_state*/) {

    try {
        joints_name_ = get_node()->get_parameter("joints").as_string_array();

        // Omega 7 专用控制器要求七个状态数据。
        if (joints_name_.size() != JOINT_COUNT) {
            RCLCPP_ERROR(logger_, "joints 必须配置 %zu 个状态接口，当前为 %zu 个", JOINT_COUNT, joints_name_.size());

            return controller_interface::CallbackReturn::ERROR;
        }

        // 检查接口名称是否为空或重复。
        std::unordered_set<std::string> unique_names;

        for (std::size_t i = 0; i < joints_name_.size(); ++i) {
            const auto &joint_name = joints_name_[i];

            if (joint_name.empty()) {
                RCLCPP_ERROR(logger_, "joints[%zu] 为空字符串", i);

                return controller_interface::CallbackReturn::ERROR;
            }

            if (!unique_names.insert(joint_name).second) {
                RCLCPP_ERROR(logger_, "joints 中存在重复名称：%s", joint_name.c_str());

                return controller_interface::CallbackReturn::ERROR;
            }
        }

        // 读取并构造外部刚体变换。
        if (!configure_transform()) {
            return controller_interface::CallbackReturn::ERROR;
        }

        // 状态接口下标在 on_activate() 阶段绑定。
        state_index_.assign(JOINT_COUNT, INVALID_INDEX);

        // 配置阶段将所有引用接口初始化为无效值。
        std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), QNAN);

    } catch (const std::exception &e) {
        RCLCPP_ERROR(logger_, "on_configure 失败：%s", e.what());

        return controller_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(logger_, "%s 末端状态控制器配置完成", side_.c_str());

    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 根据参数构造外部刚体变换。
 *
 * 平移参数：
 *
 *   [x, y, z]
 *
 * 旋转参数支持两种格式：
 *
 * 1. 三个元素 [a, b, c]：
 *
 *      R = Rz(a) * Ry(b) * Rx(c)
 *
 *    这是原版 EePoseBroadcaster 的实际旋转计算方式。
 *    为保证相同参数下得到相同末端位姿，这里必须保持原版定义。
 *
 * 2. 四个元素 [qx, qy, qz, qw]：
 *
 *    使用 Eigen::Quaterniond(w, x, y, z) 构造四元数。
 *
 * 空旋转数组表示单位旋转。
 */
bool FDBaseEeController::configure_transform() {
    const auto translation = get_node()->get_parameter("transform_translation").as_double_array();

    const auto rotation = get_node()->get_parameter("transform_rotation").as_double_array();

    // -------------------- 检查平移参数 --------------------

    Eigen::Vector3d translation_vector = Eigen::Vector3d::Zero();

    if (translation.empty()) {
        // 空数组对应零平移。
        translation_vector.setZero();

    } else if (translation.size() == 3U) {
        translation_vector << translation[0], translation[1], translation[2];

    } else {
        RCLCPP_ERROR(logger_, "transform_translation 必须为空或包含 3 个元素 [x, y, z]，当前为 %zu 个",
                     translation.size());

        return false;
    }

    // 平移参数必须是有限数值。
    for (std::size_t i = 0; i < 3U; ++i) {
        if (!std::isfinite(translation_vector[static_cast<Eigen::Index>(i)])) {
            RCLCPP_ERROR(logger_, "transform_translation[%zu] 不是有限数值", i);

            return false;
        }
    }

    // -------------------- 检查旋转参数 --------------------

    Eigen::Quaterniond rotation_quaternion = Eigen::Quaterniond::Identity();

    if (rotation.empty()) {
        // 空数组表示单位旋转。
        rotation_quaternion.setIdentity();

    } else if (rotation.size() == 3U) {
        // 三个角度必须是有限数值。
        for (std::size_t i = 0; i < 3U; ++i) {
            if (!std::isfinite(rotation[i])) {
                RCLCPP_ERROR(logger_, "transform_rotation[%zu] 不是有限数值", i);

                return false;
            }
        }

        /*
         * 重要：
         *
         * 严格沿用原版 EePoseBroadcaster 的旋转定义：
         *
         * rotation[0] 绕 Z 轴；
         * rotation[1] 绕 Y 轴；
         * rotation[2] 绕 X 轴。
         *
         * 旋转组合顺序：
         *
         * R = Rz(a) * Ry(b) * Rx(c)
         *
         * 不能改成 Rx(a) * Ry(b) * Rz(c)，
         * 否则相同 YAML 配置将产生不同的外部旋转矩阵。
         */
        const Eigen::AngleAxisd rotation_z(rotation[0], Eigen::Vector3d::UnitZ());

        const Eigen::AngleAxisd rotation_y(rotation[1], Eigen::Vector3d::UnitY());

        const Eigen::AngleAxisd rotation_x(rotation[2], Eigen::Vector3d::UnitX());

        rotation_quaternion = rotation_z * rotation_y * rotation_x;

    } else if (rotation.size() == 4U) {
        /*
         * 四元数参数顺序：
         *
         * [qx, qy, qz, qw]
         *
         * Eigen 构造函数参数顺序：
         *
         * Quaterniond(w, x, y, z)
         *
         * 因此需要调整参数顺序。
         */
        for (std::size_t i = 0; i < 4U; ++i) {
            if (!std::isfinite(rotation[i])) {
                RCLCPP_ERROR(logger_, "transform_rotation[%zu] 不是有限数值", i);

                return false;
            }
        }

        rotation_quaternion = Eigen::Quaterniond(rotation[3], rotation[0], rotation[1], rotation[2]);

        // 四元数不能是零四元数。
        if (rotation_quaternion.squaredNorm() <= 1e-24) {
            RCLCPP_ERROR(logger_, "transform_rotation 四元数不能是零四元数");

            return false;
        }

        // 将有效四元数归一化，保证得到合法旋转。
        rotation_quaternion.normalize();

    } else {
        RCLCPP_ERROR(logger_, "transform_rotation 必须为空、包含 3 个欧拉角或包含 4 个四元数元素");

        return false;
    }

    // -------------------- 构造刚体变换 --------------------

    transform_.setIdentity();

    transform_.linear() = rotation_quaternion.toRotationMatrix();

    transform_.translation() = translation_vector;

    RCLCPP_INFO(logger_, "%s 坐标变换配置完成：translation=[%.6f, %.6f, %.6f]", side_.c_str(), translation_vector.x(),
                translation_vector.y(), translation_vector.z());

    return true;
}

/**
 * @brief 配置硬件命令接口。
 *
 * 本控制器不直接向硬件发送命令。
 */
controller_interface::InterfaceConfiguration FDBaseEeController::command_interface_configuration() const {

    return {controller_interface::interface_configuration_type::NONE};
}

/**
 * @brief 配置硬件状态接口。
 *
 * 根据 joints_name_ 中的名称申请 position 状态接口。
 *
 * 每个名称都对应一个完整状态接口：
 *
 *   joint_name/position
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
 * @brief 查找并缓存七个 position 状态接口的下标。
 *
 * 根据接口前缀名称和接口名称进行匹配，
 * 不依赖 state_interfaces_ 的实际排列顺序。
 */
bool FDBaseEeController::bind_state_indices() {

    state_index_.assign(joints_name_.size(), INVALID_INDEX);

    for (std::size_t joint_index = 0; joint_index < joints_name_.size(); ++joint_index) {

        for (std::size_t interface_index = 0; interface_index < state_interfaces_.size(); ++interface_index) {

            const auto &state_interface = state_interfaces_[interface_index];

            if (state_interface.get_prefix_name() == joints_name_[joint_index] &&
                state_interface.get_interface_name() == hardware_interface::HW_IF_POSITION) {

                state_index_[joint_index] = interface_index;

                break;
            }
        }

        // 任意一个状态接口没有找到，都不能正常激活。
        if (state_index_[joint_index] == INVALID_INDEX) {
            RCLCPP_ERROR(logger_, "状态接口 %s/position 未找到", joints_name_[joint_index].c_str());

            return false;
        }
    }

    return true;
}

/**
 * @brief 激活控制器并绑定状态接口。
 */
controller_interface::CallbackReturn
FDBaseEeController::on_activate(const rclcpp_lifecycle::State & /*previous_state*/) {

    if (!bind_state_indices()) {
        RCLCPP_ERROR(logger_, "%s 状态接口绑定失败，控制器无法激活", side_.c_str());

        return controller_interface::CallbackReturn::ERROR;
    }

    // 激活时先将引用数据初始化为无效值。
    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), QNAN);

    RCLCPP_INFO(logger_, "%s 末端状态控制器激活成功", side_.c_str());

    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 停用控制器。
 *
 * 使缓存的状态接口下标失效，并清空引用数据。
 */
controller_interface::CallbackReturn
FDBaseEeController::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {

    std::fill(state_index_.begin(), state_index_.end(), INVALID_INDEX);

    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), QNAN);

    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 清理控制器配置。
 *
 * 不释放 reference_interfaces_ 的存储空间，
 * 避免已经导出的引用接口保存的地址失效。
 */
controller_interface::CallbackReturn
FDBaseEeController::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/) {

    joints_name_.clear();

    state_index_.clear();

    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), QNAN);

    transform_.setIdentity();

    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 读取指定状态接口的位置数据。
 *
 * @param joint_index joints_name_ 中的数据下标。
 *
 * @return 状态有效时返回对应数据，否则返回 NaN。
 */
double FDBaseEeController::read_joint_position(const std::size_t joint_index) const {

    // 检查 joints 下标。
    if (joint_index >= state_index_.size()) {
        return QNAN;
    }

    const std::size_t interface_index = state_index_[joint_index];

    // 检查缓存下标是否有效。
    if (interface_index == INVALID_INDEX || interface_index >= state_interfaces_.size()) {

        return QNAN;
    }

    // 获取状态接口数据。
    const auto value = state_interfaces_[interface_index].get_optional();

    return value.value_or(QNAN);
}

/**
 * @brief 更新订阅者输入。
 *
 * 本控制器没有订阅者输入，返回 OK。
 */
controller_interface::return_type
FDBaseEeController::update_reference_from_subscribers(const rclcpp::Time & /*time*/,
                                                      const rclcpp::Duration & /*period*/) {

    return controller_interface::return_type::OK;
}

/**
 * @brief 读取 Omega 7 末端状态并更新引用接口。
 *
 * 数据读取顺序：
 *
 *   [0] x
 *   [1] y
 *   [2] z
 *   [3] roll
 *   [4] pitch
 *   [5] yaw
 *   [6] gripper
 *
 * 位姿计算严格沿用原版 EePoseBroadcaster 的核心逻辑：
 *
 * 1. 使用 Rx(roll)*Ry(pitch)*Rz(yaw) 构造原始姿态；
 * 2. 将原始姿态和平移组合成原始末端位姿；
 * 3. 使用 transform_ 左乘原始末端位姿；
 * 4. 从变换后的旋转矩阵构造最终四元数；
 * 5. 输出位置和四元数。
 *
 * 夹爪角度不参与空间刚体变换，独立转发。
 */
controller_interface::return_type FDBaseEeController::update_and_write_commands(const rclcpp::Time & /*time*/,
                                                                                const rclcpp::Duration & /*period*/) {

    // -------------------- 读取七个硬件状态 --------------------

    const double x = read_joint_position(0U);
    const double y = read_joint_position(1U);
    const double z = read_joint_position(2U);

    const double roll = read_joint_position(3U);
    const double pitch = read_joint_position(4U);
    const double yaw = read_joint_position(5U);

    const double gripper = read_joint_position(6U);

    // -------------------- 检查位姿数据有效性 --------------------

    /*
     * 原版使用 std::isnan() 检查数据。
     *
     * 新版使用 std::isfinite()，除 NaN 外还会拒绝正无穷和负无穷。
     *
     * 只有完整的位置和姿态数据有效，才执行位姿计算。
     */
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(roll) || !std::isfinite(pitch) ||
        !std::isfinite(yaw)) {

        RCLCPP_DEBUG_THROTTLE(logger_, *get_node()->get_clock(), 1000, "%s 主手位姿数据无效，本周期不更新末端引用接口",
                              side_.c_str());

        // 保留上一周期的有效位姿。
        return controller_interface::return_type::OK;
    }

    // -------------------- 构造原始末端姿态 --------------------

    /*
     * 严格沿用原版 EePoseBroadcaster 的原始姿态定义：
     *
     *   q_source = q_roll * q_pitch * q_yaw
     *
     * 对应旋转矩阵：
     *
     *   R_source = Rx(roll) * Ry(pitch) * Rz(yaw)
     *
     * 注意这里与外部旋转参数的旋转顺序不同。
     */
    const Eigen::AngleAxisd roll_rotation(roll, Eigen::Vector3d::UnitX());

    const Eigen::AngleAxisd pitch_rotation(pitch, Eigen::Vector3d::UnitY());

    const Eigen::AngleAxisd yaw_rotation(yaw, Eigen::Vector3d::UnitZ());

    const Eigen::Quaterniond source_quaternion = roll_rotation * pitch_rotation * yaw_rotation;

    // -------------------- 构造原始末端位姿 --------------------

    /*
     * 使用单位刚体变换作为原始末端位姿。
     *
     * 原始旋转矩阵由四元数转换得到，
     * 原始平移向量由硬件读取的 XYZ 数据构成。
     */
    Eigen::Isometry3d source_pose = Eigen::Isometry3d::Identity();

    source_pose.linear() = source_quaternion.normalized().toRotationMatrix();

    source_pose.translation() = Eigen::Vector3d(x, y, z);

    // -------------------- 应用外部刚体变换 --------------------

    /*
     * 严格沿用原版：
     *
     *   pose_ = transform_ * pose_;
     *
     * 即外部变换左乘原始末端位姿。
     *
     * 对应：
     *
     *   p_out = R_transform * p_source + t_transform
     *
     *   R_out = R_transform * R_source
     */
    const Eigen::Isometry3d transformed_pose = transform_ * source_pose;

    // -------------------- 获取最终位置 --------------------

    const Eigen::Vector3d transformed_position = transformed_pose.translation();

    // -------------------- 获取最终姿态 --------------------

    /*
     * 重要：
     *
     * 原版是先将变换后的旋转矩阵放入 pose_，
     * 再通过 Eigen::Quaterniond(rotation_matrix) 构造四元数。
     *
     * 这里也采用相同的计算路径，而不是直接使用
     * transform_quaternion * source_quaternion。
     *
     * 这样可以尽可能保持原版四元数输出的数值行为，
     * 包括 Eigen 从旋转矩阵提取四元数时采用的符号表示。
     */
    const Eigen::Matrix3d transformed_rotation = transformed_pose.linear();

    const Eigen::Quaterniond transformed_quaternion(transformed_rotation);

    // -------------------- 提取最终欧拉角 --------------------

    /*
     * 原版没有单独输出欧拉角。
     *
     * 新版额外提供 Roll、Pitch、Yaw 引用接口。
     *
     * 如果外部旋转矩阵为单位矩阵，则直接保留原始硬件欧拉角，
     * 避免不必要的欧拉角重新分解造成角度分支变化。
     *
     * 如果存在外部旋转，则从最终旋转矩阵提取 XYZ 欧拉角。
     */
    const Eigen::Vector3d transformed_euler = transform_.linear().isIdentity(1e-12)
                                                  ? Eigen::Vector3d(roll, pitch, yaw)
                                                  : transformed_rotation.eulerAngles(0, 1, 2);

    // -------------------- 写入末端位置 --------------------

    reference_interfaces_[EE_X] = transformed_position.x();

    reference_interfaces_[EE_Y] = transformed_position.y();

    reference_interfaces_[EE_Z] = transformed_position.z();

    // -------------------- 写入末端四元数 --------------------

    reference_interfaces_[EE_QW] = transformed_quaternion.w();

    reference_interfaces_[EE_QX] = transformed_quaternion.x();

    reference_interfaces_[EE_QY] = transformed_quaternion.y();

    reference_interfaces_[EE_QZ] = transformed_quaternion.z();

    // -------------------- 写入末端欧拉角 --------------------

    reference_interfaces_[EE_ROLL] = transformed_euler.x();

    reference_interfaces_[EE_PITCH] = transformed_euler.y();

    reference_interfaces_[EE_YAW] = transformed_euler.z();

    // -------------------- 独立转发夹爪角度 --------------------

    /*
     * 夹爪角度不参与末端刚体变换。
     *
     * 如果夹爪数据无效，只将夹爪引用接口置为 NaN，
     * 不影响有效末端位姿的转发。
     */
    reference_interfaces_[EE_GRIPPER] = std::isfinite(gripper) ? gripper : QNAN;

    return controller_interface::return_type::OK;
}

/**
 * @brief 导出末端引用接口。
 *
 * 每个接口均指向 reference_interfaces_ 中对应元素的地址。
 *
 * 接口命名：
 *
 *   ee/x
 *   ee/y
 *   ee/z
 *   ee/qw
 *   ee/qx
 *   ee/qy
 *   ee/qz
 *   ee/roll
 *   ee/pitch
 *   ee/yaw
 *   ee/gripper
 *
 * 注意：
 * reference_interfaces_ 必须保持固定内存地址，
 * 不允许在导出接口之后执行 resize() 或 clear()。
 */
std::vector<hardware_interface::CommandInterface::SharedPtr> FDBaseEeController::on_export_reference_interfaces_list() {

    using CommandInterface = hardware_interface::CommandInterface;

    std::vector<CommandInterface::SharedPtr> interfaces;

    interfaces.reserve(REF_SIZE);

    const std::string controller_name = get_node()->get_name();

    interfaces.emplace_back(std::make_shared<CommandInterface>(controller_name, "ee/x", &reference_interfaces_[EE_X]));

    interfaces.emplace_back(std::make_shared<CommandInterface>(controller_name, "ee/y", &reference_interfaces_[EE_Y]));

    interfaces.emplace_back(std::make_shared<CommandInterface>(controller_name, "ee/z", &reference_interfaces_[EE_Z]));

    interfaces.emplace_back(
        std::make_shared<CommandInterface>(controller_name, "ee/qw", &reference_interfaces_[EE_QW]));

    interfaces.emplace_back(
        std::make_shared<CommandInterface>(controller_name, "ee/qx", &reference_interfaces_[EE_QX]));

    interfaces.emplace_back(
        std::make_shared<CommandInterface>(controller_name, "ee/qy", &reference_interfaces_[EE_QY]));

    interfaces.emplace_back(
        std::make_shared<CommandInterface>(controller_name, "ee/qz", &reference_interfaces_[EE_QZ]));

    interfaces.emplace_back(
        std::make_shared<CommandInterface>(controller_name, "ee/roll", &reference_interfaces_[EE_ROLL]));

    interfaces.emplace_back(
        std::make_shared<CommandInterface>(controller_name, "ee/pitch", &reference_interfaces_[EE_PITCH]));

    interfaces.emplace_back(
        std::make_shared<CommandInterface>(controller_name, "ee/yaw", &reference_interfaces_[EE_YAW]));

    interfaces.emplace_back(
        std::make_shared<CommandInterface>(controller_name, "ee/gripper", &reference_interfaces_[EE_GRIPPER]));

    return interfaces;
}

} // namespace mtm_controllers
