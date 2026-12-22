#include "mtm_hardware/base/fd_base_hardware_interface.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <utility>

namespace mtm_hardware_interface {

FDBaseHardwareInterface::FDBaseHardwareInterface(const std::string &side)
    : side_(side), logger_(rclcpp::get_logger("mtm_hardware." + side_)) {}

FDBaseHardwareInterface::~FDBaseHardwareInterface() {
    // 即使生命周期回调没有正常走到 deactivate，也尽力释放设备。
    (void)disconnectFromDevice();
}

hardware_interface::CallbackReturn
FDBaseHardwareInterface::on_init(const hardware_interface::HardwareComponentInterfaceParams &params) {
    const auto &logger = logger_;

    const auto ret = hardware_interface::SystemInterface::on_init(params);
    if (ret != hardware_interface::CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(logger, "SystemInterface 初始化失败");
        return ret;
    }

    if (info_.joints.size() != EXPECTED_DOF) {
        RCLCPP_ERROR(logger, "Omega 7 需要配置 %zu 个 joint，实际配置 %zu 个", EXPECTED_DOF, info_.joints.size());
        return hardware_interface::CallbackReturn::ERROR;
    }

    for (const auto &joint : info_.joints) {
        if (!validateJointInterfaces(joint)) {
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    if (!parseHardwareParameters()) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    // 初始化状态、命令及惯性矩阵缓存，未读取到有效数据前以 NaN 标记。
    hw_states_position_.assign(EXPECTED_DOF, BUF_INIT_NAN);
    hw_states_velocity_.assign(EXPECTED_DOF, BUF_INIT_NAN);
    hw_states_effort_.assign(EXPECTED_DOF, BUF_INIT_NAN);
    hw_commands_effort_.assign(EXPECTED_DOF, BUF_INIT_NAN);
    hw_states_inertia_.assign(INERTIA_MATRIX_FLATTEN_SIZE, BUF_INIT_NAN);

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
FDBaseHardwareInterface::on_configure(const rclcpp_lifecycle::State &previous_state) {
    const auto &logger = logger_;
    const auto ret = hardware_interface::SystemInterface::on_configure(previous_state);

    if (ret != hardware_interface::CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(logger, "SystemInterface 配置失败");
        return ret;
    }

    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface::ConstSharedPtr> FDBaseHardwareInterface::on_export_state_interfaces() {
    std::vector<hardware_interface::StateInterface::ConstSharedPtr> interfaces;
    const std::size_t total_size = EXPECTED_DOF * 3U + INERTIA_MATRIX_FLATTEN_SIZE;

    interfaces.reserve(total_size);
    state_if_storage_.clear();
    state_if_storage_.reserve(total_size);

    for (std::size_t i = 0; i < EXPECTED_DOF; ++i) {
        const auto &joint_name = info_.joints[i].name;

        auto position = std::make_shared<hardware_interface::StateInterface>(
            joint_name, hardware_interface::HW_IF_POSITION, &hw_states_position_[i]);
        auto velocity = std::make_shared<hardware_interface::StateInterface>(
            joint_name, hardware_interface::HW_IF_VELOCITY, &hw_states_velocity_[i]);
        auto effort = std::make_shared<hardware_interface::StateInterface>(joint_name, hardware_interface::HW_IF_EFFORT,
                                                                           &hw_states_effort_[i]);

        state_if_storage_.push_back(position);
        state_if_storage_.push_back(velocity);
        state_if_storage_.push_back(effort);

        interfaces.emplace_back(position);
        interfaces.emplace_back(velocity);
        interfaces.emplace_back(effort);
    }

    for (std::size_t row = 0; row < 6U; ++row) {
        for (std::size_t col = row; col < 6U; ++col) {
            const std::size_t index = inertiaMatrixUpperTriangleIndex(row, col);

            const std::string interface_name =
                inertia_interface_name_ + "_" + std::to_string(row) + "_" + std::to_string(col);

            auto inertia = std::make_shared<hardware_interface::StateInterface>(inertia_interface_name_, interface_name,
                                                                                &hw_states_inertia_[index]);

            state_if_storage_.push_back(inertia);
            interfaces.emplace_back(inertia);
        }
    }

    return interfaces;
}

std::vector<hardware_interface::CommandInterface::SharedPtr> FDBaseHardwareInterface::on_export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface::SharedPtr> interfaces;
    interfaces.reserve(EXPECTED_DOF);

    command_storage_.clear();
    command_storage_.reserve(EXPECTED_DOF);

    for (std::size_t i = 0; i < EXPECTED_DOF; ++i) {
        auto command = std::make_shared<hardware_interface::CommandInterface>(
            info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_commands_effort_[i]);

        command_storage_.push_back(command);
        interfaces.push_back(command);
    }

    return interfaces;
}

hardware_interface::CallbackReturn
FDBaseHardwareInterface::on_activate(const rclcpp_lifecycle::State & /*previous_state*/) {
    const auto &logger = logger_;
    RCLCPP_INFO(logger, "正在激活硬件接口...");

    if (!connectToDevice()) {
        RCLCPP_ERROR(logger, "硬件设备连接或配置失败");
        (void)disconnectFromDevice();
        return hardware_interface::CallbackReturn::ERROR;
    }

    // DRD 自动校准。任一步骤失败均释放已经打开的设备资源。
    if (drdAutoInit(interface_id_) < 0) {
        RCLCPP_ERROR(logger, "drdAutoInit 失败: %s", dhdErrorGetLastStr());
        (void)disconnectFromDevice();
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (drdCheckInit(interface_id_) < 0) {
        RCLCPP_ERROR(logger, "drdCheckInit 失败: %s", dhdErrorGetLastStr());
        (void)disconnectFromDevice();
        return hardware_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(logger, "主动轴自动校准完成");

    if (drdStop(true, interface_id_) < 0) {
        RCLCPP_WARN(logger, "drdStop 失败: %s", dhdErrorGetLastStr());
    }

    // 激活时先把命令缓冲区置为 NaN，避免使用上次生命周期的旧命令。
    std::fill(hw_commands_effort_.begin(), hw_commands_effort_.end(), BUF_INIT_NAN);

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
FDBaseHardwareInterface::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {
    const auto &logger = logger_;
    RCLCPP_INFO(logger, "正在停用硬件接口...");

    // 先尝试输出零力，再关闭设备。
    if (isConnected_) {
        if (dhdSetForceAndTorqueAndGripperForce(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, interface_id_) < DHD_NO_ERROR) {
            RCLCPP_WARN(logger, "停用时发送零力失败: %s", dhdErrorGetLastStr());
        }
    }

    if (!disconnectFromDevice()) {
        RCLCPP_ERROR(logger, "硬件设备断开失败");
        return hardware_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(logger, "硬件设备已停用");
    return hardware_interface::CallbackReturn::SUCCESS;
}

bool FDBaseHardwareInterface::connectToDevice() {
    const auto &logger = logger_;

    if (isConnected_) {
        RCLCPP_WARN(logger, "设备已经连接，跳过重复打开");
        return true;
    }

    int major = 0;
    int minor = 0;
    int release = 0;
    int revision = 0;
    dhdGetSDKVersion(&major, &minor, &release, &revision);
    RCLCPP_INFO(logger, "DHD SDK 版本: %d.%d (Release %d / Revision %d)", major, minor, release, revision);

    if (interface_sn_ < 0) {
        RCLCPP_ERROR(logger, "必须配置有效的 interface_serial_number；当前实现按序列号打开设备");
        return false;
    }

    RCLCPP_INFO(logger, "尝试通过序列号 %d 打开设备...", interface_sn_);

    const int opened_id = dhdOpenSerial(interface_sn_);
    if (opened_id < 0) {
        RCLCPP_ERROR(logger, "dhdOpenSerial 失败: %s", dhdErrorGetLastStr());
        return false;
    }

    interface_id_ = static_cast<char>(opened_id);
    isConnected_ = true; // 从这里开始，任何失败路径都必须关闭设备。

    const int drd_id = drdOpenID(interface_id_);
    if (drd_id < 0) {
        RCLCPP_ERROR(logger, "drdOpenID 失败: %s", dhdErrorGetLastStr());
        (void)disconnectFromDevice();
        return false;
    }

    interface_id_ = static_cast<char>(drd_id);
    isDrdOpen_ = true;

    const char *system_name = dhdGetSystemName(interface_id_);
    RCLCPP_INFO(logger, "设备名称: %s", system_name != nullptr ? system_name : "unknown");

    std::uint16_t serial_number = 0;
    if (dhdGetSerialNumber(&serial_number, interface_id_) != DHD_NO_ERROR) {
        RCLCPP_WARN(logger, "无法获取设备序列号: %s", dhdErrorGetLastStr());
    } else {
        RCLCPP_INFO(logger, "设备序列号: %u", static_cast<unsigned>(serial_number));
    }

    RCLCPP_INFO(logger, "内部接口 ID: %d", static_cast<int>(interface_id_));

    RCLCPP_INFO(logger, "腕部自由度: %s", dhdHasWrist(interface_id_) ? "支持" : "不支持");

    double current_effector_mass = 0.0;
    if (dhdGetEffectorMass(&current_effector_mass, interface_id_) == DHD_NO_ERROR) {
        RCLCPP_INFO(logger, "当前末端质量: %.2f g", current_effector_mass * 1000.0);
    } else {
        RCLCPP_WARN(logger, "无法获取末端质量: %s", dhdErrorGetLastStr());
    }

    if (dhdSetMaxForce(DEFAULT_MAX_FORCE, interface_id_) < DHD_NO_ERROR) {
        RCLCPP_ERROR(logger, "设置最大输出力失败: %s", dhdErrorGetLastStr());
        (void)disconnectFromDevice();
        return false;
    }

    if (dhdSetBrakes(DHD_OFF, interface_id_) < DHD_NO_ERROR) {
        RCLCPP_WARN(logger, "释放制动器失败: %s", dhdErrorGetLastStr());
    }

    if (dhdEnableForce(DHD_ON, interface_id_) < DHD_NO_ERROR) {
        RCLCPP_ERROR(logger, "启用力反馈失败: %s", dhdErrorGetLastStr());
        (void)disconnectFromDevice();
        return false;
    }

    if (effector_mass_ > 0.0) {
        RCLCPP_INFO(logger, "设置末端质量: %.2f g", effector_mass_ * 1000.0);

        if (dhdSetEffectorMass(effector_mass_, interface_id_) < DHD_NO_ERROR) {
            RCLCPP_ERROR(logger, "设置末端质量失败: %s", dhdErrorGetLastStr());
            (void)disconnectFromDevice();
            return false;
        }
    }

    if (dhdSetGravityCompensation(DHD_ON, interface_id_) < DHD_NO_ERROR) {
        RCLCPP_ERROR(logger, "开启重力补偿失败: %s", dhdErrorGetLastStr());
        (void)disconnectFromDevice();
        return false;
    }

    RCLCPP_INFO(logger, "夹爪: %s", dhdHasGripper(interface_id_) ? "支持" : "不支持");

    if (dhdSetForceAndTorqueAndGripperForce(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, interface_id_) < DHD_NO_ERROR) {
        RCLCPP_ERROR(logger, "初始化零力输出失败: %s", dhdErrorGetLastStr());
        (void)disconnectFromDevice();
        return false;
    }

    if (!dhdHasWrist(interface_id_)) {
        RCLCPP_WARN(logger, "设备不支持腕部自由度，请确认 URDF 与设备型号匹配");
    }

    dhdSleep(0.1);
    RCLCPP_INFO(logger, "设备基本配置完成");
    return true;
}

bool FDBaseHardwareInterface::disconnectFromDevice() {
    const auto &logger = logger_;

    if (!isConnected_) {
        interface_id_ = -1;
        isDrdOpen_ = false;
        return true;
    }

    int close_result = -1;
    if (isDrdOpen_) {
        close_result = drdClose(interface_id_);
    } else {
        close_result = dhdClose(interface_id_);
    }

    if (close_result < DHD_NO_ERROR) {
        RCLCPP_ERROR(logger, "关闭 DHD/DRD 设备失败: %s", dhdErrorGetLastStr());
        return false;
    }

    RCLCPP_INFO(logger, "DHD/DRD 设备已关闭");
    interface_id_ = -1;
    isConnected_ = false;
    isDrdOpen_ = false;
    return true;
}

hardware_interface::return_type FDBaseHardwareInterface::read(const rclcpp::Time & /*time*/,
                                                              const rclcpp::Duration & /*period*/) {
    if (!isConnected_) {
        return hardware_interface::return_type::ERROR;
    }

    return readDeviceState() ? hardware_interface::return_type::OK : hardware_interface::return_type::ERROR;
}

hardware_interface::return_type FDBaseHardwareInterface::write(const rclcpp::Time & /*time*/,
                                                               const rclcpp::Duration & /*period*/) {
    if (!isConnected_) {
        return hardware_interface::return_type::ERROR;
    }

    return writeDeviceCommand() ? hardware_interface::return_type::OK : hardware_interface::return_type::ERROR;
}

bool FDBaseHardwareInterface::readDeviceState() {
    const auto &logger = logger_;

    // 每个 API 单独检查错误码，避免多个返回值相加后相互抵消。
    const auto check_api = [&logger](int result, const char *api_name) {
        if (result < DHD_NO_ERROR) {
            RCLCPP_ERROR(logger, "%s 调用失败: %s", api_name, dhdErrorGetLastStr());
            return false;
        }
        return true;
    };

    if (!check_api(
            dhdGetPosition(&hw_states_position_[0], &hw_states_position_[1], &hw_states_position_[2], interface_id_),
            "dhdGetPosition")) {
        return false;
    }

    if (!check_api(dhdGetOrientationRad(&hw_states_position_[3], &hw_states_position_[4], &hw_states_position_[5],
                                        interface_id_),
                   "dhdGetOrientationRad")) {
        return false;
    }

    if (!check_api(dhdGetGripperAngleRad(&hw_states_position_[6], interface_id_), "dhdGetGripperAngleRad")) {
        return false;
    }

    if (!check_api(dhdGetLinearVelocity(&hw_states_velocity_[0], &hw_states_velocity_[1], &hw_states_velocity_[2],
                                        interface_id_),
                   "dhdGetLinearVelocity")) {
        return false;
    }

    if (!check_api(dhdGetAngularVelocityRad(&hw_states_velocity_[3], &hw_states_velocity_[4], &hw_states_velocity_[5],
                                            interface_id_),
                   "dhdGetAngularVelocityRad")) {
        return false;
    }

    if (!check_api(dhdGetGripperAngularVelocityRad(&hw_states_velocity_[6], interface_id_),
                   "dhdGetGripperAngularVelocityRad")) {
        return false;
    }

    if (!check_api(dhdGetForceAndTorqueAndGripperForce(
                       &hw_states_effort_[0], &hw_states_effort_[1], &hw_states_effort_[2], &hw_states_effort_[3],
                       &hw_states_effort_[4], &hw_states_effort_[5], &hw_states_effort_[6], interface_id_),
                   "dhdGetForceAndTorqueAndGripperForce")) {
        return false;
    }

    double inertia_array[6][6]{};
    double joint_position[DHD_MAX_DOF]{};

    if (!check_api(dhdEnableExpertMode(), "dhdEnableExpertMode")) {
        return false;
    }

    const bool joint_angles_ok = check_api(dhdGetJointAngles(joint_position, interface_id_), "dhdGetJointAngles");

    const bool inertia_ok =
        joint_angles_ok && check_api(dhdJointAnglesToInertiaMatrix(joint_position, inertia_array, interface_id_),
                                     "dhdJointAnglesToInertiaMatrix");

    // 无论惯性矩阵计算是否成功，只要 expert mode 已开启就必须尝试关闭。
    const bool expert_mode_closed = check_api(dhdDisableExpertMode(), "dhdDisableExpertMode");

    if (!joint_angles_ok || !inertia_ok || !expert_mode_closed) {
        return false;
    }

    for (std::size_t row = 0; row < 6U; ++row) {
        for (std::size_t col = row; col < 6U; ++col) {
            const std::size_t index = inertiaMatrixUpperTriangleIndex(row, col);
            hw_states_inertia_[index] = inertia_array[row][col];
        }
    }

    return true;
}

bool FDBaseHardwareInterface::validateAndClampCommand() {
    // 任何一个分量不是有限数，整个命令都置零，避免把 NaN/Inf 送入设备。
    for (const double value : hw_commands_effort_) {
        if (!std::isfinite(value)) {
            std::fill(hw_commands_effort_.begin(), hw_commands_effort_.end(), 0.0);
            return false;
        }
    }

    // 限制平移力的合力模长，而不是分别限制 xyz，避免合力超过设定上限。
    const double fx = hw_commands_effort_[0];
    const double fy = hw_commands_effort_[1];
    const double fz = hw_commands_effort_[2];
    const double force_norm = std::sqrt(fx * fx + fy * fy + fz * fz);

    if (force_norm > DEFAULT_MAX_FORCE && force_norm > 0.0) {
        const double scale = DEFAULT_MAX_FORCE / force_norm;
        hw_commands_effort_[0] *= scale;
        hw_commands_effort_[1] *= scale;
        hw_commands_effort_[2] *= scale;
    }

    return true;
}

bool FDBaseHardwareInterface::writeDeviceCommand() {
    const auto &logger = logger_;

    // 非有限命令会被清零；此处仍发送零力，并返回 ERROR 通知上层控制器。
    const bool command_valid = validateAndClampCommand();

    const int result = dhdSetForceAndTorqueAndGripperForce(
        hw_commands_effort_[0], hw_commands_effort_[1], hw_commands_effort_[2], hw_commands_effort_[3],
        hw_commands_effort_[4], hw_commands_effort_[5], hw_commands_effort_[6], interface_id_);

    if (result < DHD_NO_ERROR) {
        RCLCPP_ERROR(logger, "dhdSetForceAndTorqueAndGripperForce 失败: %s", dhdErrorGetLastStr());
        return false;
    }

    return command_valid;
}

bool FDBaseHardwareInterface::validateJointInterfaces(const hardware_interface::ComponentInfo &joint) {
    const auto &logger = logger_;

    if (joint.command_interfaces.size() != 1U || joint.command_interfaces[0].name != hardware_interface::HW_IF_EFFORT) {
        RCLCPP_ERROR(logger, "Joint '%s' 必须且只能配置一个 effort 命令接口", joint.name.c_str());
        return false;
    }

    if (joint.state_interfaces.size() != 3U) {
        RCLCPP_ERROR(logger, "Joint '%s' 必须配置 position/velocity/effort 三个状态接口", joint.name.c_str());
        return false;
    }

    const char *expected[] = {hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
                              hardware_interface::HW_IF_EFFORT};

    for (std::size_t i = 0; i < 3U; ++i) {
        if (joint.state_interfaces[i].name != expected[i]) {
            RCLCPP_ERROR(logger, "Joint '%s' 状态接口[%zu] 应为 '%s'，实际为 '%s'", joint.name.c_str(), i, expected[i],
                         joint.state_interfaces[i].name.c_str());
            return false;
        }
    }

    return true;
}

bool FDBaseHardwareInterface::parseHardwareParameters() {
    const auto &logger = logger_;

    try {
        const auto serial_it = info_.hardware_parameters.find("interface_serial_number");
        if (serial_it == info_.hardware_parameters.end()) {
            RCLCPP_ERROR(logger, "缺少必需参数 interface_serial_number");
            return false;
        }

        std::size_t parsed_chars = 0U;
        interface_sn_ = std::stoi(serial_it->second, &parsed_chars);
        if (parsed_chars != serial_it->second.size() || interface_sn_ < 0) {
            RCLCPP_ERROR(logger, "interface_serial_number 参数无效: '%s'", serial_it->second.c_str());
            return false;
        }

        const auto inertia_it = info_.hardware_parameters.find("inertia_interface_name");
        inertia_interface_name_ = inertia_it != info_.hardware_parameters.end() ? inertia_it->second : "fd_inertia";

        if (inertia_interface_name_.empty()) {
            RCLCPP_ERROR(logger, "inertia_interface_name 不能为空");
            return false;
        }

        const auto mass_it = info_.hardware_parameters.find("effector_mass");
        if (mass_it != info_.hardware_parameters.end()) {
            effector_mass_ = hardware_interface::stod(mass_it->second);
            if (!std::isfinite(effector_mass_) || effector_mass_ < 0.0) {
                RCLCPP_ERROR(logger, "effector_mass 必须是有限的非负数");
                return false;
            }
        } else {
            effector_mass_ = -1.0;
        }

        // 兼容读取旧配置项，但设备 ID 实际由 dhdOpenSerial() 返回。
        const auto id_it = info_.hardware_parameters.find("interface_id");
        if (id_it != info_.hardware_parameters.end()) {
            RCLCPP_INFO(logger, "检测到 interface_id='%s'。设备 ID 将以 dhdOpenSerial() 返回值为准。",
                        id_it->second.c_str());
        }

        RCLCPP_INFO(logger, "设备序列号: %d", interface_sn_);
        RCLCPP_INFO(logger, "惯性矩阵接口名: %s", inertia_interface_name_.c_str());
        if (effector_mass_ > 0.0) {
            RCLCPP_INFO(logger, "末端执行器质量: %.6f kg", effector_mass_);
        }

    } catch (const std::exception &e) {
        RCLCPP_ERROR(logger, "解析硬件参数失败: %s", e.what());
        return false;
    }

    return true;
}

} // namespace mtm_hardware_interface