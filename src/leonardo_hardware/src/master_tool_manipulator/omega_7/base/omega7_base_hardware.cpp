#include "leonardo_hardware/master_tool_manipulator/omega_7/base/omega7_base_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <fd_vendor/fd_sdk.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <string>
#include <utility>

namespace leonardo_hardware {

namespace {

constexpr std::array<const char *, 7> JOINT_SUFFIXES = {"x", "y", "z", "roll", "pitch", "yaw", "gripper"};

constexpr std::array<const char *, 3> REQUIRED_STATE_INTERFACES = {
    hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_EFFORT};

} // namespace

// =============================================================================
// 构造与析构
// =============================================================================

Omega7BaseHardware::Omega7BaseHardware(const std::string &side)
    : side_(side), logger_(rclcpp::get_logger("leonardo_hardware.omega_7." + side)) {
    hw_states_position_.fill(INITIAL_VALUE);
    hw_states_velocity_.fill(INITIAL_VALUE);
    hw_states_effort_.fill(INITIAL_VALUE);
    hw_states_inertia_.fill(INITIAL_VALUE);
    hw_commands_effort_.fill(INITIAL_VALUE);
}

Omega7BaseHardware::~Omega7BaseHardware() { disconnectFromDevice(); }

// =============================================================================
// ros2_control 初始化
// =============================================================================

hardware_interface::CallbackReturn
Omega7BaseHardware::on_init(const hardware_interface::HardwareComponentInterfaceParams &params) {

    // 首先调用父类初始化，完成硬件信息、接口描述等基础数据的初始化。
    if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {

        RCLCPP_ERROR(logger_, "Omega 7 %s hardware interface initialization failed.", side_.c_str());

        return hardware_interface::CallbackReturn::ERROR;
    }

    // 验证设备侧别。
    if (side_ != "left" && side_ != "right") {
        RCLCPP_ERROR(logger_, "Invalid Omega 7 side: '%s'.", side_.c_str());

        return hardware_interface::CallbackReturn::ERROR;
    }

    // 验证关节数量。
    if (info_.joints.size() != DOF) {
        RCLCPP_ERROR(logger_, "Omega 7 %s requires exactly %zu joints, but %zu were provided.", side_.c_str(), DOF,
                     info_.joints.size());

        return hardware_interface::CallbackReturn::ERROR;
    }

    // 验证关节名称、顺序及接口定义。
    if (!validateJointInterfaces()) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    // 解析并验证硬件参数。
    if (!parseHardwareParameters()) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    // 初始化状态和命令缓存。
    hw_states_position_.fill(INITIAL_VALUE);
    hw_states_velocity_.fill(INITIAL_VALUE);
    hw_states_effort_.fill(INITIAL_VALUE);
    hw_states_inertia_.fill(INITIAL_VALUE);
    hw_commands_effort_.fill(INITIAL_VALUE);

    RCLCPP_INFO(logger_, "Omega 7 %s hardware interface initialized.", side_.c_str());

    return hardware_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
// 生命周期：配置
// =============================================================================

hardware_interface::CallbackReturn
Omega7BaseHardware::on_configure(const rclcpp_lifecycle::State & /*previous_state*/) {
    RCLCPP_INFO(logger_, "Configuring Omega 7 %s hardware interface.", side_.c_str());

    return hardware_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
// 生命周期：激活
// =============================================================================

hardware_interface::CallbackReturn Omega7BaseHardware::on_activate(const rclcpp_lifecycle::State & /*previous_state*/) {
    RCLCPP_INFO(logger_, "Activating Omega 7 %s hardware interface.", side_.c_str());

    if (!connectToDevice()) {
        RCLCPP_ERROR(logger_, "Failed to connect Omega 7 %s device.", side_.c_str());

        return hardware_interface::CallbackReturn::ERROR;
    }

    if (drdAutoInit(interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "DRD automatic initialization failed for Omega 7 %s.", side_.c_str());

        disconnectFromDevice();
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (drdCheckInit(interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "DRD initialization check failed for Omega 7 %s.", side_.c_str());

        disconnectFromDevice();
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (drdStop(true, interface_id_) < 0) {
        RCLCPP_WARN(logger_, "DRD stop operation returned an error for Omega 7 %s.", side_.c_str());
    }

    hw_commands_effort_.fill(0.0);

    RCLCPP_INFO(logger_, "Omega 7 %s device activated successfully.", side_.c_str());

    return hardware_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
// 生命周期：停用
// =============================================================================

hardware_interface::CallbackReturn
Omega7BaseHardware::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {
    RCLCPP_INFO(logger_, "Deactivating Omega 7 %s hardware interface.", side_.c_str());

    bool zero_force_success = true;

    if (isConnected_) {
        const int result = dhdSetForceAndTorqueAndGripperForce(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, interface_id_);

        if (result < 0) {
            zero_force_success = false;

            RCLCPP_ERROR(logger_, "Failed to send zero force to Omega 7 %s.", side_.c_str());
        }
    }

    const bool disconnect_success = disconnectFromDevice();

    if (!zero_force_success || !disconnect_success) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    return hardware_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
// 状态接口导出
// =============================================================================

std::vector<hardware_interface::StateInterface::ConstSharedPtr> Omega7BaseHardware::on_export_state_interfaces() {
    std::vector<hardware_interface::StateInterface::ConstSharedPtr> state_interfaces;

    state_interfaces.reserve(DOF * 3U + INERTIA_SIZE);

    for (std::size_t i = 0; i < DOF; ++i) {
        const std::string joint_name = info_.joints[i].name;

        state_interfaces.emplace_back(std::make_shared<hardware_interface::StateInterface>(
            joint_name, hardware_interface::HW_IF_POSITION, &hw_states_position_[i]));

        state_interfaces.emplace_back(std::make_shared<hardware_interface::StateInterface>(
            joint_name, hardware_interface::HW_IF_VELOCITY, &hw_states_velocity_[i]));

        state_interfaces.emplace_back(std::make_shared<hardware_interface::StateInterface>(
            joint_name, hardware_interface::HW_IF_EFFORT, &hw_states_effort_[i]));
    }

    for (std::size_t row = 0; row < CARTESIAN_DOF; ++row) {
        for (std::size_t col = row; col < CARTESIAN_DOF; ++col) {
            const std::size_t index = inertiaMatrixUpperTriangleIndex(row, col);

            const std::string interface_name =
                inertia_interface_name_ + "_" + std::to_string(row) + "_" + std::to_string(col);

            state_interfaces.emplace_back(std::make_shared<hardware_interface::StateInterface>(
                inertia_interface_name_, interface_name, &hw_states_inertia_[index]));
        }
    }

    return state_interfaces;
}

// =============================================================================
// 命令接口导出
// =============================================================================

std::vector<hardware_interface::CommandInterface::SharedPtr> Omega7BaseHardware::on_export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface::SharedPtr> command_interfaces;

    command_interfaces.reserve(DOF);

    for (std::size_t i = 0; i < DOF; ++i) {
        command_interfaces.emplace_back(std::make_shared<hardware_interface::CommandInterface>(
            info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_commands_effort_[i]));
    }

    return command_interfaces;
}

// =============================================================================
// ros2_control 读取
// =============================================================================

hardware_interface::return_type Omega7BaseHardware::read(const rclcpp::Time & /*time*/,
                                                         const rclcpp::Duration & /*period*/) {
    if (!isConnected_) {
        RCLCPP_ERROR(logger_, "Omega 7 %s device is not connected.", side_.c_str());

        return hardware_interface::return_type::ERROR;
    }

    if (!readDeviceState()) {
        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
}

// =============================================================================
// ros2_control 写入
// =============================================================================

hardware_interface::return_type Omega7BaseHardware::write(const rclcpp::Time & /*time*/,
                                                          const rclcpp::Duration & /*period*/) {
    if (!isConnected_) {
        return hardware_interface::return_type::ERROR;
    }

    if (!writeDeviceCommand()) {
        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
}

// =============================================================================
// 关节接口校验
// =============================================================================

bool Omega7BaseHardware::validateJointInterfaces() const {
    for (std::size_t i = 0; i < DOF; ++i) {
        const auto &joint = info_.joints[i];

        const std::string expected_joint_name = i >= DOF ? std::string{} : "omega_7_" + side_ + "_" + JOINT_SUFFIXES[i];

        if (joint.name != expected_joint_name) {
            RCLCPP_ERROR(logger_, "Joint order/name mismatch at index %zu: expected '%s', got '%s'.", i,
                         expected_joint_name.c_str(), joint.name.c_str());

            return false;
        }

        if (joint.command_interfaces.size() != 1U) {
            RCLCPP_ERROR(logger_, "Joint '%s' must have exactly one command interface.", joint.name.c_str());

            return false;
        }

        if (joint.command_interfaces[0].name != hardware_interface::HW_IF_EFFORT) {
            RCLCPP_ERROR(logger_, "Joint '%s' command interface must be 'effort'.", joint.name.c_str());

            return false;
        }

        if (joint.state_interfaces.size() != 3U) {
            RCLCPP_ERROR(logger_, "Joint '%s' must have exactly three state interfaces.", joint.name.c_str());

            return false;
        }

        for (std::size_t j = 0; j < REQUIRED_STATE_INTERFACES.size(); ++j) {
            if (joint.state_interfaces[j].name != REQUIRED_STATE_INTERFACES[j]) {
                RCLCPP_ERROR(logger_, "Joint '%s' state interface order is invalid at index %zu.", joint.name.c_str(),
                             j);

                return false;
            }
        }
    }

    return true;
}

// =============================================================================
// 硬件参数解析
// =============================================================================

bool Omega7BaseHardware::parseHardwareParameters() {
    const auto serial_it = info_.hardware_parameters.find("interface_serial_number");

    if (serial_it == info_.hardware_parameters.end()) {
        RCLCPP_ERROR(logger_, "Missing required parameter 'interface_serial_number'.");

        return false;
    }

    try {
        std::size_t parsed_length = 0U;

        const int serial_number = std::stoi(serial_it->second, &parsed_length);

        if (parsed_length != serial_it->second.size() || serial_number < 0) {
            RCLCPP_ERROR(logger_, "Invalid interface serial number: '%s'.", serial_it->second.c_str());

            return false;
        }

        interface_sn_ = serial_number;
    } catch (const std::exception &exception) {
        RCLCPP_ERROR(logger_, "Failed to parse interface serial number: %s", exception.what());

        return false;
    }

    const auto inertia_it = info_.hardware_parameters.find("inertia_interface_name");

    if (inertia_it != info_.hardware_parameters.end()) {
        inertia_interface_name_ = inertia_it->second;
    }

    if (inertia_interface_name_.empty()) {
        RCLCPP_ERROR(logger_, "Parameter 'inertia_interface_name' cannot be empty.");

        return false;
    }

    const auto mass_it = info_.hardware_parameters.find("effector_mass");

    if (mass_it != info_.hardware_parameters.end()) {
        try {
            std::size_t parsed_length = 0U;

            const double mass = std::stod(mass_it->second, &parsed_length);

            if (parsed_length != mass_it->second.size() || !std::isfinite(mass) || mass < 0.0) {
                RCLCPP_ERROR(logger_, "Invalid effector mass: '%s'.", mass_it->second.c_str());

                return false;
            }

            effector_mass_ = mass;
        } catch (const std::exception &exception) {
            RCLCPP_ERROR(logger_, "Failed to parse effector mass: %s", exception.what());

            return false;
        }
    } else {
        effector_mass_ = -1.0;
    }

    RCLCPP_INFO(logger_, "Omega 7 %s serial number: %d", side_.c_str(), interface_sn_);

    RCLCPP_INFO(logger_, "Omega 7 %s inertia interface: %s", side_.c_str(), inertia_interface_name_.c_str());

    return true;
}

// =============================================================================
// 连接设备
// =============================================================================

bool Omega7BaseHardware::connectToDevice() {
    if (isConnected_) {
        RCLCPP_WARN(logger_, "Omega 7 %s device is already connected.", side_.c_str());

        return true;
    }

    if (interface_sn_ < 0) {
        RCLCPP_ERROR(logger_, "Invalid Omega 7 %s serial number.", side_.c_str());

        return false;
    }

    int sdk_major = 0;
    int sdk_minor = 0;
    int sdk_release = 0;
    int sdk_revision = 0;

    dhdGetSDKVersion(&sdk_major, &sdk_minor, &sdk_release, &sdk_revision);

    RCLCPP_INFO(logger_, "Force Dimension SDK version: %d.%d.%d.%d", sdk_major, sdk_minor, sdk_release, sdk_revision);

    // --------------------------------------------------------------------------
    // 打开 DHD 设备
    // --------------------------------------------------------------------------

    const int dhd_open_id = dhdOpenSerial(interface_sn_);

    if (dhd_open_id < 0) {
        RCLCPP_ERROR(logger_, "Failed to open DHD device with serial number %d.", interface_sn_);

        return false;
    }

    const char dhd_id = static_cast<char>(dhd_open_id);

    // --------------------------------------------------------------------------
    // 打开 DRD 设备
    // --------------------------------------------------------------------------

    // 注意：此处沿用当前工程的返回值处理方式。
    // 必须依据所使用的 Force Dimension SDK 3.17.8 文档确认 drdOpenID()
    // 返回值究竟表示设备 ID 还是状态码；确认前不得将本驱动连接真实设备。
    const int drd_open_id = drdOpenID(dhd_id);

    if (drd_open_id < 0) {
        RCLCPP_ERROR(logger_, "Failed to open DRD device for serial number %d.", interface_sn_);

        if (dhdClose(dhd_id) < 0) {
            RCLCPP_ERROR(logger_, "Failed to close DHD device after DRD open failure.");
        }

        return false;
    }

    interface_id_ = static_cast<char>(drd_open_id);
    isConnected_ = true;
    isDrdOpen_ = true;

    // --------------------------------------------------------------------------
    // 获取设备信息
    // --------------------------------------------------------------------------

    const char *system_name = dhdGetSystemName(interface_id_);

    if (system_name == nullptr) {
        RCLCPP_ERROR(logger_, "Failed to retrieve Omega 7 system name.");

        disconnectFromDevice();
        return false;
    }

    RCLCPP_INFO(logger_, "Connected device: %s", system_name);

    ushort actual_serial = 0;

    if (dhdGetSerialNumber(&actual_serial, interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "Failed to retrieve device serial number.");

        disconnectFromDevice();
        return false;
    }

    if (static_cast<int>(actual_serial) != interface_sn_) {
        RCLCPP_ERROR(logger_, "Device serial number mismatch: expected %d, got %u.", interface_sn_,
                     static_cast<unsigned int>(actual_serial));

        disconnectFromDevice();
        return false;
    }

    // --------------------------------------------------------------------------
    // 设备功能检查
    // --------------------------------------------------------------------------

    if (!dhdHasWrist(interface_id_)) {
        RCLCPP_ERROR(logger_, "Omega 7 %s device does not report a wrist.", side_.c_str());

        disconnectFromDevice();
        return false;
    }

    if (!dhdHasGripper(interface_id_)) {
        RCLCPP_ERROR(logger_, "Omega 7 %s device does not report a gripper.", side_.c_str());

        disconnectFromDevice();
        return false;
    }

    // --------------------------------------------------------------------------
    // 设置设备参数
    // --------------------------------------------------------------------------

    if (dhdSetMaxForce(MAX_LINEAR_FORCE, interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "Failed to set maximum force.");
        disconnectFromDevice();
        return false;
    }

    if (dhdSetBrakes(DHD_OFF, interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "Failed to release device brakes.");
        disconnectFromDevice();
        return false;
    }

    if (dhdEnableForce(DHD_ON, interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "Failed to enable force output.");
        disconnectFromDevice();
        return false;
    }

    if (effector_mass_ >= 0.0) {
        if (dhdSetEffectorMass(effector_mass_, interface_id_) < 0) {
            RCLCPP_ERROR(logger_, "Failed to set effector mass.");
            disconnectFromDevice();
            return false;
        }
    }

    if (dhdSetGravityCompensation(DHD_ON, interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "Failed to enable gravity compensation.");

        disconnectFromDevice();
        return false;
    }

    // --------------------------------------------------------------------------
    // 连接成功后先发送零力
    // --------------------------------------------------------------------------

    if (dhdSetForceAndTorqueAndGripperForce(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "Failed to send initial zero force.");

        disconnectFromDevice();
        return false;
    }

    dhdSleep(0.1);

    RCLCPP_INFO(logger_, "Omega 7 %s connected successfully. Device ID: %d", side_.c_str(),
                static_cast<int>(interface_id_));

    return true;
}

// =============================================================================
// 断开设备
// =============================================================================

bool Omega7BaseHardware::disconnectFromDevice() {
    if (!isConnected_ && !isDrdOpen_) {
        return true;
    }

    bool close_success = true;

    if (isDrdOpen_) {
        if (drdClose(interface_id_) < 0) {
            RCLCPP_ERROR(logger_, "Failed to close DRD device ID %d.", static_cast<int>(interface_id_));

            close_success = false;
        } else {
            isDrdOpen_ = false;
            isConnected_ = false;
            interface_id_ = -1;
        }
    } else if (isConnected_) {
        if (dhdClose(interface_id_) < 0) {
            RCLCPP_ERROR(logger_, "Failed to close DHD device ID %d.", static_cast<int>(interface_id_));

            close_success = false;
        } else {
            isConnected_ = false;
            interface_id_ = -1;
        }
    }

    return close_success;
}

// =============================================================================
// 读取设备状态
// =============================================================================

bool Omega7BaseHardware::readDeviceState() {
    std::array<double, DOF> position{};
    std::array<double, DOF> velocity{};
    std::array<double, DOF> effort{};

    std::array<double, INERTIA_SIZE> inertia{};

    double inertia_matrix[CARTESIAN_DOF][CARTESIAN_DOF] = {};

    // --------------------------------------------------------------------------
    // 读取末端位置
    // --------------------------------------------------------------------------

    if (dhdGetPosition(&position[0], &position[1], &position[2], interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "Failed to read Omega 7 position.");

        return false;
    }

    // --------------------------------------------------------------------------
    // 读取末端姿态
    // --------------------------------------------------------------------------

    if (dhdGetOrientationRad(&position[3], &position[4], &position[5], interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "Failed to read Omega 7 orientation.");

        return false;
    }

    // --------------------------------------------------------------------------
    // 读取夹爪角度
    // --------------------------------------------------------------------------

    if (dhdGetGripperAngleRad(&position[6], interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "Failed to read Omega 7 gripper angle.");

        return false;
    }

    // --------------------------------------------------------------------------
    // 读取线速度
    // --------------------------------------------------------------------------

    if (dhdGetLinearVelocity(&velocity[0], &velocity[1], &velocity[2], interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "Failed to read Omega 7 linear velocity.");

        return false;
    }

    // --------------------------------------------------------------------------
    // 读取角速度
    // --------------------------------------------------------------------------

    if (dhdGetAngularVelocityRad(&velocity[3], &velocity[4], &velocity[5], interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "Failed to read Omega 7 angular velocity.");

        return false;
    }

    // --------------------------------------------------------------------------
    // 读取夹爪角速度
    // --------------------------------------------------------------------------

    if (dhdGetGripperAngularVelocityRad(&velocity[6], interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "Failed to read Omega 7 gripper velocity.");

        return false;
    }

    // --------------------------------------------------------------------------
    // 读取末端力、力矩和夹爪力
    // --------------------------------------------------------------------------

    if (dhdGetForceAndTorqueAndGripperForce(&effort[0], &effort[1], &effort[2], &effort[3], &effort[4], &effort[5],
                                            &effort[6], interface_id_) < 0) {
        RCLCPP_ERROR(logger_, "Failed to read Omega 7 force and torque.");

        return false;
    }

    // --------------------------------------------------------------------------
    // 读取关节角度并计算惯性矩阵
    // --------------------------------------------------------------------------

    double joint_angles[DHD_MAX_DOF] = {};

    if (dhdEnableExpertMode() < 0) {
        RCLCPP_ERROR(logger_, "Failed to enable DHD expert mode.");

        return false;
    }

    bool inertia_success = true;

    if (dhdGetJointAngles(joint_angles, interface_id_) < 0) {
        inertia_success = false;

        RCLCPP_ERROR(logger_, "Failed to read Omega 7 joint angles.");
    } else if (dhdJointAnglesToInertiaMatrix(joint_angles, inertia_matrix, interface_id_) < 0) {
        inertia_success = false;

        RCLCPP_ERROR(logger_, "Failed to calculate Omega 7 inertia matrix.");
    }

    // Expert Mode 必须在所有执行路径中关闭。
    const int expert_disable_result = dhdDisableExpertMode();

    if (expert_disable_result < 0) {
        RCLCPP_ERROR(logger_, "Failed to disable DHD expert mode.");

        inertia_success = false;
    }

    if (!inertia_success) {
        return false;
    }

    // --------------------------------------------------------------------------
    // 提取惯性矩阵上三角元素
    // --------------------------------------------------------------------------

    for (std::size_t row = 0; row < CARTESIAN_DOF; ++row) {
        for (std::size_t col = row; col < CARTESIAN_DOF; ++col) {
            const std::size_t index = inertiaMatrixUpperTriangleIndex(row, col);

            inertia[index] = inertia_matrix[row][col];
        }
    }

    // --------------------------------------------------------------------------
    // 所有读取操作成功后统一更新硬件状态缓存
    // --------------------------------------------------------------------------

    hw_states_position_ = position;
    hw_states_velocity_ = velocity;
    hw_states_effort_ = effort;
    hw_states_inertia_ = inertia;

    return true;
}

// =============================================================================
// 命令检查及限幅
// =============================================================================

bool Omega7BaseHardware::validateAndClampCommand() {
    for (const double command : hw_commands_effort_) {
        if (!std::isfinite(command)) {
            RCLCPP_ERROR(logger_, "Omega 7 %s received a non-finite effort command.", side_.c_str());

            hw_commands_effort_.fill(0.0);
            return false;
        }
    }

    const double fx = hw_commands_effort_[0];
    const double fy = hw_commands_effort_[1];
    const double fz = hw_commands_effort_[2];

    const double force_norm = std::sqrt(fx * fx + fy * fy + fz * fz);

    if (force_norm > MAX_LINEAR_FORCE) {
        const double scale = MAX_LINEAR_FORCE / force_norm;

        hw_commands_effort_[0] *= scale;
        hw_commands_effort_[1] *= scale;
        hw_commands_effort_[2] *= scale;
    }

    return true;
}

// =============================================================================
// 写入力反馈命令
// =============================================================================

bool Omega7BaseHardware::writeDeviceCommand() {
    const bool command_valid = validateAndClampCommand();

    const int result = dhdSetForceAndTorqueAndGripperForce(
        hw_commands_effort_[0], hw_commands_effort_[1], hw_commands_effort_[2], hw_commands_effort_[3],
        hw_commands_effort_[4], hw_commands_effort_[5], hw_commands_effort_[6], interface_id_);

    if (result < 0) {
        RCLCPP_ERROR(logger_, "Failed to write force command to Omega 7 %s.", side_.c_str());

        return false;
    }

    return command_valid;
}

} // namespace leonardo_hardware