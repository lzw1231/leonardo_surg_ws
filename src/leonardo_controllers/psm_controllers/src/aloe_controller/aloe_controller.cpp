#include "psm_controllers/aloe_controller/aloe_controller.hpp"

#include <algorithm>
#include <cmath>

namespace psm_controllers {

namespace {
rclcpp::Logger LOGGER = rclcpp::get_logger("aloe_controller_node");
const double qNaN = std::numeric_limits<double>::quiet_NaN();

static constexpr int NUM_ARMS = 3;
static constexpr int JOINTS_PER_ARM = 7;          ///< 单臂IK输出自由度
static constexpr int CMD_INTERFACES_PER_ARM = 17; ///< 单臂硬件电机接口数量
static constexpr int TOPIC_DATA_SIZE = 45;        ///< 遥操作数组总长度
static constexpr int DATA_PER_ARM_IN_TOPIC = 11;  ///< 单臂占用话题数据长度

/// 主手各自由度缩放系数，用于主从运动比例映射
static constexpr std::array<double, JOINTS_PER_ARM> kScale = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
} // namespace

/**
 * @brief 配置命令接口列表：s1/s2/s3 各17个位置接口
 */
controller_interface::InterfaceConfiguration AloeController::command_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    const std::vector<std::string> suffixes = {
        "_j01_base/position",       "_j03_oc/position",         "_j04_oc/position",         "_j07_oc/position",
        "_j08_oc/position",         "_j11_oc/position",         "_j12_oc/position",         "_j13_oc/position",
        "_j14_oc/position",         "_j17_18/position",         "_j20_21/position",         "_joint_motor_01/position",
        "_joint_motor_02/position", "_joint_motor_03/position", "_joint_motor_04/position", "_joint_motor_05/position",
        "_joint_motor_06/position"};
    for (const auto &prefix : arm_prefixes_) {
        for (const auto &suffix : suffixes) {
            config.names.push_back(prefix + suffix);
        }
    }
    return config;
}

/**
 * @brief 状态接口与命令接口一一对应，读取电机反馈位置
 */
controller_interface::InterfaceConfiguration AloeController::state_interface_configuration() const {
    return command_interface_configuration();
}

/**
 * @brief 初始化：声明遥操作话题参数
 */
controller_interface::CallbackReturn AloeController::on_init() {
    try {
        auto node = get_node();
        if (!node->has_parameter("arm_mapping_cmd_topic")) {
            node->declare_parameter<std::string>("arm_mapping_cmd_topic", "/leonardo/arm_mapping/arm_mapping_cmd");
        }
    } catch (const std::exception &e) {
        RCLCPP_ERROR(LOGGER, "Init error: %s", e.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

/**
 * @brief 配置阶段：读取话题名、初始化臂上下文、订阅遥操作指令
 */
controller_interface::CallbackReturn AloeController::on_configure(const rclcpp_lifecycle::State &) {
    auto node = get_node();
    arm_mapping_cmd_topic_name_ = node->get_parameter("arm_mapping_cmd_topic").as_string();

    // 初始化三条臂默认状态
    for (int i = 0; i < NUM_ARMS; ++i) {
        arms_[i].name = arm_prefixes_[i];
        arms_[i].is_base_locked = false;
        arms_[i].base_master_joints.fill(0.0);
        arms_[i].base_slave_pos.fill(0.0);
        arms_[i].current_master_joints.fill(0.0);
    }

    // 订阅遥操作数据，仅接收长度合法的消息
    topic_sub_ = node->create_subscription<std_msgs::msg::Float64MultiArray>(
        arm_mapping_cmd_topic_name_, rclcpp::QoS(1).reliable(),
        [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(data_mutex_);
            if (msg->data.size() == TOPIC_DATA_SIZE) {
                latest_topic_data_ = msg->data;
            }
        });

    RCLCPP_INFO(LOGGER, "Configured with Base-Frame Mapping Logic.");
    return CallbackReturn::SUCCESS;
}

/**
 * @brief 激活：重置epoch，指令输出置NaN（安全无指令）
 */
controller_interface::CallbackReturn AloeController::on_activate(const rclcpp_lifecycle::State &) {
    RCLCPP_INFO(LOGGER, "Activating...");
    last_epoch_ = -1.0;
    latest_topic_data_.clear();
    for (auto &ci : command_interfaces_) {
        (void)ci.set_value(qNaN);
    }
    return CallbackReturn::SUCCESS;
}

/**
 * @brief 停用：全部指令置NaN，停止驱动跟随
 */
controller_interface::CallbackReturn AloeController::on_deactivate(const rclcpp_lifecycle::State &) {
    for (auto &ci : command_interfaces_) {
        (void)ci.set_value(qNaN);
    }
    return CallbackReturn::SUCCESS;
}

/**
 * @brief 清理：释放订阅、清空缓存
 */
controller_interface::CallbackReturn AloeController::on_cleanup(const rclcpp_lifecycle::State &) {
    topic_sub_.reset();
    latest_topic_data_.clear();
    return CallbackReturn::SUCCESS;
}

/**
 * @brief 从话题位姿信息求解PSM逆运动学，输出7个主手关节
 * 话题单臂数据：x,y,z,qw,qx,qy,qz,DofFive,*,*,iEndAngle
 */
bool AloeController::compute_arm_joints(int arm_index, const std::vector<double> &topic_data,
                                        std::array<double, JOINTS_PER_ARM> &out_joints) {
    int offset = arm_index * DATA_PER_ARM_IN_TOPIC;
    Post post;
    post.iPosX = topic_data[offset + 0];
    post.iPosY = topic_data[offset + 1];
    post.iPosZ = topic_data[offset + 2];

    // 四元数转换获取器械方向向量
    double qw = topic_data[offset + 3];
    double qx = topic_data[offset + 4];
    double qy = topic_data[offset + 5];
    double qz = topic_data[offset + 6];
    post.nx = 2.0 * (qx * qz + qw * qy);
    post.ny = 2.0 * (qy * qz - qw * qx);
    post.nz = 1.0 - 2.0 * (qx * qx + qy * qy);

    post.DofFive = topic_data[offset + 7];
    post.iEndAngle = topic_data[offset + 10];

    Dof dof_result;
    // 调用PSM专用运动学求解器
    if (!SurgicalKinematics::solvePsm(post, dof_result)) {
        return false;
    }
    for (int k = 0; k < JOINTS_PER_ARM; ++k) {
        out_joints[k] = dof_result.q[k];
    }
    return true;
}

/**
 * @brief 锁定基准帧：记录当前主手+从手位置，作为相对运动零点
 * 规则：硬件反馈无效时，已锁定则保持旧基准；首次锁定则归零
 */
void AloeController::resetBaseFrame(ArmContext &arm, const std::array<double, JOINTS_PER_ARM> &current_master,
                                    size_t state_offset) {
    arm.base_master_joints = current_master;

    bool hw_state_valid = true;
    for (size_t k = 0; k < CMD_INTERFACES_PER_ARM; ++k) {
        if (state_offset + k < state_interfaces_.size()) {
            auto val_opt = state_interfaces_[state_offset + k].get_optional();
            if (val_opt.has_value() && std::isfinite(val_opt.value())) {
                arm.base_slave_pos[k] = val_opt.value();
            } else {
                hw_state_valid = false;
                break;
            }
        } else {
            hw_state_valid = false;
            break;
        }
    }

    if (!hw_state_valid) {
        if (!arm.is_base_locked) {
            arm.base_slave_pos.fill(0.0);
        }
    }

    arm.is_base_locked = true;
    RCLCPP_INFO(get_node()->get_logger(), "Arm [%s] Base Locked. HW Valid: %s", arm.name.c_str(),
                hw_state_valid ? "true" : "false");
}

/**
 * @brief 主从相对映射：Target = base_slave + scale * (current_master - base_master)
 * 将7个IK自由度映射为17路电机，包含对称、联动机械关系
 */
std::array<double, CMD_INTERFACES_PER_ARM> AloeController::computeTargetCommands(const ArmContext &arm) const {
    std::array<double, CMD_INTERFACES_PER_ARM> target_cmd;

    double target_joints[JOINTS_PER_ARM];
    for (int j = 0; j < JOINTS_PER_ARM; ++j) {
        double delta = arm.current_master_joints[j] - arm.base_master_joints[j];

        // 7自由度到硬件索引映射表
        int hw_idx = 0;
        switch (j) {
        case 0:
            hw_idx = 0;
            break;
        case 1:
            hw_idx = 1;
            break;
        case 2:
            hw_idx = 2;
            break;
        case 3:
            hw_idx = 5;
            break;
        case 4:
            hw_idx = 6;
            break;
        case 5:
            hw_idx = 9;
            break;
        case 6:
            hw_idx = 10;
            break;
        default:
            hw_idx = 0;
            break;
        }

        double base_val = arm.base_slave_pos[hw_idx];
        target_joints[j] = base_val + delta * kScale[j];
    }

    // 默认全部保持基准位置
    target_cmd = arm.base_slave_pos;

    // 按机械联动关系填充目标
    target_cmd[0] = target_joints[0];
    target_cmd[1] = target_joints[1];
    target_cmd[2] = target_joints[2];

    // 对称反向轴
    target_cmd[3] = -target_joints[2];
    target_cmd[4] = -target_joints[1];

    target_cmd[5] = target_joints[3];
    target_cmd[6] = target_joints[4];

    // 重复联动轴
    target_cmd[7] = target_joints[3];
    target_cmd[8] = target_joints[4];

    target_cmd[9] = target_joints[5];
    target_cmd[10] = target_joints[6];

    // idx11~16 维持基准，不运动

    return target_cmd;
}

/**
 * @brief 控制周期回调
 * 流程：读取遥操作数据 → 检测epoch跳变 → IK求解 → 按需重置基准 → 生成并下发电机指令
 */
controller_interface::return_type AloeController::update(const rclcpp::Time &, const rclcpp::Duration &) {
    std::vector<double> topic_data;
    double current_epoch = qNaN;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (latest_topic_data_.empty()) {
            return controller_interface::return_type::OK;
        }
        topic_data = latest_topic_data_;
        current_epoch = topic_data[44];
    }

    // epoch变化代表主从切换/复位请求，触发基准重锁
    bool need_reset = false;
    if (std::isfinite(current_epoch)) {
        if (last_epoch_ < 0 || std::abs(current_epoch - last_epoch_) > 0.5) {
            need_reset = true;
        }
        last_epoch_ = current_epoch;
    } else {
        return controller_interface::return_type::OK;
    }

    // 依次处理三条臂
    for (int i = 0; i < NUM_ARMS; ++i) {
        ArmContext &arm = arms_[i];
        size_t interface_offset = static_cast<size_t>(i) * CMD_INTERFACES_PER_ARM;

        // IK失败则跳过该臂本轮控制
        if (!compute_arm_joints(i, topic_data, arm.current_master_joints)) {
            continue;
        }

        // 需要复位或尚未锁定基准时，锁定新基准
        if (need_reset || !arm.is_base_locked) {
            resetBaseFrame(arm, arm.current_master_joints, interface_offset);
        }

        auto target_cmd = computeTargetCommands(arm);
        for (size_t k = 0; k < CMD_INTERFACES_PER_ARM; ++k) {
            size_t cmd_idx = interface_offset + k;
            if (cmd_idx < command_interfaces_.size()) {
                command_interfaces_[cmd_idx].set_value(target_cmd[k]);
            }
        }
    }

    return controller_interface::return_type::OK;
}

} // namespace psm_controllers

// 注册为ros2_control控制器插件
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(psm_controllers::AloeController, controller_interface::ControllerInterface)
