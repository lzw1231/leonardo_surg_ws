#pragma once

#include "controller_interface/controller_interface.hpp"
#include "psm_controllers/common/surgical_kinematics.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include <array>
#include <cmath>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

namespace psm_controllers {

/**
 * @brief PSM手术器械主从遥操作控制器
 * 接收主手位姿指令，逆运动学解算，相对基准映射输出从手电机位置
 */
class AloeController : public controller_interface::ControllerInterface {
  public:
    AloeController() = default;

    // 声明需要下发的命令接口
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    // 声明需要读取的状态反馈接口
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;
    // 控制器初始化回调
    controller_interface::CallbackReturn on_init() override;
    // 配置阶段回调，加载参数、订阅遥操作话题
    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;
    // 激活阶段回调，准备开始控制
    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;
    // 控制周期主回调，每周期执行一次
    controller_interface::return_type update(const rclcpp::Time &time, const rclcpp::Duration &period) override;
    // 停用阶段回调，停止输出指令
    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;
    // 清理资源回调
    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &previous_state) override;

  private:
    /**
     * @brief 单臂上下文，保存基准、当前运动状态
     */
    struct ArmContext {
        std::string name;
        bool is_base_locked = false; ///< 基准帧是否已锁定

        // 基准快照（epoch切换时锁定）
        std::array<double, 7> base_master_joints; ///< 锁定时刻主手IK结果，7自由度
        std::array<double, 17> base_slave_pos;    ///< 锁定时刻从手硬件反馈位置，17路电机

        std::array<double, 7> current_master_joints; ///< 当前解算出的主手关节
    };

    ArmContext arms_[3];
    const std::vector<std::string> arm_prefixes_ = {"s1", "s2", "s3"};

    std::string arm_mapping_cmd_topic_name_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr topic_sub_;
    std::mutex data_mutex_;
    std::vector<double> latest_topic_data_; ///< 缓存最新遥操作数组
    double last_epoch_ = -1.0;              ///< 上一次epoch标记，用于触发基准重置

    /**
     * @brief 从话题数据解算单臂7自由度主手关节
     * @param arm_index 手臂索引
     * @param topic_data 原始遥操作数组
     * @param out_joints 输出IK结果
     * @return IK求解成功返回true
     */
    bool compute_arm_joints(int arm_index, const std::vector<double> &topic_data, std::array<double, 7> &out_joints);

    /**
     * @brief 锁定基准帧：保存当前主手+从手位置作为相对运动零点
     * @param arm 目标臂上下文
     * @param current_master 当前主手关节
     * @param state_offset 该臂在state_interface中的起始偏移
     */
    void resetBaseFrame(ArmContext &arm, const std::array<double, 7> &current_master, size_t state_offset);

    /**
     * @brief 根据相对偏移计算17路从手电机目标位置
     * @param arm 臂上下文（含基准+当前主手）
     * @return 17维电机位置指令
     */
    std::array<double, 17> computeTargetCommands(const ArmContext &arm) const;
};

} // namespace psm_controllers
