#pragma once

#include <atomic>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <string>
#include <thread>

extern "C" {
#include <libevdev/libevdev.h>
}

namespace leonardo_human_interfaces {

/**
 * @brief Leonardo 脚踏板输入节点。
 *
 * 通过 Linux evdev 接口读取脚踏板按键事件，
 * 并将按键状态发布到 ROS 2 话题。
 *
 * 节点采用独立工作线程读取设备事件，
 * 通过 ROS 2 定时器监控设备运行状态。
 */
class FootPedalNode : public rclcpp::Node {
  public:
    explicit FootPedalNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    ~FootPedalNode() override;

    /**
     * @brief 查询设备是否发生运行故障。
     */
    bool hasFailed() const noexcept { return failed_.load(std::memory_order_acquire); }

  private:
    /**
     * @brief 踏板按键状态。
     */
    enum PedalState : int { NUM1 = 1, NUM2 = 2, NUM3 = 3, NUM4 = 4, NUM5 = 5, NUM6 = 6 };

    /**
     * @brief Linux evdev 按键编码。
     */
    static constexpr unsigned int KEY_CODE_1 = 2;
    static constexpr unsigned int KEY_CODE_2 = 3;
    static constexpr unsigned int KEY_CODE_3 = 4;
    static constexpr unsigned int KEY_CODE_4 = 5;
    static constexpr unsigned int KEY_CODE_5 = 6;
    static constexpr unsigned int KEY_CODE_6 = 7;

    /**
     * @brief 踏板设备事件读取线程。
     */
    void evdevLoop();

    /**
     * @brief 处理 libevdev 同步事件。
     *
     * @return true 表示同步处理完成；false 表示发生故障。
     */
    bool processSyncEvents();

    /**
     * @brief 设置设备故障状态。
     */
    void reportDeviceFailure(const std::string &reason);

    /**
     * @brief 释放设备资源。
     */
    void releaseDevice();

    // ---------------------------------------------------------------------
    // ROS 2 通信接口
    // ---------------------------------------------------------------------

    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pedal_key_event_pub_;

    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pedal_ready_pub_;

    rclcpp::TimerBase::SharedPtr health_check_timer_;

    // ---------------------------------------------------------------------
    // 设备配置
    // ---------------------------------------------------------------------

    std::string pedal_key_event_topic_;
    std::string pedal_ready_topic_;
    std::string pedal_device_path_;

    // ---------------------------------------------------------------------
    // Linux evdev 资源
    // ---------------------------------------------------------------------

    int fd_{-1};
    ::libevdev *dev_{nullptr};

    // ---------------------------------------------------------------------
    // 工作线程状态
    // ---------------------------------------------------------------------

    std::atomic<bool> running_{false};
    std::atomic<bool> failed_{false};

    std::thread evdev_thread_;
};

} // namespace leonardo_human_interfaces