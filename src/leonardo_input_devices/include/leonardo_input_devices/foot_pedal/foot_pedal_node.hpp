
#pragma once

#include <atomic>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <string>
#include <thread>

extern "C" {
#include <libevdev/libevdev.h>
}

namespace leonardo_input_devices {

/**
 * @brief PCsensor FS20Pro USB 脚踏板节点。
 *
 * 通过 Linux evdev 接口读取脚踏板按键事件，
 * 并将按键状态转换为 ROS 2 Int32 消息发布。
 */
class FootPedalNode : public rclcpp::Node {
  public:
    explicit FootPedalNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    ~FootPedalNode() override;

    FootPedalNode(const FootPedalNode &) = delete;
    FootPedalNode &operator=(const FootPedalNode &) = delete;

    /**
     * @brief 获取设备运行故障状态。
     */
    bool hasFailed() const noexcept { return failed_.load(std::memory_order_acquire); }

  private:
    /**
     * @brief 脚踏板按键状态。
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
     * @brief 脚踏板设备事件读取线程。
     */
    void evdevLoop();

    /**
     * @brief 处理 libevdev 同步事件。
     *
     * 当发生 SYN_DROPPED 时，libevdev 会进入同步模式，
     * 此函数负责读取同步事件，直到恢复正常读取状态。
     */
    bool processSyncEvents();

    /**
     * @brief 检查设备是否支持所需按键。
     */
    bool checkDeviceCapabilities();

    /**
     * @brief 报告设备故障并关闭 ROS 2 Context。
     */
    void reportDeviceFailure(const std::string &reason);

    /**
     * @brief 释放 libevdev 和文件描述符资源。
     */
    void releaseDevice();

    // 脚踏板按键事件发布器。
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pedal_key_event_pub_;

    // 脚踏板设备就绪状态发布器。
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pedal_ready_pub_;

    // Linux evdev 设备文件描述符。
    int fd_{-1};

    // libevdev 设备对象。
    ::libevdev *dev_{nullptr};

    // 工作线程运行标志。
    std::atomic<bool> running_{false};

    // 设备故障标志。
    std::atomic<bool> failed_{false};

    // evdev 事件读取线程。
    std::thread evdev_thread_;
};

} // namespace leonardo_input_devices
