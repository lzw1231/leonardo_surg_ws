
#include "leonardo_input_devices/foot_pedal/foot_pedal_node.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <unistd.h>

namespace leonardo_input_devices {
namespace {

// ------------------------------------------------------------
// 固定配置
// ------------------------------------------------------------

// 脚踏板按键事件话题。
constexpr char PEDAL_KEY_EVENT_TOPIC[] = "/leonardo/foot_pedal/pedal_key_event";

// 脚踏板就绪状态话题。
constexpr char PEDAL_READY_TOPIC[] = "/leonardo/foot_pedal/ready";

// PCsensor FS20Pro USB 设备路径。
constexpr char PEDAL_DEVICE_PATH[] = "/dev/input/by-id/usb-PCsensor_FS20Pro-event-kbd";

// poll 等待超时时间，单位 ms。
constexpr int POLL_TIMEOUT_MS = 100;

} // namespace

FootPedalNode::FootPedalNode(const rclcpp::NodeOptions &options) : Node("foot_pedal_node", options) {

    // ========================================================
    // 1. 创建 ROS 2 Publisher
    // ========================================================

    pedal_key_event_pub_ = create_publisher<std_msgs::msg::Int32>(PEDAL_KEY_EVENT_TOPIC, 10);

    // Ready 使用 Reliable + Transient Local QoS。
    // 后加入的订阅者仍然可以收到此前发布的就绪状态。
    const auto ready_qos = rclcpp::QoS(1).reliable().transient_local();

    pedal_ready_pub_ = create_publisher<std_msgs::msg::Bool>(PEDAL_READY_TOPIC, ready_qos);

    // ========================================================
    // 2. 打开 USB 脚踏板设备
    // ========================================================

    fd_ = ::open(PEDAL_DEVICE_PATH, O_RDONLY | O_NONBLOCK);

    if (fd_ < 0) {
        throw std::runtime_error("无法打开脚踏板设备: " + std::string(PEDAL_DEVICE_PATH) +
                                 ", 原因: " + std::strerror(errno));
    }

    RCLCPP_INFO(get_logger(), "已打开脚踏板设备: %s", PEDAL_DEVICE_PATH);

    // ========================================================
    // 3. 初始化 libevdev
    // ========================================================

    const int init_result = ::libevdev_new_from_fd(fd_, &dev_);

    if (init_result < 0) {
        const std::string reason = "libevdev 初始化失败: " + std::string(std::strerror(-init_result));

        releaseDevice();
        throw std::runtime_error(reason);
    }

    // ========================================================
    // 4. 检查设备按键能力
    // ========================================================

    if (!checkDeviceCapabilities()) {
        releaseDevice();

        throw std::runtime_error("脚踏板设备不支持所需的按键编码");
    }

    // ========================================================
    // 5. 启动设备事件读取线程
    // ========================================================

    running_.store(true, std::memory_order_release);

    try {
        evdev_thread_ = std::thread(&FootPedalNode::evdevLoop, this);
    } catch (const std::exception &e) {
        running_.store(false, std::memory_order_release);
        releaseDevice();

        throw std::runtime_error("创建脚踏板事件读取线程失败: " + std::string(e.what()));
    }

    // ========================================================
    // 6. 发布设备就绪状态
    // ========================================================

    std_msgs::msg::Bool ready_msg;
    ready_msg.data = true;

    pedal_ready_pub_->publish(ready_msg);

    RCLCPP_INFO(get_logger(), "脚踏板设备初始化完成。");

    RCLCPP_INFO(get_logger(), "Ready 状态已发布: %s", PEDAL_READY_TOPIC);
}

FootPedalNode::~FootPedalNode() {

    // 通知设备读取线程退出。
    running_.store(false, std::memory_order_release);

    // 等待读取线程结束。
    if (evdev_thread_.joinable()) {
        evdev_thread_.join();
    }

    // 释放设备资源。
    releaseDevice();

    RCLCPP_INFO(get_logger(), "脚踏板设备资源已释放。");
}

bool FootPedalNode::checkDeviceCapabilities() {

    if (dev_ == nullptr) {
        RCLCPP_ERROR(get_logger(), "libevdev 设备对象为空。");

        return false;
    }

    // 检查设备是否支持 EV_KEY 事件。
    if (!::libevdev_has_event_type(dev_, EV_KEY)) {
        RCLCPP_ERROR(get_logger(), "脚踏板设备不支持 EV_KEY 事件。");

        return false;
    }

    // 检查 NUM1 至 NUM6 对应的按键编码。
    constexpr unsigned int key_codes[] = {KEY_CODE_1, KEY_CODE_2, KEY_CODE_3, KEY_CODE_4, KEY_CODE_5, KEY_CODE_6};

    for (const auto key_code : key_codes) {

        if (!::libevdev_has_event_code(dev_, EV_KEY, key_code)) {

            RCLCPP_ERROR(get_logger(), "脚踏板设备缺少按键编码: %u", key_code);

            return false;
        }
    }

    return true;
}

void FootPedalNode::reportDeviceFailure(const std::string &reason) {

    bool expected = false;

    // 保证故障处理只执行一次。
    if (!failed_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        return;
    }

    RCLCPP_FATAL(get_logger(), "脚踏板设备发生故障: %s", reason.c_str());

    running_.store(false, std::memory_order_release);

    // 直接关闭当前 ROS 2 Context。
    // main() 中的 spin() 将返回，随后执行节点析构。
    rclcpp::shutdown();
}

void FootPedalNode::releaseDevice() {

    if (dev_ != nullptr) {
        ::libevdev_free(dev_);
        dev_ = nullptr;
    }

    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool FootPedalNode::processSyncEvents() {

    if (dev_ == nullptr) {
        reportDeviceFailure("同步事件处理失败：libevdev 设备对象为空");

        return false;
    }

    input_event event{};

    while (running_.load(std::memory_order_acquire)) {

        const int rc = ::libevdev_next_event(dev_, LIBEVDEV_READ_FLAG_SYNC, &event);

        if (rc == LIBEVDEV_READ_STATUS_SYNC) {
            // 仍然存在待处理的同步事件。
            continue;
        }

        if (rc == LIBEVDEV_READ_STATUS_SUCCESS) {
            // 同步事件读取完成，恢复正常读取模式。
            return true;
        }

        if (rc == -EAGAIN) {
            // 当前没有更多同步事件。
            return true;
        }

        if (rc < 0) {
            reportDeviceFailure("读取脚踏板同步事件失败: " + std::string(std::strerror(-rc)));

            return false;
        }

        reportDeviceFailure("同步事件读取返回未知状态: " + std::to_string(rc));

        return false;
    }

    return false;
}

void FootPedalNode::evdevLoop() {

    struct pollfd poll_fd{};

    poll_fd.fd = fd_;
    poll_fd.events = POLLIN;

    while (running_.load(std::memory_order_acquire)) {

        // ====================================================
        // 1. 等待设备事件
        // ====================================================

        const int poll_result = ::poll(&poll_fd, 1, POLL_TIMEOUT_MS);

        if (!running_.load(std::memory_order_acquire)) {
            break;
        }

        if (poll_result < 0) {

            if (errno == EINTR) {
                continue;
            }

            reportDeviceFailure("poll 调用失败: " + std::string(std::strerror(errno)));

            break;
        }

        if (poll_result == 0) {
            continue;
        }

        // ====================================================
        // 2. 检查设备连接状态
        // ====================================================

        if (poll_fd.revents & (POLLERR | POLLHUP | POLLNVAL)) {

            reportDeviceFailure("脚踏板设备连接异常，poll revents: " + std::to_string(poll_fd.revents));

            break;
        }

        if (!(poll_fd.revents & POLLIN)) {
            continue;
        }

        // ====================================================
        // 3. 读取设备事件
        // ====================================================

        input_event event{};

        const int rc = ::libevdev_next_event(dev_, LIBEVDEV_READ_FLAG_NORMAL, &event);

        if (rc == -EAGAIN) {
            continue;
        }

        if (rc == LIBEVDEV_READ_STATUS_SYNC) {

            // 设备发生 SYN_DROPPED，需要先恢复同步状态。
            if (!processSyncEvents()) {
                break;
            }

            continue;
        }

        if (rc < 0) {

            reportDeviceFailure("读取脚踏板事件失败: " + std::string(std::strerror(-rc)));

            break;
        }

        if (rc != LIBEVDEV_READ_STATUS_SUCCESS) {

            reportDeviceFailure("脚踏板事件读取返回未知状态: " + std::to_string(rc));

            break;
        }

        // ====================================================
        // 4. 只处理按键按下事件
        // ====================================================

        if (event.type != EV_KEY || event.value != 1) {
            continue;
        }

        int pedal_state = 0;

        switch (event.code) {

        case KEY_CODE_1:
            pedal_state = NUM1;
            break;

        case KEY_CODE_2:
            pedal_state = NUM2;
            break;

        case KEY_CODE_3:
            pedal_state = NUM3;
            break;

        case KEY_CODE_4:
            pedal_state = NUM4;
            break;

        case KEY_CODE_5:
            pedal_state = NUM5;
            break;

        case KEY_CODE_6:
            pedal_state = NUM6;
            break;

        default:
            continue;
        }

        // ====================================================
        // 5. 发布脚踏板按键事件
        // ====================================================

        std_msgs::msg::Int32 msg;
        msg.data = pedal_state;

        pedal_key_event_pub_->publish(msg);

        RCLCPP_DEBUG(get_logger(), "脚踏板按键事件: NUM%d", pedal_state);
    }
}

} // namespace leonardo_input_devices
