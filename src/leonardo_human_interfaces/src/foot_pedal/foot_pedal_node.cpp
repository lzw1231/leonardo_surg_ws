#include "leonardo_human_interfaces/foot_pedal/foot_pedal_node.hpp"

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <unistd.h>

namespace leonardo_human_interfaces {

namespace {

constexpr int POLL_TIMEOUT_MS = 100;

constexpr auto HEALTH_CHECK_PERIOD = std::chrono::milliseconds(500);

} // namespace

// =========================================================================
// 1. 构造函数
// =========================================================================

FootPedalNode::FootPedalNode(const rclcpp::NodeOptions &options) : rclcpp::Node("foot_pedal_node", options) {

    RCLCPP_INFO(get_logger(), "正在初始化 Leonardo 脚踏板节点。");

    // ---------------------------------------------------------------------
    // 1.1 声明并读取参数
    // ---------------------------------------------------------------------

    declare_parameter<std::string>("pedal_key_event_topic", "/leonardo/foot_pedal/pedal_key_event");

    declare_parameter<std::string>("pedal_ready_topic", "/leonardo/foot_pedal/ready");

    declare_parameter<std::string>("pedal_device_path", "/dev/input/by-id/usb-PCsensor_FS20Pro-event-kbd");

    pedal_key_event_topic_ = get_parameter("pedal_key_event_topic").as_string();
    pedal_ready_topic_ = get_parameter("pedal_ready_topic").as_string();
    pedal_device_path_ = get_parameter("pedal_device_path").as_string();

    // ---------------------------------------------------------------------
    // 1.2 创建 ROS 2 Publisher
    // ---------------------------------------------------------------------

    pedal_key_event_pub_ = create_publisher<std_msgs::msg::Int32>(pedal_key_event_topic_, rclcpp::SystemDefaultsQoS());

    // 使用 Transient Local，确保稍晚启动的订阅者仍能收到就绪信号。
    const auto ready_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();

    pedal_ready_pub_ = create_publisher<std_msgs::msg::Bool>(pedal_ready_topic_, ready_qos);

    // ---------------------------------------------------------------------
    // 1.3 打开并初始化脚踏板设备
    // ---------------------------------------------------------------------

    fd_ = ::open(pedal_device_path_.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);

    if (fd_ < 0) {
        const int error_code = errno;

        RCLCPP_ERROR(get_logger(), "踏板设备打开失败 [%s]: %s", pedal_device_path_.c_str(), std::strerror(error_code));

        throw std::runtime_error("Failed to open foot pedal device: " + std::string(std::strerror(error_code)));
    }

    try {
        const int rc = ::libevdev_new_from_fd(fd_, &dev_);

        if (rc < 0) {
            RCLCPP_ERROR(get_logger(), "libevdev 初始化失败: %s", std::strerror(-rc));

            throw std::runtime_error("Failed to initialize libevdev: " + std::string(std::strerror(-rc)));
        }

        RCLCPP_INFO(get_logger(), "踏板设备连接成功。");
        RCLCPP_INFO(get_logger(), "设备名称: %s", ::libevdev_get_name(dev_));

        RCLCPP_INFO(get_logger(), "设备路径: %s", pedal_device_path_.c_str());

        // -----------------------------------------------------------------
        // 1.4 创建设备健康状态监控定时器
        // -----------------------------------------------------------------

        health_check_timer_ = create_wall_timer(HEALTH_CHECK_PERIOD, [this]() {
            if (failed_.load(std::memory_order_acquire)) {
                RCLCPP_FATAL(get_logger(), "检测到脚踏板设备故障，正在关闭节点。");

                rclcpp::shutdown();
            }
        });

        // -----------------------------------------------------------------
        // 1.5 启动 evdev 工作线程
        // -----------------------------------------------------------------

        running_.store(true, std::memory_order_release);

        evdev_thread_ = std::thread(&FootPedalNode::evdevLoop, this);

        // -----------------------------------------------------------------
        // 1.6 发布设备就绪信号
        // -----------------------------------------------------------------

        std_msgs::msg::Bool ready_msg;
        ready_msg.data = true;

        pedal_ready_pub_->publish(ready_msg);

        RCLCPP_INFO(get_logger(), "已发布脚踏板就绪信号: %s", pedal_ready_topic_.c_str());

        RCLCPP_INFO(get_logger(), "脚踏板节点初始化完成，设备已就绪。");

    } catch (...) {
        // 构造函数执行失败时，确保工作线程和设备资源得到清理。
        running_.store(false, std::memory_order_release);

        if (evdev_thread_.joinable()) {
            evdev_thread_.join();
        }

        releaseDevice();

        throw;
    }
}

// =========================================================================
// 2. 析构函数
// =========================================================================

FootPedalNode::~FootPedalNode() {

    RCLCPP_INFO(get_logger(), "正在关闭脚踏板节点。");

    // 通知工作线程停止。
    running_.store(false, std::memory_order_release);

    // 等待工作线程退出，确保设备资源释放前不再访问设备。
    if (evdev_thread_.joinable()) {
        evdev_thread_.join();
    }

    // 释放 libevdev 和文件描述符。
    releaseDevice();

    RCLCPP_INFO(get_logger(), "脚踏板节点资源释放完成。");
}

// =========================================================================
// 3. 设备资源释放
// =========================================================================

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

// =========================================================================
// 4. 设备故障处理
// =========================================================================

void FootPedalNode::reportDeviceFailure(const std::string &reason) {

    bool expected = false;

    // 确保设备故障只被记录一次。
    if (!failed_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        return;
    }

    RCLCPP_ERROR(get_logger(), "脚踏板设备发生故障: %s", reason.c_str());

    // 通知工作线程停止。
    running_.store(false, std::memory_order_release);
}

// =========================================================================
// 5. libevdev 同步事件处理
// =========================================================================

bool FootPedalNode::processSyncEvents() {

    input_event event{};

    while (running_.load(std::memory_order_acquire)) {

        const int rc = ::libevdev_next_event(dev_, LIBEVDEV_READ_FLAG_SYNC, &event);

        if (rc == LIBEVDEV_READ_STATUS_SYNC) {
            // 同步期间不发布控制按键，继续读取同步事件。
            continue;
        }

        if (rc == LIBEVDEV_READ_STATUS_SUCCESS || rc == -EAGAIN) {
            // 同步队列已经处理完成。
            return true;
        }

        if (rc < 0) {
            reportDeviceFailure("libevdev synchronization failed: " + std::string(std::strerror(-rc)));
        } else {
            reportDeviceFailure("Unexpected libevdev synchronization status: " + std::to_string(rc));
        }

        return false;
    }

    return false;
}

// =========================================================================
// 6. evdev 设备事件读取线程
// =========================================================================

void FootPedalNode::evdevLoop() {

    RCLCPP_INFO(get_logger(), "踏板事件读取线程已启动。");

    while (running_.load(std::memory_order_acquire)) {

        // -----------------------------------------------------------------
        // 6.1 等待设备事件
        // -----------------------------------------------------------------

        pollfd pfd{};

        pfd.fd = fd_;
        pfd.events = POLLIN;

        const int poll_rc = ::poll(&pfd, 1, POLL_TIMEOUT_MS);

        if (poll_rc < 0) {

            if (errno == EINTR) {
                continue;
            }

            const int error_code = errno;

            reportDeviceFailure("poll failed: " + std::string(std::strerror(error_code)));

            break;
        }

        if (poll_rc == 0) {
            continue;
        }

        // -----------------------------------------------------------------
        // 6.2 检查设备异常状态
        // -----------------------------------------------------------------

        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {

            reportDeviceFailure("Foot pedal device disconnected or unavailable.");

            break;
        }

        if (!(pfd.revents & POLLIN)) {
            continue;
        }

        // -----------------------------------------------------------------
        // 6.3 读取设备事件
        // -----------------------------------------------------------------

        input_event event{};

        const int rc = ::libevdev_next_event(dev_, LIBEVDEV_READ_FLAG_NORMAL, &event);

        if (rc == LIBEVDEV_READ_STATUS_SUCCESS) {

            // 仅处理按键按下事件。
            if (event.type != EV_KEY || event.value != 1) {
                continue;
            }

            int new_key = -1;

            // 将 Linux evdev 按键编码映射为脚踏板状态。
            switch (event.code) {

            case KEY_CODE_1:
                new_key = NUM1;
                break;

            case KEY_CODE_2:
                new_key = NUM2;
                break;

            case KEY_CODE_3:
                new_key = NUM3;
                break;

            case KEY_CODE_4:
                new_key = NUM4;
                break;

            case KEY_CODE_5:
                new_key = NUM5;
                break;

            case KEY_CODE_6:
                new_key = NUM6;
                break;

            default:
                continue;
            }

            // 发布脚踏板按键状态。
            std_msgs::msg::Int32 msg;
            msg.data = new_key;

            pedal_key_event_pub_->publish(msg);

            RCLCPP_INFO(get_logger(), "发布踏板按键状态: %d", new_key);

        } else if (rc == -EAGAIN) {

            continue;

        } else if (rc == LIBEVDEV_READ_STATUS_SYNC) {

            // 设备发生状态同步，读取同步队列。
            if (!processSyncEvents()) {
                break;
            }

        } else {

            const std::string error = rc < 0 ? std::strerror(-rc) : "Unexpected libevdev status: " + std::to_string(rc);

            reportDeviceFailure("libevdev_next_event failed: " + error);

            break;
        }
    }

    RCLCPP_INFO(get_logger(), "踏板事件读取线程已退出。");
}

} // namespace leonardo_human_interfaces

// =========================================================================
// 7. ROS 2 节点入口
// =========================================================================

int main(int argc, char **argv) {

    rclcpp::init(argc, argv);

    try {

        auto node = std::make_shared<leonardo_human_interfaces::FootPedalNode>();

        RCLCPP_INFO(node->get_logger(), "Foot pedal node is running.");

        rclcpp::spin(node);

        // 在释放节点之前保存设备故障状态。
        const bool failed = node->hasFailed();

        node.reset();

        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }

        return failed ? EXIT_FAILURE : EXIT_SUCCESS;

    } catch (const std::exception &e) {

        RCLCPP_FATAL(rclcpp::get_logger("foot_pedal_node"), "脚踏板节点启动失败: %s", e.what());

        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }

        return EXIT_FAILURE;
    }
}