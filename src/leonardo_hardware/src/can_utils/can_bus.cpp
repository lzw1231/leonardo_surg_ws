
#include "leonardo_hardware/can_utils/can_bus.hpp"

#include <cerrno>
#include <cstring>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <system_error>
#include <unistd.h>

namespace leonardo_hardware::can {

CanBus::CanBus(const CanBusConfig &config) : config_(config) {
    if (config_.interface_name.empty()) {
        throw std::invalid_argument("CAN interface name cannot be empty.");
    }

    if (config_.interface_name.size() >= IFNAMSIZ) {
        throw std::invalid_argument("CAN interface name exceeds IFNAMSIZ.");
    }
}

CanBus::~CanBus() { close(); }

void CanBus::open() {
    std::lock_guard<std::mutex> lock(mutex_);

    // 已经打开时直接返回，避免重复创建 Socket。
    if (socket_fd_ >= 0) {
        return;
    }

    try {
        // 创建原始 CAN Socket。
        const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);

        if (fd < 0) {
            throw std::system_error(errno, std::generic_category(),
                                    "Failed to create SocketCAN socket for " + config_.interface_name);
        }

        socket_fd_ = fd;

        // 查询指定 CAN 网络接口的索引。
        struct ifreq ifr{};

        std::memcpy(ifr.ifr_name, config_.interface_name.c_str(), config_.interface_name.size() + 1);

        if (::ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0) {
            throw std::system_error(errno, std::generic_category(),
                                    "Failed to get CAN interface index for " + config_.interface_name);
        }

        // 将 Socket 绑定到指定 CAN 网络接口。
        struct sockaddr_can address{};

        address.can_family = AF_CAN;
        address.can_ifindex = ifr.ifr_ifindex;

        if (::bind(socket_fd_, reinterpret_cast<struct sockaddr *>(&address), sizeof(address)) < 0) {
            throw std::system_error(errno, std::generic_category(),
                                    "Failed to bind SocketCAN socket to " + config_.interface_name);
        }

    } catch (...) {
        // 初始化失败时只释放本实例创建的 Socket。
        close_socket_locked();
        throw;
    }
}

void CanBus::close() noexcept {
    std::lock_guard<std::mutex> lock(mutex_);

    // 只关闭当前 Socket，不操作 Linux CAN 网络接口。
    close_socket_locked();
}

void CanBus::close_socket_locked() noexcept {
    if (socket_fd_ >= 0) {
        ::close(socket_fd_);
        socket_fd_ = -1;
    }
}

void CanBus::send(const CanFrame &frame) { send_frames({frame}); }

void CanBus::send_frames(const std::vector<CanFrame> &frames) {
    if (frames.empty()) {
        return;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    if (socket_fd_ < 0) {
        throw std::runtime_error("Cannot send CAN frame: SocketCAN socket is not open on " + config_.interface_name);
    }

    // 发送前统一验证全部帧，避免参数错误导致部分帧发送。
    for (const auto &frame : frames) {
        if (frame.dlc > CAN_MAX_DLEN) {
            throw std::invalid_argument("CAN frame DLC cannot exceed 8.");
        }

        if (frame.is_extended) {
            if (frame.id > CAN_EFF_MASK) {
                throw std::invalid_argument("Extended CAN ID exceeds 29-bit range.");
            }
        } else {
            if (frame.id > CAN_SFF_MASK) {
                throw std::invalid_argument("Standard CAN ID exceeds 11-bit range.");
            }
        }
    }

    // 在同一互斥锁保护下依次发送，保证帧组连续性。
    for (const auto &frame : frames) {
        struct can_frame linux_frame{};

        linux_frame.can_id = frame.id;

        if (frame.is_extended) {
            linux_frame.can_id |= CAN_EFF_FLAG;
        }

        linux_frame.can_dlc = frame.dlc;

        for (std::size_t i = 0; i < frame.dlc; ++i) {
            linux_frame.data[i] = frame.data[i];
        }

        ssize_t written = -1;

        // 系统调用被信号中断时重试。
        do {
            written = ::write(socket_fd_, &linux_frame, CAN_MTU);
        } while (written < 0 && errno == EINTR);

        if (written < 0) {
            throw std::system_error(errno, std::generic_category(),
                                    "Failed to write CAN frame on " + config_.interface_name);
        }

        if (written != CAN_MTU) {
            throw std::runtime_error("Incomplete CAN frame write on " + config_.interface_name);
        }
    }
}

bool CanBus::is_open() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return socket_fd_ >= 0;
}

const std::string &CanBus::interface_name() const noexcept { return config_.interface_name; }

} // namespace leonardo_hardware::can
