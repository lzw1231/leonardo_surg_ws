#include "leonardo_can/leonardo_can_node.hpp"

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <limits>
#include <linux/can.h>
#include <linux/can/netlink.h>
#include <linux/if_link.h>
#include <linux/netlink.h>
#include <linux/rtnetlink.h>
#include <memory>
#include <net/if.h>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <unistd.h>

namespace leonardo_can {

namespace {

/** @brief Netlink 接收超时时间，单位毫秒。 */
constexpr int NETLINK_TIMEOUT_MS = 2000;

/** @brief Netlink 接收缓冲区大小。 */
constexpr std::size_t NETLINK_BUFFER_SIZE = 8192;

/**
 * @brief Netlink Socket 文件描述符管理类。
 *
 * 通过 RAII 保证 Socket 在离开作用域时自动关闭。
 */
class ScopedSocket {
  public:
    explicit ScopedSocket(int fd) : fd_(fd) {}

    ~ScopedSocket() {
        if (fd_ >= 0) {
            close(fd_);
        }
    }

    ScopedSocket(const ScopedSocket &) = delete;
    ScopedSocket &operator=(const ScopedSocket &) = delete;

    ScopedSocket(ScopedSocket &&) = delete;
    ScopedSocket &operator=(ScopedSocket &&) = delete;

    [[nodiscard]] int get() const { return fd_; }

  private:
    int fd_{-1};
};

/**
 * @brief Netlink 查询结果解析结构。
 */
struct NetlinkQueryResult {
    CanInterfaceInfo info;
    bool found{false};
};

/**
 * @brief 读取 Netlink 属性中的 uint32_t 数据。
 *
 * @param attribute Netlink 属性。
 * @param value 输出数值。
 * @return true 数据读取成功；
 * @return false 属性数据长度不足。
 */
bool read_u32_attribute(const struct rtattr *attribute, std::uint32_t &value) {

    if (RTA_PAYLOAD(attribute) < static_cast<int>(sizeof(value))) {
        return false;
    }

    std::memcpy(&value, RTA_DATA(attribute), sizeof(value));

    return true;
}

/**
 * @brief 解析 CAN 接口的嵌套属性。
 *
 * 从 IFLA_LINKINFO 中读取：
 * - IFLA_INFO_KIND
 * - IFLA_INFO_DATA
 *
 * 从 IFLA_INFO_DATA 中读取：
 * - IFLA_CAN_BITTIMING
 * - IFLA_CAN_STATE
 *
 * @param link_info_attr IFLA_LINKINFO 属性。
 * @param info 接口信息输出对象。
 */
void parse_link_info(const struct rtattr *link_info_attr, CanInterfaceInfo &info) {

    int remaining = RTA_PAYLOAD(link_info_attr);

    auto *attribute = static_cast<struct rtattr *>(RTA_DATA(link_info_attr));

    for (; RTA_OK(attribute, remaining); attribute = RTA_NEXT(attribute, remaining)) {

        switch (attribute->rta_type) {

        case IFLA_INFO_KIND: {
            const int payload_size = RTA_PAYLOAD(attribute);

            if (payload_size <= 0) {
                break;
            }

            const auto *kind = static_cast<const char *>(RTA_DATA(attribute));

            const std::size_t kind_length = strnlen(kind, static_cast<std::size_t>(payload_size));

            info.is_can_interface = std::string(kind, kind_length) == "can";

            break;
        }

        case IFLA_INFO_DATA: {
            int data_remaining = RTA_PAYLOAD(attribute);

            auto *data_attribute = static_cast<struct rtattr *>(RTA_DATA(attribute));

            for (; RTA_OK(data_attribute, data_remaining); data_attribute = RTA_NEXT(data_attribute, data_remaining)) {

                switch (data_attribute->rta_type) {

                case IFLA_CAN_BITTIMING: {
                    if (RTA_PAYLOAD(data_attribute) < static_cast<int>(sizeof(struct can_bittiming))) {
                        break;
                    }

                    struct can_bittiming timing{};

                    std::memcpy(&timing, RTA_DATA(data_attribute), sizeof(timing));

                    info.bitrate = timing.bitrate;

                    break;
                }

                case IFLA_CAN_STATE: {
                    std::uint32_t state{0};

                    if (!read_u32_attribute(data_attribute, state)) {
                        break;
                    }

                    info.can_state = static_cast<int>(state);

                    break;
                }

                default:
                    break;
                }
            }

            break;
        }

        default:
            break;
        }
    }
}

/**
 * @brief 解析 RTM_NEWLINK 消息。
 *
 * @param message Netlink 消息。
 * @param expected_index 目标网络接口索引。
 * @return NetlinkQueryResult 解析结果。
 */
NetlinkQueryResult parse_link_message(const struct nlmsghdr *message, unsigned int expected_index) {

    NetlinkQueryResult result;

    if (message->nlmsg_type != RTM_NEWLINK) {
        return result;
    }

    if (message->nlmsg_len < NLMSG_LENGTH(sizeof(struct ifinfomsg))) {
        return result;
    }

    const auto *if_info = static_cast<const struct ifinfomsg *>(NLMSG_DATA(message));

    if (if_info->ifi_index != static_cast<int>(expected_index)) {
        return result;
    }

    result.info.exists = true;

    result.info.is_up = (if_info->ifi_flags & IFF_UP) != 0;

    int remaining = IFLA_PAYLOAD(message);

    auto *attribute = IFLA_RTA(if_info);

    for (; RTA_OK(attribute, remaining); attribute = RTA_NEXT(attribute, remaining)) {

        switch (attribute->rta_type) {

        case IFLA_IFNAME: {
            const int payload_size = RTA_PAYLOAD(attribute);

            if (payload_size <= 0) {
                break;
            }

            const auto *name = static_cast<const char *>(RTA_DATA(attribute));

            const std::size_t name_length = strnlen(name, static_cast<std::size_t>(payload_size));

            result.info.name.assign(name, name_length);

            break;
        }

        case IFLA_TXQLEN: {
            std::uint32_t tx_queue_length{0};

            if (read_u32_attribute(attribute, tx_queue_length)) {
                result.info.tx_queue_length = tx_queue_length;
            }

            break;
        }

        case IFLA_LINKINFO:
            parse_link_info(attribute, result.info);
            break;

        default:
            break;
        }
    }

    result.found = true;

    return result;
}

/**
 * @brief 通过 Netlink 查询网络接口。
 *
 * 仅发送 RTM_GETLINK 查询请求，不修改网络接口配置。
 *
 * @param interface_name 网络接口名称。
 * @return CanInterfaceInfo 网络接口信息。
 */
CanInterfaceInfo netlink_query_interface(const std::string &interface_name) {

    CanInterfaceInfo empty_info;
    empty_info.name = interface_name;

    // 通过接口名称获取 Linux 网络接口索引。
    const unsigned int interface_index = if_nametoindex(interface_name.c_str());

    if (interface_index == 0) {
        return empty_info;
    }

    // 创建 Netlink Socket。
    const int socket_fd = socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC, NETLINK_ROUTE);

    if (socket_fd < 0) {
        throw std::runtime_error("Failed to create Netlink socket: " + std::string(std::strerror(errno)));
    }

    ScopedSocket socket_guard(socket_fd);

    // 绑定本地 Netlink 地址。
    struct sockaddr_nl local_address{};

    local_address.nl_family = AF_NETLINK;

    if (bind(socket_fd, reinterpret_cast<struct sockaddr *>(&local_address), sizeof(local_address)) < 0) {

        throw std::runtime_error("Failed to bind Netlink socket: " + std::string(std::strerror(errno)));
    }

    // 设置接收超时，避免查询请求一直阻塞。
    struct pollfd poll_descriptor{};

    poll_descriptor.fd = socket_fd;
    poll_descriptor.events = POLLIN;

    // 构造 RTM_GETLINK 请求。
    struct {
        struct nlmsghdr header;
        struct ifinfomsg interface_info;
    } request{};

    request.header.nlmsg_len = NLMSG_LENGTH(sizeof(struct ifinfomsg));

    request.header.nlmsg_type = RTM_GETLINK;
    request.header.nlmsg_flags = NLM_F_REQUEST;
    request.header.nlmsg_seq = 1;

    request.interface_info.ifi_family = AF_UNSPEC;
    request.interface_info.ifi_index = static_cast<int>(interface_index);

    struct sockaddr_nl kernel_address{};

    kernel_address.nl_family = AF_NETLINK;
    kernel_address.nl_pid = 0;

    // 发送查询请求。
    const ssize_t sent = sendto(socket_fd, &request, request.header.nlmsg_len, 0,
                                reinterpret_cast<struct sockaddr *>(&kernel_address), sizeof(kernel_address));

    if (sent < 0) {
        throw std::runtime_error("Failed to send Netlink request for " + interface_name + ": " +
                                 std::string(std::strerror(errno)));
    }

    if (static_cast<std::size_t>(sent) != request.header.nlmsg_len) {

        throw std::runtime_error("Incomplete Netlink request for " + interface_name);
    }

    // 接收并解析内核响应。
    alignas(struct nlmsghdr) char buffer[NETLINK_BUFFER_SIZE]{};

    while (true) {

        poll_descriptor.revents = 0;

        const int poll_result = poll(&poll_descriptor, 1, NETLINK_TIMEOUT_MS);

        if (poll_result < 0) {

            if (errno == EINTR) {
                continue;
            }

            throw std::runtime_error("Netlink poll failed for " + interface_name + ": " +
                                     std::string(std::strerror(errno)));
        }

        if (poll_result == 0) {
            throw std::runtime_error("Netlink response timeout for " + interface_name);
        }

        if ((poll_descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
            throw std::runtime_error("Netlink socket reported an error for " + interface_name);
        }

        struct sockaddr_nl sender_address{};

        socklen_t sender_length = sizeof(sender_address);

        const ssize_t received = recvfrom(socket_fd, buffer, sizeof(buffer), 0,
                                          reinterpret_cast<struct sockaddr *>(&sender_address), &sender_length);

        if (received < 0) {

            if (errno == EINTR) {
                continue;
            }

            throw std::runtime_error("Failed to receive Netlink response for " + interface_name + ": " +
                                     std::string(std::strerror(errno)));
        }

        if (received == 0) {
            throw std::runtime_error("Received an empty Netlink response for " + interface_name);
        }

        // 只接受来自 Linux 内核的 Netlink 响应。
        if (sender_address.nl_family != AF_NETLINK || sender_address.nl_pid != 0) {
            continue;
        }

        unsigned int remaining = static_cast<unsigned int>(received);

        auto *message = reinterpret_cast<struct nlmsghdr *>(buffer);

        for (; NLMSG_OK(message, remaining); message = NLMSG_NEXT(message, remaining)) {

            // 忽略其他请求对应的响应。
            if (message->nlmsg_seq != request.header.nlmsg_seq) {
                continue;
            }

            // 处理 Netlink 错误消息。
            if (message->nlmsg_type == NLMSG_ERROR) {

                if (message->nlmsg_len < NLMSG_LENGTH(sizeof(struct nlmsgerr))) {
                    throw std::runtime_error("Malformed Netlink error response for " + interface_name);
                }

                const auto *netlink_error = static_cast<const struct nlmsgerr *>(NLMSG_DATA(message));

                if (netlink_error->error != 0) {

                    const int error_number = -netlink_error->error;

                    throw std::runtime_error("Netlink query failed for " + interface_name + ": " +
                                             std::string(std::strerror(error_number)));
                }

                continue;
            }

            // 处理目标网络接口信息。
            if (message->nlmsg_type == RTM_NEWLINK) {

                const auto query_result = parse_link_message(message, interface_index);

                if (query_result.found) {
                    return query_result.info;
                }
            }

            // 处理查询结束消息。
            if (message->nlmsg_type == NLMSG_DONE) {
                return empty_info;
            }
        }
    }
}

// ============================================================
// 参数范围检查
// ============================================================

/**
 * @brief 将 ROS 2 整数参数转换为 uint32_t。
 *
 * ROS 2 参数系统使用 int64_t 表示整数参数。
 * 此函数负责检查范围并完成安全转换。
 *
 * @param parameter_name 参数名称。
 * @param value 参数值。
 * @param allow_zero 是否允许零。
 * @return std::uint32_t 转换后的数值。
 */
std::uint32_t checked_uint32_parameter(const std::string &parameter_name, std::int64_t value, bool allow_zero) {

    const auto maximum = static_cast<std::int64_t>(std::numeric_limits<std::uint32_t>::max());

    if ((!allow_zero && value <= 0) || (allow_zero && value < 0) || value > maximum) {

        throw std::invalid_argument("Parameter '" + parameter_name + "' is outside the valid uint32_t range.");
    }

    return static_cast<std::uint32_t>(value);
}

} // namespace

// ============================================================
// LeonardoCanNode
// ============================================================

LeonardoCanNode::LeonardoCanNode(const rclcpp::NodeOptions &options) : Node("leonardo_can_node", options) {

    // 声明 CAN 环境检查参数。
    can_interfaces_ = this->declare_parameter<std::vector<std::string>>("can_interfaces", {"can0", "can1"});

    // ROS 2 参数整数类型为 int64_t，转换前进行范围检查。
    const std::int64_t expected_bitrate = this->declare_parameter<std::int64_t>("expected_bitrate", 500000);

    const std::int64_t expected_tx_queue_length =
        this->declare_parameter<std::int64_t>("expected_tx_queue_length", 100);

    expected_bitrate_ = checked_uint32_parameter("expected_bitrate", expected_bitrate, false);

    expected_tx_queue_length_ = checked_uint32_parameter("expected_tx_queue_length", expected_tx_queue_length, true);

    RCLCPP_INFO(this->get_logger(), "Leonardo CAN environment checker started.");

    RCLCPP_INFO(this->get_logger(), "Expected bitrate: %u bps.", expected_bitrate_);

    RCLCPP_INFO(this->get_logger(), "Expected TX queue length: %u.", expected_tx_queue_length_);

    // 节点启动时立即检查所有 CAN 接口。
    if (!check_all_interfaces()) {
        throw std::runtime_error("Leonardo CAN environment validation failed.");
    }

    RCLCPP_INFO(this->get_logger(), "All CAN interfaces passed validation.");
}

// ============================================================
// 检查全部 CAN 接口
// ============================================================

bool LeonardoCanNode::check_all_interfaces() {

    if (can_interfaces_.empty()) {

        RCLCPP_ERROR(this->get_logger(), "No CAN interfaces configured.");

        return false;
    }

    bool all_valid = true;

    for (const auto &interface_name : can_interfaces_) {

        RCLCPP_INFO(this->get_logger(), "Checking CAN interface: %s", interface_name.c_str());

        try {

            const auto info = query_interface(interface_name);

            if (!validate_interface(info)) {
                all_valid = false;
            }

        } catch (const std::exception &exception) {

            RCLCPP_ERROR(this->get_logger(), "Failed to inspect %s: %s", interface_name.c_str(), exception.what());

            all_valid = false;
        }
    }

    return all_valid;
}

// ============================================================
// 查询 CAN 接口
// ============================================================

CanInterfaceInfo LeonardoCanNode::query_interface(const std::string &interface_name) const {

    return netlink_query_interface(interface_name);
}

// ============================================================
// 验证 CAN 接口
// ============================================================

bool LeonardoCanNode::validate_interface(const CanInterfaceInfo &info) const {

    bool valid = true;

    RCLCPP_INFO(this->get_logger(), "----------------------------------------");

    RCLCPP_INFO(this->get_logger(), "Interface: %s", info.name.c_str());

    // 1. 检查接口是否存在。
    if (!info.exists) {

        RCLCPP_ERROR(this->get_logger(), "%s does not exist.", info.name.c_str());

        return false;
    }

    // 2. 检查接口类型。
    if (!info.is_can_interface) {

        RCLCPP_ERROR(this->get_logger(), "%s is not a CAN network interface.", info.name.c_str());

        valid = false;
    }

    // 3. 检查接口是否 UP。
    if (!info.is_up) {

        RCLCPP_ERROR(this->get_logger(), "%s is not UP.", info.name.c_str());

        valid = false;

    } else {

        RCLCPP_INFO(this->get_logger(), "%s is UP.", info.name.c_str());
    }

    // 4. 检查波特率。
    if (info.bitrate != expected_bitrate_) {

        RCLCPP_ERROR(this->get_logger(), "%s bitrate mismatch: expected %u, actual %u.", info.name.c_str(),
                     expected_bitrate_, info.bitrate);

        valid = false;

    } else {

        RCLCPP_INFO(this->get_logger(), "%s bitrate: %u bps.", info.name.c_str(), info.bitrate);
    }

    // 5. 检查发送队列长度。
    if (info.tx_queue_length != expected_tx_queue_length_) {

        RCLCPP_ERROR(this->get_logger(), "%s TX queue length mismatch: expected %u, actual %u.", info.name.c_str(),
                     expected_tx_queue_length_, info.tx_queue_length);

        valid = false;

    } else {

        RCLCPP_INFO(this->get_logger(), "%s TX queue length: %u.", info.name.c_str(), info.tx_queue_length);
    }

    // 6. 检查 CAN 控制器状态。
    if (info.can_state < 0) {

        RCLCPP_WARN(this->get_logger(), "%s CAN controller state is unavailable.", info.name.c_str());

    } else {

        const std::string state = can_state_to_string(info.can_state);

        RCLCPP_INFO(this->get_logger(), "%s CAN controller state: %s.", info.name.c_str(), state.c_str());

        switch (info.can_state) {

        case CAN_STATE_ERROR_ACTIVE:
            break;

        case CAN_STATE_ERROR_WARNING:
            RCLCPP_WARN(this->get_logger(), "%s CAN controller is in ERROR-WARNING state.", info.name.c_str());
            break;

        case CAN_STATE_ERROR_PASSIVE:
            RCLCPP_WARN(this->get_logger(), "%s CAN controller is in ERROR-PASSIVE state.", info.name.c_str());
            break;

        case CAN_STATE_BUS_OFF:
            RCLCPP_ERROR(this->get_logger(), "%s CAN controller is BUS-OFF.", info.name.c_str());

            valid = false;
            break;

        case CAN_STATE_STOPPED:
            RCLCPP_ERROR(this->get_logger(), "%s CAN controller is STOPPED.", info.name.c_str());

            valid = false;
            break;

        case CAN_STATE_SLEEPING:
            RCLCPP_ERROR(this->get_logger(), "%s CAN controller is SLEEPING.", info.name.c_str());

            valid = false;
            break;

        default:
            RCLCPP_WARN(this->get_logger(), "%s has an unknown CAN controller state: %d.", info.name.c_str(),
                        info.can_state);
            break;
        }
    }

    if (valid) {

        RCLCPP_INFO(this->get_logger(), "%s validation successful.", info.name.c_str());

    } else {

        RCLCPP_ERROR(this->get_logger(), "%s validation failed.", info.name.c_str());
    }

    return valid;
}

// ============================================================
// CAN 状态转换为字符串
// ============================================================

std::string LeonardoCanNode::can_state_to_string(int state) {

    switch (state) {

    case CAN_STATE_ERROR_ACTIVE:
        return "ERROR-ACTIVE";

    case CAN_STATE_ERROR_WARNING:
        return "ERROR-WARNING";

    case CAN_STATE_ERROR_PASSIVE:
        return "ERROR-PASSIVE";

    case CAN_STATE_BUS_OFF:
        return "BUS-OFF";

    case CAN_STATE_STOPPED:
        return "STOPPED";

    case CAN_STATE_SLEEPING:
        return "SLEEPING";

    default:
        return "UNKNOWN";
    }
}

} // namespace leonardo_can