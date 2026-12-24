#pragma once

#include <cstdint>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

namespace leonardo_can {

/**
 * @brief CAN 网络接口状态信息。
 *
 * 保存从 Linux 网络子系统读取的 CAN 接口配置及运行状态。
 */
struct CanInterfaceInfo {
    std::string name;

    bool exists{false};
    bool is_up{false};
    bool is_can_interface{false};

    std::uint32_t bitrate{0};
    std::uint32_t tx_queue_length{0};

    /**
     * @brief Linux CAN 控制器状态。
     *
     * 对应 Linux 内核定义的 CAN_STATE_*。
     * -1 表示无法获取状态。
     */
    int can_state{-1};
};

/**
 * @brief Leonardo CAN 环境检查节点。
 *
 * 本节点仅负责检查由 Ubuntu systemd 初始化的 CAN 网络接口，
 * 不负责创建 SocketCAN Socket，也不负责发送或接收 CAN 报文。
 *
 * 检查内容：
 * 1. CAN 网络接口是否存在；
 * 2. 网络接口是否处于 UP 状态；
 * 3. 网络接口类型是否为 CAN；
 * 4. CAN 波特率是否符合预期；
 * 5. 发送队列长度是否符合预期；
 * 6. CAN 控制器是否处于允许通信的状态。
 *
 * 本节点不会执行任何 CAN 网络接口配置操作。
 */
class LeonardoCanNode final : public rclcpp::Node {
  public:
    /**
     * @brief 构造函数。
     *
     * 节点启动时立即检查全部 CAN 接口。
     * 如果检查失败，将抛出异常，使节点启动失败。
     *
     * @param options ROS 2 节点配置选项。
     */
    explicit LeonardoCanNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    ~LeonardoCanNode() override = default;

  private:
    /**
     * @brief 检查全部 CAN 网络接口。
     *
     * @return true 所有接口均满足要求；
     * @return false 至少一个接口检查失败。
     */
    bool check_all_interfaces();

    /**
     * @brief 查询指定 CAN 网络接口的信息。
     *
     * 通过 Linux Netlink RTM_GETLINK 获取网络接口信息。
     *
     * @param interface_name 网络接口名称。
     * @return CanInterfaceInfo 接口信息。
     */
    CanInterfaceInfo query_interface(const std::string &interface_name) const;

    /**
     * @brief 验证单条 CAN 网络接口。
     *
     * @param info 已查询的接口信息。
     * @return true 接口满足要求；
     * @return false 接口不满足要求。
     */
    bool validate_interface(const CanInterfaceInfo &info) const;

    /**
     * @brief 输出 CAN 控制器状态。
     *
     * @param state Linux CAN 控制器状态值。
     * @return std::string 状态名称。
     */
    static std::string can_state_to_string(int state);

  private:
    /** @brief 需要检查的 CAN 网络接口。 */
    std::vector<std::string> can_interfaces_;

    /** @brief 预期 CAN 波特率，单位 bps。 */
    std::uint32_t expected_bitrate_{500000};

    /** @brief 预期发送队列长度。 */
    std::uint32_t expected_tx_queue_length_{100};
};

} // namespace leonardo_can