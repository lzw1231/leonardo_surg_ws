
#pragma once

#include <array>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace leonardo_hardware::can {

/**
 * @brief Classical CAN 数据帧。
 */
struct CanFrame {
    /// CAN 标识符。
    std::uint32_t id{0};

    /// 是否使用 29 位扩展帧格式。
    bool is_extended{false};

    /// 数据长度，范围为 0～8。
    std::uint8_t dlc{8};

    /// CAN 数据区。
    std::array<std::uint8_t, 8> data{};
};

/**
 * @brief CAN 总线配置。
 *
 * Linux CAN 网络接口的创建、波特率、发送队列长度及启停状态
 * 由 Ubuntu 系统服务统一管理。
 *
 * C++ 通信模块只需要指定已经配置好的网络接口名称。
 */
struct CanBusConfig {
    /// Linux CAN 网络接口名称，例如 can0、can1。
    std::string interface_name;
};

/**
 * @brief Linux SocketCAN 单总线通信类。
 *
 * 一个 CanBus 实例对应一条 Linux CAN 网络接口。
 *
 * 本类仅管理自身的 SocketCAN Socket，不负责配置或启停
 * Linux CAN 网络接口。
 *
 * 当前仅实现 CAN 数据帧发送，不包含接收线程。
 */
class CanBus {
  public:
    explicit CanBus(const CanBusConfig &config);

    ~CanBus();

    CanBus(const CanBus &) = delete;
    CanBus &operator=(const CanBus &) = delete;

    CanBus(CanBus &&) = delete;
    CanBus &operator=(CanBus &&) = delete;

    /**
     * @brief 创建并绑定 SocketCAN Socket。
     *
     * 使用已经由系统配置并启用的 CAN 网络接口。
     */
    void open();

    /**
     * @brief 关闭当前实例持有的 SocketCAN Socket。
     *
     * 不修改 Linux CAN 网络接口的启停状态。
     */
    void close() noexcept;

    /**
     * @brief 发送单帧 CAN 数据。
     */
    void send(const CanFrame &frame);

    /**
     * @brief 按顺序连续发送多帧 CAN 数据。
     *
     * 同一实例内的其他发送线程不能插入当前帧组。
     */
    void send_frames(const std::vector<CanFrame> &frames);

    /**
     * @brief 判断 Socket 是否已经打开。
     */
    bool is_open() const noexcept;

    /**
     * @brief 获取网络接口名称。
     */
    const std::string &interface_name() const noexcept;

  private:
    /**
     * @brief 关闭 Socket。
     *
     * 调用时必须持有 mutex_。
     */
    void close_socket_locked() noexcept;

    CanBusConfig config_;

    /// SocketCAN Socket 文件描述符。
    int socket_fd_{-1};

    /// 保护 Socket 状态和发送操作。
    mutable std::mutex mutex_;
};

} // namespace leonardo_hardware::can
