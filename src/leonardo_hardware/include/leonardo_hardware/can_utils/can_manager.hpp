
#pragma once

#include "leonardo_hardware/can_utils/can_bus.hpp"
#include <cstdint>
#include <mutex>

namespace leonardo_hardware::can {

/**
 * @brief Leonardo CAN 设备标识符。
 *
 * PSM1、PSM2 使用 can0。
 * PSM3、ECM1 使用 can1。
 */
namespace CanDeviceIds {

inline constexpr std::uint32_t PSM1 = 0x441;
inline constexpr std::uint32_t PSM2 = 0x442;
inline constexpr std::uint32_t PSM3 = 0x443;
inline constexpr std::uint32_t ECM1 = 0x444;

} // namespace CanDeviceIds

/**
 * @brief CAN 总线通道。
 */
enum class CanChannel { CAN0, CAN1 };

/**
 * @brief Leonardo CAN 总线统一管理类。
 *
 * 统一管理两条物理 CAN 总线：
 *
 * can0：
 * - PSM1
 * - PSM2
 *
 * can1：
 * - PSM3
 * - ECM1
 *
 * 每条总线只创建一个 CanBus 实例。
 *
 * 本类只管理 SocketCAN Socket 的生命周期，
 * 不负责 Linux CAN 网络接口的配置和启停。
 */
class CanManager {
  public:
    CanManager();

    ~CanManager();

    CanManager(const CanManager &) = delete;
    CanManager &operator=(const CanManager &) = delete;

    /**
     * @brief 打开全部 CAN 总线。
     *
     * 如果任意一条总线打开失败，
     * 则关闭两条总线已经打开的 Socket 并抛出异常。
     */
    void open();

    /**
     * @brief 关闭全部 CAN Socket。
     */
    void close() noexcept;

    /**
     * @brief 获取指定 CAN 总线。
     */
    CanBus &get_bus(CanChannel channel);

    /**
     * @brief 获取 CAN0。
     */
    CanBus &can0() noexcept;

    /**
     * @brief 获取 CAN1。
     */
    CanBus &can1() noexcept;

    /**
     * @brief 判断两条 CAN 总线是否均已打开。
     */
    bool is_open() const noexcept;

  private:
    /// CAN0：PSM1、PSM2。
    CanBus can0_;

    /// CAN1：PSM3、ECM1。
    CanBus can1_;

    /// 保护总线统一管理操作。
    mutable std::mutex mutex_;
};

} // namespace leonardo_hardware::can
