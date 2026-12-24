
#include "leonardo_hardware/can_utils/can_manager.hpp"

#include <stdexcept>

namespace leonardo_hardware::can {

CanManager::CanManager() : can0_(CanBusConfig{"can0"}), can1_(CanBusConfig{"can1"}) {}

CanManager::~CanManager() { close(); }

void CanManager::open() {
    std::lock_guard<std::mutex> lock(mutex_);

    // 两条总线均已打开时，无需重复初始化。
    if (can0_.is_open() && can1_.is_open()) {
        return;
    }

    try {
        // 先打开 CAN0。
        if (!can0_.is_open()) {
            can0_.open();
        }

        // 再打开 CAN1。
        if (!can1_.is_open()) {
            can1_.open();
        }

    } catch (...) {
        // 任意总线打开失败时，回滚两条总线的 Socket。
        can1_.close();
        can0_.close();

        throw;
    }
}

void CanManager::close() noexcept {
    std::lock_guard<std::mutex> lock(mutex_);

    // 关闭 Socket，不改变 Linux CAN 网络接口状态。
    can1_.close();
    can0_.close();
}

CanBus &CanManager::get_bus(CanChannel channel) {
    switch (channel) {
    case CanChannel::CAN0:
        return can0_;

    case CanChannel::CAN1:
        return can1_;

    default:
        throw std::invalid_argument("Unknown CAN channel.");
    }
}

CanBus &CanManager::can0() noexcept { return can0_; }

CanBus &CanManager::can1() noexcept { return can1_; }

bool CanManager::is_open() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);

    return can0_.is_open() && can1_.is_open();
}

} // namespace leonardo_hardware::can
