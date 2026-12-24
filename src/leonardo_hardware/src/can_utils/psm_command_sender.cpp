
#include "leonardo_hardware/can_utils/psm_command_sender.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <linux/can.h>
#include <stdexcept>

namespace leonardo_hardware::can {

namespace {

/**
 * @brief 将 16 位数据按照小端序写入 CAN 数据区。
 *
 * @param frame  目标 CAN 数据帧。
 * @param offset 数据写入起始位置。
 * @param value  待写入的 16 位数据。
 */
void write_u16_le(CanFrame &frame, std::size_t offset, std::uint16_t value) {

    frame.data[offset] = static_cast<std::uint8_t>(value & 0xFFU);

    frame.data[offset + 1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
}

} // namespace

PSMCommandSender::PSMCommandSender(CanBus &can_bus, std::uint32_t can_id) : can_bus_(can_bus), can_id_(can_id) {

    if (can_id_ > CAN_SFF_MASK) {
        throw std::invalid_argument("PSM CAN ID must be an 11-bit standard CAN ID.");
    }
}

bool PSMCommandSender::is_valid_raw16(double value) {

    // NaN 和正负无穷大均不允许参与 CAN 数据编码。
    if (!std::isfinite(value)) {
        return false;
    }

    // 按照原有编码规则向零截断。
    const long double truncated = std::trunc(static_cast<long double>(value));

    constexpr long double MIN_VALUE = static_cast<long double>(std::numeric_limits<std::int16_t>::min());

    constexpr long double MAX_VALUE = static_cast<long double>(std::numeric_limits<std::int16_t>::max());

    // 检查截断后的数值是否处于 int16_t 有效范围。
    return truncated >= MIN_VALUE && truncated <= MAX_VALUE;
}

bool PSMCommandSender::is_valid_command(const PSMPosition &position, const PSMOrientation &orientation,
                                        const PSMToolParameters &tool_parameters) {

    // 统一检查 A4、A5、A6 对应的全部 9 个数据。
    //
    // 任意一个数据无效，整组命令均不允许发送。
    return is_valid_raw16(position.x) && is_valid_raw16(position.y) && is_valid_raw16(position.z) &&

           is_valid_raw16(orientation.alpha) && is_valid_raw16(orientation.beta) && is_valid_raw16(orientation.gamma) &&

           is_valid_raw16(tool_parameters.delta) && is_valid_raw16(tool_parameters.theta) &&
           is_valid_raw16(tool_parameters.length);
}

std::uint16_t PSMCommandSender::encode_raw16(double value) {

    // 保留编码阶段的二次检查，避免无效数据进入整数转换。
    if (!std::isfinite(value)) {
        throw std::invalid_argument("Cannot encode NaN or infinity into CAN data.");
    }

    const long double truncated = std::trunc(static_cast<long double>(value));

    constexpr long double MIN_VALUE = static_cast<long double>(std::numeric_limits<std::int16_t>::min());

    constexpr long double MAX_VALUE = static_cast<long double>(std::numeric_limits<std::int16_t>::max());

    if (truncated < MIN_VALUE || truncated > MAX_VALUE) {
        throw std::out_of_range("CAN raw value exceeds the int16_t range.");
    }

    const auto signed_value = static_cast<std::int16_t>(truncated);

    // 有符号转无符号按模 2^16 转换，保留二进制补码位模式。
    return static_cast<std::uint16_t>(signed_value);
}

CanFrame PSMCommandSender::encode_a4(const PSMPosition &position, std::uint8_t sequence) const {

    CanFrame frame{};

    frame.id = can_id_;
    frame.is_extended = false;
    frame.dlc = 8;

    frame.data[0] = sequence;
    frame.data[1] = 0xA4;

    write_u16_le(frame, 2, encode_raw16(position.x));
    write_u16_le(frame, 4, encode_raw16(position.y));
    write_u16_le(frame, 6, encode_raw16(position.z));

    return frame;
}

CanFrame PSMCommandSender::encode_a5(const PSMOrientation &orientation, std::uint8_t sequence) const {

    CanFrame frame{};

    frame.id = can_id_;
    frame.is_extended = false;
    frame.dlc = 8;

    frame.data[0] = sequence;
    frame.data[1] = 0xA5;

    write_u16_le(frame, 2, encode_raw16(orientation.alpha));
    write_u16_le(frame, 4, encode_raw16(orientation.beta));
    write_u16_le(frame, 6, encode_raw16(orientation.gamma));

    return frame;
}

CanFrame PSMCommandSender::encode_a6(const PSMToolParameters &tool_parameters, std::uint8_t sequence) const {

    CanFrame frame{};

    frame.id = can_id_;
    frame.is_extended = false;
    frame.dlc = 8;

    frame.data[0] = sequence;
    frame.data[1] = 0xA6;

    write_u16_le(frame, 2, encode_raw16(tool_parameters.delta));
    write_u16_le(frame, 4, encode_raw16(tool_parameters.theta));
    write_u16_le(frame, 6, encode_raw16(tool_parameters.length));

    return frame;
}

std::uint8_t PSMCommandSender::send_end_effector_command(const PSMPosition &position, const PSMOrientation &orientation,
                                                         const PSMToolParameters &tool_parameters) {

    std::lock_guard<std::mutex> lock(mutex_);

    const std::uint8_t current_sequence = sequence_;

    // 第一步：统一检查整组命令的全部 9 个数据。
    //
    // 如果任意一个数据无效，则直接丢弃整组命令。
    // 不编码、不发送，也不递增命令序号。
    if (!is_valid_command(position, orientation, tool_parameters)) {
        return current_sequence;
    }

    // 第二步：全部数据有效后，再完成三帧编码。
    const CanFrame a4 = encode_a4(position, current_sequence);
    const CanFrame a5 = encode_a5(orientation, current_sequence);
    const CanFrame a6 = encode_a6(tool_parameters, current_sequence);

    // 第三步：按照 A4、A5、A6 顺序连续发送。
    //
    // 一次调用 send_frames，保证同一 CanBus 实例内
    // 不会有其他发送线程插入当前命令组。
    can_bus_.send_frames({a4, a5, a6});

    // 第四步：只有整组发送操作成功返回后，才递增序号。
    //
    // uint8_t 自然回绕，范围为 0～255。
    sequence_ = static_cast<std::uint8_t>(sequence_ + 1U);

    return current_sequence;
}

std::uint8_t PSMCommandSender::next_sequence() const {

    std::lock_guard<std::mutex> lock(mutex_);

    return sequence_;
}

} // namespace leonardo_hardware::can
