
#pragma once

#include "leonardo_hardware/can_utils/can_bus.hpp"
#include <cstdint>
#include <mutex>

namespace leonardo_hardware::can {

/**
 * @brief PSM 末端位置原始数据。
 *
 * 当前仅用于 CAN 通信链路验证，不进行单位转换或数值缩放。
 */
struct PSMPosition {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

/**
 * @brief PSM 末端姿态原始数据。
 *
 * 当前映射关系：
 * alpha = roll
 * beta  = pitch
 * gamma = yaw
 */
struct PSMOrientation {
    double alpha{0.0};
    double beta{0.0};
    double gamma{0.0};
};

/**
 * @brief PSM 工具参数原始数据。
 *
 * 当前链路验证映射关系：
 * delta  = roll
 * theta  = pitch
 * length = yaw
 *
 * 当前不处理工具参数的实际物理意义。
 */
struct PSMToolParameters {
    double delta{0.0};
    double theta{0.0};
    double length{0.0};
};

/**
 * @brief PSM CAN 命令发送器。
 *
 * 一次完整的命令由 A4、A5、A6 三帧组成。
 *
 * A4：x、y、z。
 * A5：roll、pitch、yaw。
 * A6：roll、pitch、yaw。
 *
 * 三帧使用相同的序号，并按照 A4、A5、A6 顺序发送。
 *
 * 发送前必须统一检查全部 9 个数据。
 * 任意一个数据无效，则整组命令全部丢弃。
 *
 * 当前仅用于验证 CAN 通信链路，不包含物理量转换。
 */
class PSMCommandSender {
  public:
    /**
     * @param can_bus 对应的 CAN 总线。
     * @param can_id  PSM 设备 CAN ID。
     */
    PSMCommandSender(CanBus &can_bus, std::uint32_t can_id);

    /**
     * @brief 发送完整的 PSM 末端命令。
     *
     * 发送前统一检查 A4、A5、A6 对应的全部 9 个数据。
     *
     * 如果任意数据无效：
     * - 不发送任何 CAN 帧；
     * - 不递增命令序号；
     * - 正常返回当前序号。
     *
     * 如果全部数据有效：
     * - 按照 A4、A5、A6 顺序发送；
     * - 三帧使用相同序号；
     * - 整组发送成功后递增序号。
     *
     * @return 本次使用或尝试使用的命令序号。
     */
    std::uint8_t send_end_effector_command(const PSMPosition &position, const PSMOrientation &orientation,
                                           const PSMToolParameters &tool_parameters);

    /**
     * @brief 获取下一次待使用的命令序号。
     */
    std::uint8_t next_sequence() const;

  private:
    /**
     * @brief 检查单个原始数据是否可以编码为 int16_t。
     *
     * 检查规则：
     * 1. 输入必须为有限值；
     * 2. 向零截断；
     * 3. 截断后的值必须处于 int16_t 范围。
     */
    static bool is_valid_raw16(double value);

    /**
     * @brief 检查一组 PSM 命令数据是否全部有效。
     *
     * 统一检查全部 9 个数据：
     * - 位置：x、y、z；
     * - 姿态：alpha、beta、gamma；
     * - 工具参数：delta、theta、length。
     *
     * 任意一个数据无效，整组命令均视为无效。
     */
    static bool is_valid_command(const PSMPosition &position, const PSMOrientation &orientation,
                                 const PSMToolParameters &tool_parameters);

    /**
     * @brief 将原始浮点数转换为 16 位有符号整数位模式。
     *
     * 处理规则：
     * 1. 检查输入是否为有限值；
     * 2. 向零截断；
     * 3. 检查截断后的值是否处于 int16_t 范围；
     * 4. 转换为 int16_t；
     * 5. 转换为 uint16_t，保留二进制补码位模式。
     *
     * 不进行缩放，不进行数值钳位。
     */
    static std::uint16_t encode_raw16(double value);

    /**
     * @brief 编码 A4 位置数据帧。
     */
    CanFrame encode_a4(const PSMPosition &position, std::uint8_t sequence) const;

    /**
     * @brief 编码 A5 姿态数据帧。
     */
    CanFrame encode_a5(const PSMOrientation &orientation, std::uint8_t sequence) const;

    /**
     * @brief 编码 A6 工具参数数据帧。
     */
    CanFrame encode_a6(const PSMToolParameters &tool_parameters, std::uint8_t sequence) const;

    /// 对应的 CAN 总线。
    CanBus &can_bus_;

    /// PSM 设备 CAN ID。
    std::uint32_t can_id_;

    /// 当前待使用的指令序号。
    std::uint8_t sequence_{0};

    /// 保护序号和命令发送操作。
    mutable std::mutex mutex_;
};

} // namespace leonardo_hardware::can
