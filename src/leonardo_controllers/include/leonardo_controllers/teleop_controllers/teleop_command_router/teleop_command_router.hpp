
#pragma once

#include <array>
#include <atomic>
#include <controller_interface/controller_interface.hpp>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>
#include <string>

namespace leonardo_controllers {

/**
 * @brief 遥操作指令路由控制器。
 *
 * 本控制器负责读取左右 Omega 7 主手状态控制器导出的参考接口，
 * 根据脚踏开关事件选择对应的数据映射关系，并将映射结果发布到
 * ROS 2 Float64MultiArray 话题。
 *
 * 输入数据：
 *
 * 左侧主手：
 *   [x, y, z, roll, pitch, yaw, gripper]
 *
 * 右侧主手：
 *   [x, y, z, roll, pitch, yaw, gripper]
 *
 * 输出数据：
 *
 *   PSM1: [x, y, z, roll, pitch, yaw, gripper]
 *   PSM2: [x, y, z, roll, pitch, yaw, gripper]
 *   PSM3: [x, y, z, roll, pitch, yaw, gripper]
 *   ECM1: [x, y, z, roll, pitch, yaw, gripper]
 *   epoch
 *
 * 输出数组索引：
 *
 *   [0  -  6]  PSM1
 *   [7  - 13]  PSM2
 *   [14 - 20]  PSM3
 *   [21 - 27]  ECM1
 *   [28]       epoch
 *
 * 单位：
 *
 *   x、y、z：米
 *   roll、pitch、yaw：弧度
 *   gripper：沿用 Omega 7 控制器输出单位
 *
 * 设计原则：
 *
 * 1. 不进行正运动学或逆运动学计算。
 * 2. 不进行四元数转换或坐标变换。
 * 3. 不进行位置或姿态平滑处理。
 * 4. 所有输入和输出数据均使用固定大小缓存。
 * 5. 无效输入统一使用 NaN 表示。
 * 6. 只有收到踏板事件后，才允许执行对应的数据映射。
 * 7. 当前映射持续生效，直到收到新的踏板事件。
 * 8. 未参与当前映射的目标设备保留原有缓存数据。
 * 9. 使用 RealtimePublisher 将实时更新线程与 ROS 2 发布线程隔离。
 */
class TeleopCommandRouter : public controller_interface::ControllerInterface {
  public:
    TeleopCommandRouter() = default;

    ~TeleopCommandRouter() override = default;

    /**
     * @brief 初始化控制器并声明 ROS 2 参数。
     */
    controller_interface::CallbackReturn on_init() override;

    /**
     * @brief 配置控制器，创建踏板订阅器和指令发布器。
     */
    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;

    /**
     * @brief 激活控制器。
     */
    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

    /**
     * @brief 停用控制器。
     */
    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

    /**
     * @brief 清理控制器资源。
     */
    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &previous_state) override;

    /**
     * @brief 声明本控制器需要读取的上游参考接口。
     */
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    /**
     * @brief 本控制器不直接读取硬件状态接口。
     */
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    /**
     * @brief 控制器周期更新函数。
     */
    controller_interface::return_type update(const rclcpp::Time &time, const rclcpp::Duration &period) override;

  private:
    // =========================================================================
    // 数据规模定义
    // =========================================================================

    /// 单只 Omega 7 主手的数据维度。
    static constexpr std::size_t MASTER_DATA_SIZE = 7;

    /// 左右主手的输入接口总数。
    static constexpr std::size_t INPUT_DATA_SIZE = MASTER_DATA_SIZE * 2;

    /// 单个目标设备的数据维度。
    static constexpr std::size_t TARGET_DATA_SIZE = 7;

    /// 目标设备数量。
    static constexpr std::size_t TARGET_COUNT = 4;

    /// 所有目标设备的数据总数。
    static constexpr std::size_t OUTPUT_DATA_SIZE = TARGET_DATA_SIZE * TARGET_COUNT;

    /// epoch 在输出数组中的索引。
    static constexpr std::size_t EPOCH_INDEX = OUTPUT_DATA_SIZE;

    /// 最终发布的数据总数。
    static constexpr std::size_t MESSAGE_DATA_SIZE = OUTPUT_DATA_SIZE + 1;

    /// 左侧主手输入数据起始索引。
    static constexpr std::size_t LEFT_INPUT_OFFSET = 0;

    /// 右侧主手输入数据起始索引。
    static constexpr std::size_t RIGHT_INPUT_OFFSET = MASTER_DATA_SIZE;

    /// PSM1 目标数据起始索引。
    static constexpr std::size_t PSM1_OFFSET = 0;

    /// PSM2 目标数据起始索引。
    static constexpr std::size_t PSM2_OFFSET = TARGET_DATA_SIZE;

    /// PSM3 目标数据起始索引。
    static constexpr std::size_t PSM3_OFFSET = TARGET_DATA_SIZE * 2;

    /// ECM1 目标数据起始索引。
    static constexpr std::size_t ECM1_OFFSET = TARGET_DATA_SIZE * 3;

    /// 表示无效数据的 NaN。
    static constexpr double INVALID_VALUE = std::numeric_limits<double>::quiet_NaN();

    // =========================================================================
    // ROS 2 参数
    // =========================================================================

    /// 踏板按键事件话题。
    std::string pedal_key_event_topic_;

    /// 左侧 Omega 7 状态控制器参考接口前缀。
    std::string left_reference_prefix_;

    /// 右侧 Omega 7 状态控制器参考接口前缀。
    std::string right_reference_prefix_;

    /// 最终遥操作指令发布话题。
    std::string teleop_command_topic_;

    // =========================================================================
    // ROS 2 通信对象
    // =========================================================================

    /// 踏板按键事件订阅器。
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr pedal_subscription_;

    /// 实时安全的遥操作指令发布器。
    realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr teleop_command_publisher_;

    // =========================================================================
    // 输入数据缓存
    // =========================================================================

    /**
     * @brief 左右 Omega 7 主手输入数据缓存。
     *
     * 数据排列：
     *
     * [0 - 6]   左侧主手
     * [7 - 13]  右侧主手
     *
     * 每个 update() 周期重新读取。
     * 无效数据使用 NaN 表示。
     */
    std::array<double, INPUT_DATA_SIZE> master_data_{};

    // =========================================================================
    // 输出数据缓存
    // =========================================================================

    /**
     * @brief 四个目标设备的数据缓存。
     *
     * 数据排列：
     *
     * [0  -  6]  PSM1
     * [7  - 13]  PSM2
     * [14 - 20]  PSM3
     * [21 - 27]  ECM1
     *
     * 初始值全部为 NaN。
     *
     * 未参与当前映射的目标设备保留原有数据。
     */
    std::array<double, OUTPUT_DATA_SIZE> destination_data_{};

    // =========================================================================
    // 踏板事件状态
    // =========================================================================

    /**
     * @brief 原子保存最新踏板按键及事件序号。
     *
     * 使用一个 uint64_t 同时保存两个信息：
     *
     * 高 32 位：踏板事件序号。
     * 低 32 位：最近一次踏板按键值。
     *
     * 通过 CAS 操作保证两项信息作为一个整体更新。
     */
    std::atomic<std::uint64_t> pedal_event_state_{0};

    /// update() 上一次处理的踏板事件序号。
    std::uint32_t last_processed_event_count_{0};

    /// 当前有效映射按键。
    std::int32_t current_pedal_key_{0};

    /// 已处理的踏板事件累计计数。
    std::uint64_t epoch_{0};

    // =========================================================================
    // 内部函数
    // =========================================================================

    /**
     * @brief 踏板按键事件回调。
     *
     * 每收到一条踏板消息：
     *
     * 1. 更新最近一次按键值。
     * 2. 将事件序号增加 1。
     *
     * 两项信息通过一次原子 CAS 操作更新。
     */
    void pedal_event_callback(const std_msgs::msg::Int32::SharedPtr msg);

    /**
     * @brief 从上游参考接口读取左右主手数据。
     *
     * 读取失败、数值无效或出现 NaN/Inf 时，
     * 对应输入缓存设置为 NaN。
     */
    void read_master_data();

    /**
     * @brief 根据当前踏板按键执行数据映射。
     *
     * 映射关系由用户自行指定。
     */
    void update_mapping();

    /**
     * @brief 将指定源数据复制到目标缓存。
     *
     * 完整复制七维数据，包括 NaN。
     *
     * @param source_offset 源数据起始索引。
     * @param destination_offset 目标数据起始索引。
     */
    void copy_source_to_destination(std::size_t source_offset, std::size_t destination_offset);

    /**
     * @brief 将目标缓存数据写入实时发布消息并发布。
     *
     * 如果实时发布器当前无法获得锁，
     * 则跳过本次发布，不阻塞 update()。
     */
    void publish_teleop_command();

    /**
     * @brief 初始化所有目标数据为 NaN。
     */
    void reset_destination_data();
};

} // namespace leonardo_controllers
