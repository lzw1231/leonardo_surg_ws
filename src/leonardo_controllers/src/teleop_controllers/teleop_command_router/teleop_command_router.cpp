
#include "leonardo_controllers/teleop_controllers/teleop_command_router/teleop_command_router.hpp"

#include <algorithm>
#include <exception>
#include <functional>
#include <pluginlib/class_list_macros.hpp>
#include <utility>

namespace leonardo_controllers {

// =============================================================================
// 生命周期函数
// =============================================================================

controller_interface::CallbackReturn TeleopCommandRouter::on_init() {
    try {
        // 声明踏板按键事件话题。
        auto_declare<std::string>("pedal_key_event_topic", "/leonardo/foot_pedal/pedal_key_event");

        // 声明左右 Omega 7 状态控制器的参考接口前缀。
        auto_declare<std::string>("left_reference_prefix", "omega_7_left_state_controller");

        auto_declare<std::string>("right_reference_prefix", "omega_7_right_state_controller");

        // 声明最终遥操作指令发布话题。
        auto_declare<std::string>("teleop_command_topic", "/leonardo/teleop/teleop_command");

    } catch (const std::exception &e) {
        RCLCPP_ERROR(get_node()->get_logger(), "TeleopCommandRouter 参数声明失败：%s", e.what());

        return controller_interface::CallbackReturn::ERROR;
    }

    return controller_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
// 配置函数
// =============================================================================

controller_interface::CallbackReturn
TeleopCommandRouter::on_configure(const rclcpp_lifecycle::State & /*previous_state*/) {

    try {
        // ---------------------------------------------------------------------
        // 1. 读取 ROS 2 参数
        // ---------------------------------------------------------------------

        pedal_key_event_topic_ = get_node()->get_parameter("pedal_key_event_topic").as_string();

        left_reference_prefix_ = get_node()->get_parameter("left_reference_prefix").as_string();

        right_reference_prefix_ = get_node()->get_parameter("right_reference_prefix").as_string();

        teleop_command_topic_ = get_node()->get_parameter("teleop_command_topic").as_string();

        // ---------------------------------------------------------------------
        // 2. 初始化数据缓存
        // ---------------------------------------------------------------------

        master_data_.fill(INVALID_VALUE);

        reset_destination_data();

        // 初始化踏板事件状态。
        // 必须在创建订阅器之前完成，避免丢失初始化期间收到的事件。
        pedal_event_state_.store(0, std::memory_order_relaxed);

        last_processed_event_count_ = 0;
        current_pedal_key_ = 0;
        epoch_ = 0;

        // ---------------------------------------------------------------------
        // 3. 创建实时遥操作指令发布器
        // ---------------------------------------------------------------------

        const auto qos = rclcpp::QoS(1).reliable().durability_volatile();

        teleop_command_publisher_ =
            std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(
                get_node(), teleop_command_topic_, qos);

        // 在非实时配置阶段预先分配消息数组。
        // update() 周期内不再调整数组大小。
        teleop_command_publisher_->msg_.data.resize(MESSAGE_DATA_SIZE);

        // 初始化发布消息。
        std::fill(teleop_command_publisher_->msg_.data.begin(), teleop_command_publisher_->msg_.data.end(),
                  INVALID_VALUE);

        teleop_command_publisher_->msg_.data[EPOCH_INDEX] = 0.0;

        // ---------------------------------------------------------------------
        // 4. 创建踏板按键事件订阅器
        // ---------------------------------------------------------------------

        pedal_subscription_ = get_node()->create_subscription<std_msgs::msg::Int32>(
            pedal_key_event_topic_, rclcpp::QoS(10),
            std::bind(&TeleopCommandRouter::pedal_event_callback, this, std::placeholders::_1));

        // ---------------------------------------------------------------------
        // 5. 输出配置日志
        // ---------------------------------------------------------------------

        RCLCPP_INFO(get_node()->get_logger(), "TeleopCommandRouter 配置完成。");

        RCLCPP_INFO(get_node()->get_logger(), "左侧参考接口前缀：%s", left_reference_prefix_.c_str());

        RCLCPP_INFO(get_node()->get_logger(), "右侧参考接口前缀：%s", right_reference_prefix_.c_str());

        RCLCPP_INFO(get_node()->get_logger(), "踏板事件话题：%s", pedal_key_event_topic_.c_str());

        RCLCPP_INFO(get_node()->get_logger(), "遥操作指令话题：%s", teleop_command_topic_.c_str());

    } catch (const std::exception &e) {
        RCLCPP_ERROR(get_node()->get_logger(), "TeleopCommandRouter 配置失败：%s", e.what());

        pedal_subscription_.reset();
        teleop_command_publisher_.reset();

        return controller_interface::CallbackReturn::ERROR;
    }

    return controller_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
// 激活函数
// =============================================================================

controller_interface::CallbackReturn
TeleopCommandRouter::on_activate(const rclcpp_lifecycle::State & /*previous_state*/) {

    // 检查上游参考接口数量。
    if (command_interfaces_.size() != INPUT_DATA_SIZE) {
        RCLCPP_ERROR(get_node()->get_logger(), "参考接口数量错误：期望 %zu 个，实际获得 %zu 个。", INPUT_DATA_SIZE,
                     command_interfaces_.size());

        return controller_interface::CallbackReturn::ERROR;
    }

    // 检查实时发布器是否已经创建。
    if (!teleop_command_publisher_) {
        RCLCPP_ERROR(get_node()->get_logger(), "实时发布器尚未初始化。");

        return controller_interface::CallbackReturn::ERROR;
    }

    // 激活时清空所有目标数据。
    // 不允许在没有新的踏板事件时直接执行数据映射。
    reset_destination_data();

    // 获取当前最新踏板事件状态。
    const std::uint64_t event_state = pedal_event_state_.load(std::memory_order_acquire);

    // 记录激活时的事件序号，避免重复处理激活之前的事件。
    last_processed_event_count_ = static_cast<std::uint32_t>(event_state >> 32U);

    // 保留最新按键值。
    current_pedal_key_ = static_cast<std::int32_t>(static_cast<std::uint32_t>(event_state));

    // 激活后重新统计 epoch。
    epoch_ = 0;

    RCLCPP_INFO(get_node()->get_logger(), "TeleopCommandRouter 已激活。");

    RCLCPP_INFO(get_node()->get_logger(), "等待新的踏板事件，目标数据初始化为 NaN。");

    return controller_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
// 停用函数
// =============================================================================

controller_interface::CallbackReturn
TeleopCommandRouter::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {

    // 停用时清空所有目标缓存。
    reset_destination_data();

    // 尝试发布一帧 NaN 数据，通知下游目标数据已经失效。
    // 如果发布线程当前占用消息锁，则跳过本次发布。
    publish_teleop_command();

    RCLCPP_INFO(get_node()->get_logger(), "TeleopCommandRouter 已停用，目标缓存已清空。");

    return controller_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
// 清理函数
// =============================================================================

controller_interface::CallbackReturn
TeleopCommandRouter::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/) {

    // 释放 ROS 2 通信资源。
    pedal_subscription_.reset();
    teleop_command_publisher_.reset();

    // 清理输入和输出缓存。
    master_data_.fill(INVALID_VALUE);

    reset_destination_data();

    // 清理踏板事件状态。
    pedal_event_state_.store(0, std::memory_order_relaxed);

    last_processed_event_count_ = 0;
    current_pedal_key_ = 0;
    epoch_ = 0;

    RCLCPP_INFO(get_node()->get_logger(), "TeleopCommandRouter 资源清理完成。");

    return controller_interface::CallbackReturn::SUCCESS;
}

// =============================================================================
// 接口配置函数
// =============================================================================

controller_interface::InterfaceConfiguration TeleopCommandRouter::command_interface_configuration() const {

    controller_interface::InterfaceConfiguration config;

    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    // -------------------------------------------------------------------------
    // 左侧 Omega 7 参考接口
    // -------------------------------------------------------------------------

    const std::array<std::string, MASTER_DATA_SIZE> left_interfaces = {
        "omega_7_left_x/position",      "omega_7_left_y/position",     "omega_7_left_z/position",
        "omega_7_left_roll/position",   "omega_7_left_pitch/position", "omega_7_left_yaw/position",
        "omega_7_left_gripper/position"};

    // -------------------------------------------------------------------------
    // 右侧 Omega 7 参考接口
    // -------------------------------------------------------------------------

    const std::array<std::string, MASTER_DATA_SIZE> right_interfaces = {
        "omega_7_right_x/position",      "omega_7_right_y/position",     "omega_7_right_z/position",
        "omega_7_right_roll/position",   "omega_7_right_pitch/position", "omega_7_right_yaw/position",
        "omega_7_right_gripper/position"};

    // -------------------------------------------------------------------------
    // 按照左侧、右侧的顺序请求参考接口
    // -------------------------------------------------------------------------

    // 最终 command_interfaces_ 中的排列顺序：
    //
    // [0 - 6]   左侧主手
    // [7 - 13]  右侧主手

    for (const auto &interface_name : left_interfaces) {
        config.names.push_back(left_reference_prefix_ + "/" + interface_name);
    }

    for (const auto &interface_name : right_interfaces) {
        config.names.push_back(right_reference_prefix_ + "/" + interface_name);
    }

    return config;
}

controller_interface::InterfaceConfiguration TeleopCommandRouter::state_interface_configuration() const {

    // 本控制器不直接读取硬件状态接口。
    controller_interface::InterfaceConfiguration config;

    config.type = controller_interface::interface_configuration_type::NONE;

    return config;
}

// =============================================================================
// 踏板事件处理函数
// =============================================================================

void TeleopCommandRouter::pedal_event_callback(const std_msgs::msg::Int32::SharedPtr msg) {

    if (!msg) {
        return;
    }

    // 将事件序号和最新按键值打包到一个 uint64_t 中。
    //
    // 高 32 位：事件序号
    // 低 32 位：按键值
    //
    // 通过 CAS 保证两项信息作为一个整体更新。

    std::uint64_t previous_state = pedal_event_state_.load(std::memory_order_relaxed);

    while (true) {

        const std::uint32_t previous_count = static_cast<std::uint32_t>(previous_state >> 32U);

        const std::uint32_t next_count = previous_count + 1U;

        const std::uint32_t next_key = static_cast<std::uint32_t>(msg->data);

        const std::uint64_t next_state =
            (static_cast<std::uint64_t>(next_count) << 32U) | static_cast<std::uint64_t>(next_key);

        if (pedal_event_state_.compare_exchange_weak(previous_state, next_state, std::memory_order_release,
                                                     std::memory_order_relaxed)) {

            break;
        }
    }
}

// =============================================================================
// 数据读取函数
// =============================================================================

void TeleopCommandRouter::read_master_data() {

    // 默认将全部输入数据设置为 NaN。
    master_data_.fill(INVALID_VALUE);

    // 按照固定顺序读取左右 Omega 7 的 14 个参考接口。
    for (std::size_t i = 0; i < INPUT_DATA_SIZE; ++i) {

        const auto value = command_interfaces_[i].get_optional();

        // 只接受存在且为有限数值的输入。
        if (value.has_value() && std::isfinite(value.value())) {

            master_data_[i] = value.value();
        }
    }
}

// =============================================================================
// 数据映射函数
// =============================================================================

void TeleopCommandRouter::update_mapping() {

    // 根据当前有效踏板按键执行对应的数据映射。
    //
    // 当前映射会在每个 update() 周期持续执行。
    // 直到收到新的踏板事件，才会切换映射关系。
    //
    // 映射关系可以根据实际遥操作需求自由修改。

    switch (current_pedal_key_) {

    case 1: {

        copy_source_to_destination(LEFT_INPUT_OFFSET, PSM1_OFFSET);

        copy_source_to_destination(RIGHT_INPUT_OFFSET, PSM2_OFFSET);

        break;
    }

    case 2: {

        copy_source_to_destination(LEFT_INPUT_OFFSET, PSM2_OFFSET);

        copy_source_to_destination(RIGHT_INPUT_OFFSET, PSM3_OFFSET);

        break;
    }

    case 3: {

        copy_source_to_destination(LEFT_INPUT_OFFSET, PSM3_OFFSET);

        copy_source_to_destination(RIGHT_INPUT_OFFSET, ECM1_OFFSET);

        break;
    }

    case 4: {

        // 在这里自行指定按键 4 的映射关系。

        break;
    }

    case 5: {

        // 在这里自行指定按键 5 的映射关系。

        break;
    }

    case 6: {

        // 在这里自行指定按键 6 的映射关系。

        break;
    }

    default: {

        // 未定义的按键不执行任何映射。
        break;
    }
    }
}

// =============================================================================
// 数据复制函数
// =============================================================================

void TeleopCommandRouter::copy_source_to_destination(std::size_t source_offset, std::size_t destination_offset) {

    // -------------------------------------------------------------------------
    // 1. 检查源数据索引范围
    // -------------------------------------------------------------------------

    if (source_offset > INPUT_DATA_SIZE || MASTER_DATA_SIZE > INPUT_DATA_SIZE - source_offset) {

        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000, "源数据映射索引超出缓存范围。");

        return;
    }

    // -------------------------------------------------------------------------
    // 2. 检查目标数据索引范围
    // -------------------------------------------------------------------------

    if (destination_offset > OUTPUT_DATA_SIZE || MASTER_DATA_SIZE > OUTPUT_DATA_SIZE - destination_offset) {

        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                              "目标数据映射索引超出缓存范围。");

        return;
    }

    // -------------------------------------------------------------------------
    // 3. 完整复制七维数据
    // -------------------------------------------------------------------------

    // 固定数据顺序：
    //
    // [x, y, z, roll, pitch, yaw, gripper]
    //
    // 不进行数值过滤。
    //
    // 如果源数据为 NaN，则目标数据也更新为 NaN。
    // 如果源数据为有限数值，则目标数据更新为对应数值。

    std::copy_n(master_data_.begin() + source_offset, MASTER_DATA_SIZE, destination_data_.begin() + destination_offset);
}

// =============================================================================
// 数据发布函数
// =============================================================================

void TeleopCommandRouter::publish_teleop_command() {

    if (!teleop_command_publisher_) {
        return;
    }

    // 尝试获取实时发布器的消息锁。
    //
    // 如果发布线程当前正在处理上一帧消息，
    // 则直接跳过本次发布，不阻塞控制器更新线程。

    if (!teleop_command_publisher_->trylock()) {
        return;
    }

    auto &message = teleop_command_publisher_->msg_;

    // 将四个目标设备的数据写入消息缓存。
    //
    // 消息数组已经在 on_configure() 中完成内存分配，
    // 此处不调整数组大小。

    for (std::size_t i = 0; i < OUTPUT_DATA_SIZE; ++i) {

        message.data[i] = destination_data_[i];
    }

    // 最后一个元素保存踏板事件累计计数。
    message.data[EPOCH_INDEX] = static_cast<double>(epoch_);

    // 将消息交给实时发布器的后台发布线程。
    teleop_command_publisher_->unlockAndPublish();
}

// =============================================================================
// 目标缓存初始化函数
// =============================================================================

void TeleopCommandRouter::reset_destination_data() {

    // 将所有目标设备的数据初始化为 NaN。
    destination_data_.fill(INVALID_VALUE);
}

// =============================================================================
// 控制器周期更新函数
// =============================================================================

controller_interface::return_type TeleopCommandRouter::update(const rclcpp::Time & /*time*/,
                                                              const rclcpp::Duration & /*period*/) {

    // =========================================================================
    // 1. 获取最新踏板事件状态
    // =========================================================================

    const std::uint64_t event_state = pedal_event_state_.load(std::memory_order_acquire);

    // 提取当前事件序号。
    const std::uint32_t current_event_count = static_cast<std::uint32_t>(event_state >> 32U);

    // 提取最近一次踏板按键。
    const std::int32_t latest_key = static_cast<std::int32_t>(static_cast<std::uint32_t>(event_state));

    // =========================================================================
    // 2. 更新踏板事件计数及当前有效按键
    // =========================================================================

    // 使用无符号差值处理 uint32_t 事件序号回绕。
    //
    // 如果多个事件在两个 update() 周期之间到达，
    // epoch 一次性累计对应的事件数量。
    //
    // current_pedal_key_ 只保存最新一次事件对应的按键。

    const std::uint32_t new_event_count = current_event_count - last_processed_event_count_;

    if (new_event_count > 0U) {

        epoch_ += static_cast<std::uint64_t>(new_event_count);

        last_processed_event_count_ = current_event_count;

        current_pedal_key_ = latest_key;
    }

    // =========================================================================
    // 3. 读取左右 Omega 7 主手数据
    // =========================================================================

    read_master_data();

    // =========================================================================
    // 4. 根据当前踏板按键执行数据映射
    // =========================================================================

    // 如果尚未收到新的踏板事件，
    // 当前按键为 0，不执行任何数据映射。
    //
    // 已经映射过的目标缓存不会因为当前按键没有对应映射，
    // 而被自动清空。

    update_mapping();

    // =========================================================================
    // 5. 发布完整遥操作指令
    // =========================================================================

    publish_teleop_command();

    return controller_interface::return_type::OK;
}

} // namespace leonardo_controllers

// =============================================================================
// Pluginlib 插件导出
// =============================================================================

PLUGINLIB_EXPORT_CLASS(leonardo_controllers::TeleopCommandRouter, controller_interface::ControllerInterface)
