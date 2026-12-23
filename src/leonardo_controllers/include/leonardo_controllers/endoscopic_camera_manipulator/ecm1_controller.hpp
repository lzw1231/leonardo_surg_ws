#pragma once

#include <array>
#include <controller_interface/controller_interface.hpp>
#include <cstddef>
#include <limits>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <string>

namespace leonardo_controllers {

/**
 * @brief ECM1 独立遥操作控制器。
 *
 * ECM1 独立实现 Topic 数据接收、数据缓存和命令接口写入。
 * 不读取硬件状态，不执行位置补偿或防跳变处理。
 *
 * ECM1 使用独立 GPIO 组件 ecm1_teleop_data，
 * 与关节接口无对应关系。
 */
class ECM1Controller final : public controller_interface::ControllerInterface {
  public:
    static constexpr std::size_t DATA_SIZE = 7U;
    static constexpr std::size_t MESSAGE_DATA_SIZE = 29U;
    static constexpr std::size_t DATA_OFFSET = 21U;

    using CallbackReturn = controller_interface::CallbackReturn;

    CallbackReturn on_init() override;

    CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;

    CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

    CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

    CallbackReturn on_cleanup(const rclcpp_lifecycle::State &previous_state) override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::return_type update(const rclcpp::Time &time, const rclcpp::Duration &period) override;

  private:
    static constexpr double INVALID_VALUE = std::numeric_limits<double>::quiet_NaN();

    /**
     * @brief Topic 接收数据快照。
     */
    struct TopicSnapshot {
        std::array<double, DATA_SIZE> command_data{};
        bool received{false};
    };

    void topic_callback(const std_msgs::msg::Float64MultiArray::ConstSharedPtr msg);

    void write_nan_commands();

    std::string teleop_command_topic_{"/leonardo/teleop/teleop_command"};

    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr teleop_command_subscription_;

    realtime_tools::RealtimeBuffer<TopicSnapshot> topic_buffer_;
};

} // namespace leonardo_controllers
