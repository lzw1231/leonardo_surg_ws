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
 * @brief PSM 系列遥操作控制器公共基类。
 *
 * PSM1、PSM2、PSM3 共用 Topic 数据接收、实时缓存
 * 以及命令接口写入逻辑。
 *
 * 派生类仅指定：
 * 1. 设备名称；
 * 2. Topic 中的数据起始索引；
 * 3. 对应的 GPIO 硬件组件名称。
 *
 * 控制器不读取硬件状态，不计算位置偏移量，
 * 不执行 epoch 判断或防跳变补偿。
 *
 * 收到有效消息后，直接将对应的七维数据写入
 * command interfaces。
 */
class PSMBaseController : public controller_interface::ControllerInterface {
  public:
    static constexpr std::size_t DATA_SIZE = 7U;
    static constexpr std::size_t MESSAGE_DATA_SIZE = 29U;

    using CallbackReturn = controller_interface::CallbackReturn;

    PSMBaseController(std::string device_name, std::size_t message_offset, std::string hardware_component_name);

    ~PSMBaseController() override = default;

    CallbackReturn on_init() override;

    CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;

    CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

    CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

    CallbackReturn on_cleanup(const rclcpp_lifecycle::State &previous_state) override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::return_type update(const rclcpp::Time &time, const rclcpp::Duration &period) override;

  protected:
    static constexpr double INVALID_VALUE = std::numeric_limits<double>::quiet_NaN();

  private:
    /**
     * @brief Topic 接收数据快照。
     */
    struct TopicSnapshot {
        std::array<double, DATA_SIZE> command_data{};
        bool received{false};
    };

    void topic_callback(const std_msgs::msg::Float64MultiArray::ConstSharedPtr msg);

    void write_nan_commands();

    std::string device_name_;
    std::size_t message_offset_;
    std::string hardware_component_name_;

    std::string teleop_command_topic_{"/leonardo/teleop/teleop_command"};

    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr teleop_command_subscription_;

    realtime_tools::RealtimeBuffer<TopicSnapshot> topic_buffer_;
};

} // namespace leonardo_controllers
