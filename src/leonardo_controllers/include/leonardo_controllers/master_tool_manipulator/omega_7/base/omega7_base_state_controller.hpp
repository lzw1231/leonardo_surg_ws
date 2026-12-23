#pragma once

#include "leonardo_controllers/visibility_control.hpp"
#include <array>
#include <controller_interface/chainable_controller_interface.hpp>
#include <cstddef>
#include <hardware_interface/handle.hpp>
#include <limits>
#include <string>
#include <vector>

namespace leonardo_controllers {

/**
 * @brief Omega 7 主手位置状态转发控制器公共基类。
 *
 * 负责读取 Omega 7 硬件接口提供的七个 position 状态，
 * 并通过引用接口向下游控制器转发。
 *
 * 状态顺序固定为：
 * [x, y, z, roll, pitch, yaw, gripper]。
 *
 * 本控制器不执行坐标变换、姿态计算或硬件命令写入。
 */
class LEONARDO_CONTROLLERS_PUBLIC Omega7BaseStateController
    : public controller_interface::ChainableControllerInterface {
  public:
    /**
     * @brief 构造函数。
     * @param side 设备侧别，仅允许 "left" 或 "right"。
     */
    explicit Omega7BaseStateController(const std::string &side);

    ~Omega7BaseStateController() override = default;

    controller_interface::CallbackReturn on_init() override;

    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &previous_state) override;

  protected:
    /**
     * @brief 导出控制器引用接口。
     *
     * ROS 2 Jazzy 要求返回 CommandInterface 对象集合。
     * 每个接口的数据指针指向基类 reference_interfaces_
     * 中对应元素的存储地址。
     */
    std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

    controller_interface::return_type update_reference_from_subscribers(const rclcpp::Time &time,
                                                                        const rclcpp::Duration &period) override;

    controller_interface::return_type update_and_write_commands(const rclcpp::Time &time,
                                                                const rclcpp::Duration &period) override;

  private:
    static constexpr std::size_t JOINT_COUNT = 7U;

    static constexpr std::size_t INVALID_INDEX = std::numeric_limits<std::size_t>::max();

    static constexpr double QNAN = std::numeric_limits<double>::quiet_NaN();

    /**
     * @brief 查找并缓存七个 position 状态接口的索引。
     * @return 全部接口绑定成功时返回 true。
     */
    bool bind_state_indices();

    /**
     * @brief 读取指定关节的位置状态。
     * @param joint_index 关节在固定顺序中的索引。
     * @return 读取到的位置值；索引无效或数据不可用时返回 NaN。
     */
    double read_joint_position(std::size_t joint_index) const;

    // 设备侧别。
    std::string side_;

    // 控制器日志对象。
    rclcpp::Logger logger_;

    // 固定顺序：[x, y, z, roll, pitch, yaw, gripper]。
    std::array<std::string, JOINT_COUNT> joint_names_{};

    // 对应状态接口在 state_interfaces_ 中的索引。
    std::array<std::size_t, JOINT_COUNT> state_indices_{};

    /*
     * 注意：
     * reference_interfaces_ 使用 ChainableControllerInterface
     * 基类提供的内部存储，不在派生类中重复声明。
     *
     * 该存储在 on_init() 中初始化为 JOINT_COUNT 个元素，
     * 并用于保存七个导出引用接口的数据。
     */
};

} // namespace leonardo_controllers