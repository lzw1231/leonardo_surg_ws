#pragma once

#include "mtm_controllers/common/visibility_control.hpp"
#include <Eigen/Geometry>
#include <controller_interface/chainable_controller_interface.hpp>
#include <cstddef>
#include <hardware_interface/handle.hpp>
#include <limits>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

namespace mtm_controllers {

/**
 * @brief 主手末端状态转发控制器的公共基类。
 *
 * 本控制器从硬件状态接口读取七个关节状态，应用可选的末端坐标变换，
 * 并将转换后的末端状态写入引用接口。
 *
 * joints 参数顺序固定为：
 *
 *   [0] x
 *   [1] y
 *   [2] z
 *   [3] roll
 *   [4] pitch
 *   [5] yaw
 *   [6] gripper
 *
 * transform_translation 和 transform_rotation 分别表示平移与旋转外参。
 * 两者默认均为零向量，对应单位变换；未配置时不改变原始位姿。
 *
 * 导出的引用接口为 ee/x、ee/y、ee/z、ee/qw、ee/qx、ee/qy、ee/qz、
 * ee/roll、ee/pitch、ee/yaw 和 ee/gripper。
 */
class MTM_CONTROLLERS_PUBLIC FDBaseEeController : public controller_interface::ChainableControllerInterface {
  public:
    /**
     * @brief 构造末端状态控制器。
     *
     * @param side 主手侧名称，例如 left 或 right。
     */
    explicit FDBaseEeController(const std::string &side);

    /**
     * @brief 初始化控制器。
     *
     * 声明关节名称和坐标变换参数，并分配引用接口存储空间。
     */
    controller_interface::CallbackReturn on_init() override;

    /**
     * @brief 配置控制器。
     */
    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;

    /**
     * @brief 配置命令接口。
     *
     * 本控制器不直接申请硬件命令接口。
     */
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    /**
     * @brief 配置状态接口。
     *
     * 根据 joints 参数申请对应的 position 状态接口。
     */
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    /**
     * @brief 激活控制器并绑定状态接口。
     */
    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

    /**
     * @brief 停用控制器。
     */
    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

    /**
     * @brief 清理控制器配置。
     */
    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &previous_state) override;

  protected:
    /**
     * @brief 导出末端引用接口。
     *
     * 导出的接口指向 reference_interfaces_ 中的固定内存。
     */
    std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_reference_interfaces_list() override;

    /**
     * @brief 更新订阅者输入。
     *
     * 本控制器没有订阅者输入，因此不执行任何操作。
     */
    controller_interface::return_type update_reference_from_subscribers(const rclcpp::Time &time,
                                                                        const rclcpp::Duration &period) override;

    /**
     * @brief 读取硬件状态、应用坐标变换并更新末端引用接口。
     */
    controller_interface::return_type update_and_write_commands(const rclcpp::Time &time,
                                                                const rclcpp::Duration &period) override;

  private:
    enum RefIndex : std::size_t {
        EE_X = 0,
        EE_Y,
        EE_Z,
        EE_QW,
        EE_QX,
        EE_QY,
        EE_QZ,
        EE_ROLL,
        EE_PITCH,
        EE_YAW,
        EE_GRIPPER,
        REF_SIZE
    };

    /// joints 参数要求的关节数量。
    static constexpr std::size_t JOINT_COUNT = 7;

    /// 表示无效状态接口下标。
    static constexpr std::size_t INVALID_INDEX = std::numeric_limits<std::size_t>::max();

    /// 无效浮点数，用于表示当前数据不可用。
    static constexpr double QNAN = std::numeric_limits<double>::quiet_NaN();

    /**
     * @brief 根据参数构造末端坐标变换。
     *
     * 平移顺序为 [x, y, z]；旋转顺序为 [roll, pitch, yaw]，单位为弧度。
     * 旋转采用 Rx * Ry * Rz 的组合顺序。
     *
     * @return true 表示参数有效且变换构造成功。
     */
    bool configure_transform();

    /**
     * @brief 查找并缓存状态接口下标。
     *
     * @return true 表示所有状态接口绑定成功。
     */
    bool bind_state_indices();

    /**
     * @brief 根据关节下标读取 position 状态。
     *
     * @param joint_index joints 参数中的关节下标。
     * @return 有效状态值；读取失败时返回 NaN。
     */
    double read_joint_position(std::size_t joint_index) const;

  private:
    /// 主手侧名称。
    std::string side_;

    /// 控制器日志对象。
    rclcpp::Logger logger_;

    /// 按固定顺序保存七个关节名称。
    std::vector<std::string> joints_name_;

    /**
     * @brief 从硬件原始末端坐标系到控制器输出坐标系的刚体变换。
     *
     * 默认初始化为单位变换，保证未配置外参时保持原始位姿。
     */
    Eigen::Isometry3d transform_{Eigen::Isometry3d::Identity()};

    /**
     * @brief 末端引用接口数据存储。
     *
     * 该数组地址会被导出接口保存，因此导出接口之后不得 resize
     * 或 clear，避免指针失效。
     */
    std::vector<double> reference_interfaces_;

    /**
     * @brief 状态接口下标缓存。
     *
     * 激活阶段完成绑定，控制周期内通过缓存下标读取数据，
     * 避免重复搜索状态接口。
     */
    std::vector<std::size_t> state_index_;
};

} // namespace mtm_controllers