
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
 * @brief Omega 7 主手末端状态转发控制器的公共基类。
 *
 * 从硬件状态接口读取末端7个状态数据，按照配置的外部刚体变换
 * 转换末端位姿，并将结果写入控制器引用接口。
 *
 * joints 参数必须按照以下顺序配置：
 *
 *   [0] x        末端 X 位置
 *   [1] y        末端 Y 位置
 *   [2] z        末端 Z 位置
 *   [3] roll     末端 Roll 角
 *   [4] pitch    末端 Pitch 角
 *   [5] yaw      末端 Yaw 角
 *   [6] gripper  夹爪角度
 *
 * 注意：
 * 这里的七个数据不是 Omega 7 的七个物理关节角度，
 * 而是硬件接口提供的末端位置、姿态和夹爪状态。
 *
 * transform_translation 表示外部平移，顺序为 [x, y, z]。
 *
 * transform_rotation 表示外部旋转：
 *   - 空数组：使用单位旋转；
 *   - 三个元素：[a, b, c]，严格沿用原版旋转定义：
 *
 *       R = Rz(a) * Ry(b) * Rx(c)
 *
 *   - 四个元素：[qx, qy, qz, qw]，使用四元数表示。
 *
 * 外部变换作用于原始末端位姿的左侧：
 *
 *   T_out = T_transform * T_source
 *
 * 导出的引用接口：
 *
 *   ee/x
 *   ee/y
 *   ee/z
 *   ee/qw
 *   ee/qx
 *   ee/qy
 *   ee/qz
 *   ee/roll
 *   ee/pitch
 *   ee/yaw
 *   ee/gripper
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
     * 声明配置参数，并一次性分配引用接口存储空间。
     */
    controller_interface::CallbackReturn on_init() override;

    /**
     * @brief 配置控制器。
     *
     * 读取关节名称和坐标变换参数，检查参数有效性。
     */
    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;

    /**
     * @brief 配置硬件命令接口。
     *
     * 本控制器只读取硬件状态，不申请硬件命令接口。
     */
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    /**
     * @brief 配置硬件状态接口。
     *
     * 根据 joints 参数申请七个 position 状态接口。
     */
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    /**
     * @brief 激活控制器并绑定硬件状态接口。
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
     * 所有接口指向 reference_interfaces_ 中的固定内存地址。
     */
    std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_reference_interfaces_list() override;

    /**
     * @brief 更新订阅者输入。
     *
     * 本控制器没有订阅者输入。
     */
    controller_interface::return_type update_reference_from_subscribers(const rclcpp::Time &time,
                                                                        const rclcpp::Duration &period) override;

    /**
     * @brief 读取硬件状态、执行坐标变换并更新引用接口。
     */
    controller_interface::return_type update_and_write_commands(const rclcpp::Time &time,
                                                                const rclcpp::Duration &period) override;

  private:
    /**
     * @brief 末端引用接口索引。
     *
     * 必须与 reference_interfaces_ 的元素顺序一致。
     */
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

    /// Omega 7 末端状态数据数量。
    static constexpr std::size_t JOINT_COUNT = 7U;

    /// 表示无效状态接口下标。
    static constexpr std::size_t INVALID_INDEX = std::numeric_limits<std::size_t>::max();

    /// 无效浮点数，用于表示当前数据不可用。
    static constexpr double QNAN = std::numeric_limits<double>::quiet_NaN();

    /**
     * @brief 根据参数构造外部刚体变换。
     *
     * 平移顺序：[x, y, z]。
     *
     * 旋转支持：
     *   - 空数组：单位旋转；
     *   - 三元素：[a, b, c]，使用原版 Rz(a)*Ry(b)*Rx(c)；
     *   - 四元素：[qx, qy, qz, qw]。
     *
     * @return true 表示参数有效且变换构造成功。
     */
    bool configure_transform();

    /**
     * @brief 查找并缓存七个 position 状态接口的下标。
     *
     * @return true 表示所有状态接口绑定成功。
     */
    bool bind_state_indices();

    /**
     * @brief 根据 joints 下标读取 position 状态。
     *
     * @param joint_index joints 参数中的数据下标。
     *
     * @return 有效状态值；读取失败时返回 NaN。
     */
    double read_joint_position(std::size_t joint_index) const;

  private:
    /// 主手侧名称。
    std::string side_;

    /// 控制器日志对象。
    rclcpp::Logger logger_;

    /**
     * @brief 七个硬件状态接口的名称。
     *
     * 顺序必须与 Omega 7 硬件接口导出的七个 position 数据一致。
     */
    std::vector<std::string> joints_name_;

    /**
     * @brief 从原始末端坐标系到目标坐标系的刚体变换。
     *
     * 默认初始化为单位变换。
     */
    Eigen::Isometry3d transform_{Eigen::Isometry3d::Identity()};

    /**
     * @brief 末端引用接口的数据存储。
     *
     * 共 11 个元素。
     *
     * 导出接口会保存这些元素的地址，因此初始化分配后
     * 不允许 resize() 或 clear()。
     */
    std::vector<double> reference_interfaces_;

    /**
     * @brief 硬件状态接口下标缓存。
     *
     * 在 on_activate() 阶段完成绑定，
     * 控制周期内通过缓存下标读取数据。
     */
    std::vector<std::size_t> state_index_;
};

} // namespace mtm_controllers
