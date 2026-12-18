#pragma once

#include "mtm_hardware/common/visibility_control.hpp"
#include <cstddef>
#include <fd_vendor/fd_sdk.hpp>
#include <hardware_interface/system_interface.hpp>
#include <limits>
#include <rclcpp/logger.hpp>
#include <string>
#include <vector>

namespace mtm_hardware_interface {

/**
 * @brief Force Dimension 硬件接口公共基类。
 *
 * 负责 ROS 2 ros2_control 生命周期、DHD/DRD 设备资源管理、
 * 状态/命令接口导出，以及 Omega 7 通用读写逻辑。
 *
 * 左右设备目前使用相同的 DHD 数据接口，因此 read()/write()
 * 在基类中实现。左右派生类保留为独立 pluginlib 插件。
 */
class MTM_HARDWARE_PUBLIC FDBaseHardwareInterface : public hardware_interface::SystemInterface {
  public:
    RCLCPP_SHARED_PTR_DEFINITIONS(FDBaseHardwareInterface);

    ~FDBaseHardwareInterface() override;

    hardware_interface::CallbackReturn
    on_init(const hardware_interface::HardwareComponentInterfaceParams &params) override;

    hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;

    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

    std::vector<hardware_interface::StateInterface::ConstSharedPtr> on_export_state_interfaces() override;

    std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_command_interfaces() override;

    hardware_interface::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override;

    hardware_interface::return_type write(const rclcpp::Time &time, const rclcpp::Duration &period) override;

  protected:
    /**
     * @brief 构造指定侧设备的公共硬件接口。
     * @param side 设备侧标识，仅允许由派生插件传入 "left" 或 "right"。
     *
     * 通过构造函数注入设备身份，使基类日志在初始化、运行及故障处理阶段
     * 始终使用对应设备的 logger，避免左右设备故障信息混淆。
     */
    explicit FDBaseHardwareInterface(const std::string &side);

    bool connectToDevice();
    bool disconnectFromDevice();

    bool readDeviceState();
    bool writeDeviceCommand();

    // Omega 7: xyz + rpy + gripper。
    std::vector<double> hw_commands_effort_;
    std::vector<double> hw_states_position_;
    std::vector<double> hw_states_velocity_;
    std::vector<double> hw_states_effort_;

    // 6x6 对称惯性矩阵的上三角扁平化存储。
    std::vector<double> hw_states_inertia_;

    // interface_id_ 是 DHD/DRD SDK 使用的设备 ID，不是 ROS 参数索引。
    char interface_id_{-1};
    int interface_sn_{-1};

    std::string inertia_interface_name_{"fd_inertia"};
    double effector_mass_{-1.0};

    // 资源状态分别记录，避免初始化中途失败时漏关设备。
    bool isConnected_{false};
    bool isDrdOpen_{false};

    static constexpr std::size_t EXPECTED_DOF = 7U;
    static constexpr std::size_t INERTIA_MATRIX_FLATTEN_SIZE = 21U;
    static constexpr double BUF_INIT_NAN = std::numeric_limits<double>::quiet_NaN();
    static constexpr double DEFAULT_MAX_FORCE = 12.0; // N，限制平移力合力模长

    std::vector<hardware_interface::StateInterface::SharedPtr> state_if_storage_;
    std::vector<hardware_interface::CommandInterface::SharedPtr> command_storage_;

    // 设备侧标识及其专属 ROS 日志器；二者在构造阶段确定，运行期间保持不变。
    std::string side_;
    rclcpp::Logger logger_;

  private:
    /**
     * @brief 计算 6x6 对称惯性矩阵上三角元素的一维存储索引。
     *
     * 按行优先顺序存储 (0,0)、(0,1) 至 (0,5)、(1,1) 至 (5,5)，
     * 共 21 个元素。调用前必须保证 row <= col，且 row、col 均小于 6。
     *
     * @param row 矩阵行索引。
     * @param col 矩阵列索引。
     * @return 对应元素在一维数组中的索引。
     */
    static constexpr std::size_t inertiaMatrixUpperTriangleIndex(const std::size_t row,
                                                                 const std::size_t col) noexcept {
        return row * 6U - (row * (row - 1U)) / 2U + (col - row);
    }

    bool validateJointInterfaces(const hardware_interface::ComponentInfo &joint);
    bool parseHardwareParameters();
    bool validateAndClampCommand();
};

} // namespace mtm_hardware_interface