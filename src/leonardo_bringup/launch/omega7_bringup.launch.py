import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.events import Shutdown

from launch.substitutions import Command

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # ================================================================
    # 1. 路径配置
    # ================================================================

    share_desc = get_package_share_directory("leonardo_description")
    share_bringup = get_package_share_directory("leonardo_bringup")

    xacro_file = os.path.join(
        share_desc,
        "master_tool_manipulator",
        "omega_7",
        "urdf",
        "omega_7.urdf.xacro",
    )

    rviz_config_file = os.path.join(
        share_bringup,
        "rviz",
        "view_omega_7.rviz",
    )

    controller_config_file = os.path.join(
        share_bringup,
        "config",
        "omega7_controllers.yaml",
    )

    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", xacro_file]),
            value_type=str,
        )
    }

    # ================================================================
    # 2. 脚踏板节点
    # ================================================================

    foot_pedal_node = Node(
        package="leonardo_input_devices",
        executable="foot_pedal_node",
        namespace="leonardo",
        name="foot_pedal_node",
        output="screen",
    )

    # 等待脚踏板发布 Ready = true。
    #
    # 脚踏板 Ready Publisher 使用 Reliable + Transient Local QoS，
    # 因此即使订阅者晚于发布者启动，也能收到已经发布的状态。
    pedal_ready_waiter = ExecuteProcess(
        cmd=[
            "ros2",
            "topic",
            "echo",
            "--once",
            "--qos-reliability",
            "reliable",
            "--qos-durability",
            "transient_local",
            "/leonardo/foot_pedal/ready",
        ],
        output="screen",
    )

    # 脚踏板进程退出时，终止整个 Launch。
    #
    # 包括：
    # 1. USB 设备初始化失败；
    # 2. USB 设备运行过程中断开；
    # 3. 脚踏板节点意外退出。
    on_pedal_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=foot_pedal_node,
            on_exit=[
                LogInfo(
                    msg="[FATAL] Foot pedal node exited. "
                    "Shutting down Leonardo."
                ),
                EmitEvent(
                    event=Shutdown(
                        reason="Foot pedal initialization or runtime failure."
                    )
                ),
            ],
        )
    )

    # ================================================================
    # 3. Robot State Publisher
    # ================================================================

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    # ================================================================
    # 4. RViz2
    # ================================================================

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config_file],
        output="screen",
    )

    # ================================================================
    # 5. Controller Manager
    # ================================================================

    controller_manager_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            robot_description,
            controller_config_file,
        ],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        output="screen",
    )

    # ================================================================
    # 6. 控制器加载
    # ================================================================

    # 6.1 加载 Joint State Broadcaster
    joint_state_broadcaster_spawner = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "controller_manager",
            "spawner",
            "joint_state_broadcaster",
            "--inactive",
        ],
        output="screen",
    )

    # 6.2 加载左侧 Omega 7 状态控制器
    omega_7_left_controller_spawner = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "controller_manager",
            "spawner",
            "omega_7_left_state_controller",
            "--inactive",
        ],
        output="screen",
    )

    # 6.3 加载右侧 Omega 7 状态控制器
    omega_7_right_controller_spawner = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "controller_manager",
            "spawner",
            "omega_7_right_state_controller",
            "--inactive",
        ],
        output="screen",
    )

    # 6.4 统一激活三个控制器
    activate_controllers = ExecuteProcess(
        cmd=[
            "ros2",
            "control",
            "switch_controllers",
            "--activate",
            "joint_state_broadcaster",
            "omega_7_left_state_controller",
            "omega_7_right_state_controller",
            "--strict",
        ],
        output="screen",
    )

    # ================================================================
    # 7. 控制器启动顺序
    # ================================================================

    # Controller Manager 启动后，加载 Joint State Broadcaster。
    on_controller_manager_started = RegisterEventHandler(
        OnProcessStart(
            target_action=controller_manager_node,
            on_start=[
                joint_state_broadcaster_spawner,
            ],
        )
    )

    # Joint State Broadcaster 加载完成后，加载左侧控制器。
    on_joint_state_broadcaster_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[
                omega_7_left_controller_spawner,
            ],
        )
    )

    # 左侧控制器加载完成后，加载右侧控制器。
    on_left_controller_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=omega_7_left_controller_spawner,
            on_exit=[
                omega_7_right_controller_spawner,
            ],
        )
    )

    # 右侧控制器加载完成后，统一激活。
    on_right_controller_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=omega_7_right_controller_spawner,
            on_exit=[
                activate_controllers,
            ],
        )
    )

    # ================================================================
    # 8. 脚踏板 Ready 后启动机器人系统
    # ================================================================

    on_pedal_ready = RegisterEventHandler(
        OnProcessExit(
            target_action=pedal_ready_waiter,
            on_exit=[
                LogInfo(
                    msg="[INFO] Foot pedal is ready. Starting Omega 7 system."
                ),
                # 先注册事件处理器，再启动对应进程。
                on_controller_manager_started,
                on_joint_state_broadcaster_exit,
                on_left_controller_exit,
                on_right_controller_exit,
                # 启动机器人系统。
                robot_state_publisher_node,
                rviz_node,
                controller_manager_node,
            ],
        )
    )

    # ================================================================
    # 9. Launch Description
    # ================================================================

    return LaunchDescription(
        [
            # 第一阶段：启动脚踏板。
            foot_pedal_node,
            # 监控脚踏板进程。
            on_pedal_exit,
            # 等待脚踏板 Ready。
            pedal_ready_waiter,
            # Ready 后启动 Omega 7 系统。
            on_pedal_ready,
        ]
    )
