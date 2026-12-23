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
    # Ready Publisher 使用 Reliable + Transient Local QoS。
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
        remappings=[
            ("robot_description", "/leonardo/robot_description"),
        ],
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
            ("robot_description", "/leonardo/robot_description"),
        ],
        output="screen",
    )

    # ================================================================
    # 6. 控制器加载
    # ================================================================

    # 6.1 Joint State Broadcaster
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

    # 6.2 左侧 Omega 7 状态控制器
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

    # 6.3 右侧 Omega 7 状态控制器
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

    # 6.4 激活三个上游控制器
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

    # ------------------------------------------------
    # 6.5 ECM1 控制器
    # ------------------------------------------------

    ecm1_controller_spawner = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "controller_manager",
            "spawner",
            "ecm1_controller",
        ],
        output="screen",
    )

    # ------------------------------------------------
    # 6.6 PSM1 控制器
    # ------------------------------------------------

    psm1_controller_spawner = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "controller_manager",
            "spawner",
            "psm1_controller",
        ],
        output="screen",
    )

    # ------------------------------------------------
    # 6.7 PSM2 控制器
    # ------------------------------------------------

    psm2_controller_spawner = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "controller_manager",
            "spawner",
            "psm2_controller",
        ],
        output="screen",
    )

    # ------------------------------------------------
    # 6.8 PSM3 控制器
    # ------------------------------------------------

    psm3_controller_spawner = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "controller_manager",
            "spawner",
            "psm3_controller",
        ],
        output="screen",
    )

    # ------------------------------------------------
    # 6.9 Teleop Command Router
    # ------------------------------------------------

    teleop_command_router_spawner = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "controller_manager",
            "spawner",
            "teleop_command_router",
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

    # Joint State Broadcaster 加载完成后，加载左侧 Omega 7。
    on_joint_state_broadcaster_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[
                omega_7_left_controller_spawner,
            ],
        )
    )

    # 左侧 Omega 7 加载完成后，加载右侧 Omega 7。
    on_left_controller_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=omega_7_left_controller_spawner,
            on_exit=[
                omega_7_right_controller_spawner,
            ],
        )
    )

    # 右侧 Omega 7 加载完成后，激活三个上游控制器。
    on_right_controller_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=omega_7_right_controller_spawner,
            on_exit=[
                activate_controllers,
            ],
        )
    )

    # 三个上游控制器激活完成后，加载 ECM1。
    on_activate_controllers_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=activate_controllers,
            on_exit=[
                LogInfo(
                    msg="[INFO] Upstream controllers activated. "
                    "Starting ECM1Controller."
                ),
                ecm1_controller_spawner,
            ],
        )
    )

    # ECM1 加载完成后，加载 PSM1。
    on_ecm1_controller_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=ecm1_controller_spawner,
            on_exit=[
                psm1_controller_spawner,
            ],
        )
    )

    # PSM1 加载完成后，加载 PSM2。
    on_psm1_controller_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=psm1_controller_spawner,
            on_exit=[
                psm2_controller_spawner,
            ],
        )
    )

    # PSM2 加载完成后，加载 PSM3。
    on_psm2_controller_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=psm2_controller_spawner,
            on_exit=[
                psm3_controller_spawner,
            ],
        )
    )

    # PSM3 加载完成后，加载并激活 TeleopCommandRouter。
    on_psm3_controller_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=psm3_controller_spawner,
            on_exit=[
                LogInfo(
                    msg="[INFO] ECM1 and all PSM controllers loaded. "
                    "Starting TeleopCommandRouter."
                ),
                teleop_command_router_spawner,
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
                # 注册控制器启动事件处理器。
                on_controller_manager_started,
                on_joint_state_broadcaster_exit,
                on_left_controller_exit,
                on_right_controller_exit,
                on_activate_controllers_exit,
                on_ecm1_controller_exit,
                on_psm1_controller_exit,
                on_psm2_controller_exit,
                on_psm3_controller_exit,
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
