import os
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.substitutions import Command

from launch_ros.actions import Node


def generate_launch_description():

    # ============================================================
    # 1. 获取功能包路径
    # ============================================================

    description_share = get_package_share_directory("leonardo_description")

    bringup_share = get_package_share_directory("leonardo_bringup")

    # ============================================================
    # 2. 文件路径
    # ============================================================

    xacro_file = os.path.join(
        description_share,
        "urdf",
        "leonardo.urdf.xacro",
    )

    rviz_config_file = os.path.join(
        bringup_share,
        "rviz",
        "view_omega_7.rviz",
    )

    controller_config_file = os.path.join(
        bringup_share,
        "config",
        "omega7_controllers.yaml",
    )

    # ============================================================
    # 3. Robot Description
    # ============================================================

    robot_description = {
        "robot_description": ParameterValue(
            Command(
                [
                    "xacro ",
                    xacro_file,
                ]
            ),
            value_type=str,
        )
    }

    # ============================================================
    # 4. CAN 环境检查
    # ============================================================

    can_checker = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "leonardo_can",
            "leonardo_can_node",
        ],
        output="screen",
    )

    # ============================================================
    # 5. 脚踏板节点
    # ============================================================

    foot_pedal_node = Node(
        package="leonardo_input_devices",
        executable="foot_pedal_node",
        name="foot_pedal_node",
        namespace="leonardo",
        parameters=[{"controllers_yaml_path": controller_config_file}],
        output="screen",
    )

    # 等待脚踏板发布 Ready 消息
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

    # ============================================================
    # 6. Robot State Publisher
    # ============================================================

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        namespace="leonardo",
        parameters=[
            robot_description,
        ],
        remappings=[
            (
                "robot_description",
                "/leonardo/robot_description",
            ),
        ],
        output="screen",
    )

    # ============================================================
    # 7. RViz
    # ============================================================

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        namespace="leonardo",
        arguments=[
            "-d",
            rviz_config_file,
        ],
        output="screen",
    )

    # ============================================================
    # 8. Controller Manager
    # ============================================================

    controller_manager_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        name="controller_manager",
        namespace="leonardo",
        parameters=[
            robot_description,
            controller_config_file,
        ],
        remappings=[
            (
                "robot_description",
                "/leonardo/robot_description",
            ),
        ],
        output="screen",
    )

    # ============================================================
    # 9. 控制器 Spawner
    #    全部先加载为 inactive 状态
    # ============================================================

    joint_state_broadcaster_spawner = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "controller_manager",
            "spawner",
            "joint_state_broadcaster",
            "--controller-manager",
            "/leonardo/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--inactive",
        ],
        output="screen",
    )

    omega_7_left_spawner = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "controller_manager",
            "spawner",
            "omega_7_left_state_controller",
            "--controller-manager",
            "/leonardo/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--inactive",
        ],
        output="screen",
    )

    omega_7_right_spawner = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "controller_manager",
            "spawner",
            "omega_7_right_state_controller",
            "--controller-manager",
            "/leonardo/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--inactive",
        ],
        output="screen",
    )

    # ============================================================
    # 10. 激活控制器
    # ============================================================

    activate_controllers = ExecuteProcess(
        cmd=[
            "ros2",
            "control",
            "switch_controllers",
            "--controller-manager",
            "/leonardo/controller_manager",
            "--strict",
            "--activate",
            "joint_state_broadcaster",
            "omega_7_left_state_controller",
            "omega_7_right_state_controller",
        ],
        output="screen",
    )

    # ============================================================
    # 11. 启动顺序
    # ============================================================

    # CAN 检查结束后启动脚踏板
    on_can_checker_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=can_checker,
            on_exit=lambda event, context: [
                foot_pedal_node,
            ],
        )
    )

    # 脚踏板启动后开始等待 Ready 消息
    on_foot_pedal_start = RegisterEventHandler(
        OnProcessStart(
            target_action=foot_pedal_node,
            on_start=lambda event, context: [
                pedal_ready_waiter,
            ],
        )
    )

    # 收到 Ready 消息后启动机器人描述、RViz 和 Controller Manager
    on_pedal_ready = RegisterEventHandler(
        OnProcessExit(
            target_action=pedal_ready_waiter,
            on_exit=lambda event, context: [
                robot_state_publisher,
                rviz_node,
                controller_manager_node,
            ],
        )
    )

    # Controller Manager 启动后加载 joint_state_broadcaster
    on_controller_manager_start = RegisterEventHandler(
        OnProcessStart(
            target_action=controller_manager_node,
            on_start=lambda event, context: [
                joint_state_broadcaster_spawner,
            ],
        )
    )

    # joint_state_broadcaster 加载完成后加载左侧 Omega 7
    on_joint_state_broadcaster_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=lambda event, context: [
                omega_7_left_spawner,
            ],
        )
    )

    # 左侧 Omega 7 加载完成后加载右侧 Omega 7
    on_omega_7_left_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=omega_7_left_spawner,
            on_exit=lambda event, context: [
                omega_7_right_spawner,
            ],
        )
    )

    # 右侧 Omega 7 加载完成后激活三个控制器
    on_omega_7_right_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=omega_7_right_spawner,
            on_exit=lambda event, context: [
                activate_controllers,
            ],
        )
    )

    # ============================================================
    # 12. Launch Description
    # ============================================================

    return LaunchDescription(
        [
            on_can_checker_exit,
            on_foot_pedal_start,
            on_pedal_ready,
            on_controller_manager_start,
            on_joint_state_broadcaster_exit,
            on_omega_7_left_exit,
            on_omega_7_right_exit,
            can_checker,
        ]
    )
