from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    robot_description_file = PathJoinSubstitution(
        [
            FindPackageShare("leonardo_description"),
            "master_tool_manipulator",
            "omega_7",
            "urdf",
            "omega_7.urdf.xacro",
        ]
    )

    controller_config_file = PathJoinSubstitution(
        [
            FindPackageShare("leonardo_bringup"),
            "config",
            "omega7_controllers.yaml",
        ]
    )

    # 机器人描述参数
    robot_description = {
        "robot_description": Command(["xacro ", robot_description_file])
    }

    # 机器人模型状态发布节点
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="screen",
    )

    # ros2_control 控制器管理节点
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, controller_config_file],
        remappings=[("~/robot_description", "/robot_description")],
        output="both",
    )

    # 关节状态广播器
    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    # RViz2 可视化节点
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
    )

    return LaunchDescription(
        [
            robot_state_publisher,
            controller_manager,
            joint_state_broadcaster,
            rviz,
        ]
    )
