import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown

from launch_ros.actions import Node


# =========================================================================
# 0. 全局配置
# =========================================================================

ROBOT_NAMESPACE = "leonardo"

PEDAL_READY_TOPIC = "/leonardo/foot_pedal/ready"

CONTROLLER_NAMES = [
    "joint_state_broadcaster",
    "fd_left_ee_controller",
    "fd_right_ee_controller",
    "arm_mapping_controller",
    "aloe_controller",
]


# =========================================================================
# 1. 工具函数
# =========================================================================


def shutdown_launch(reason):
    """
    触发 Launch 系统关闭。

    所有关键节点出现异常时统一使用该函数
    """
    return [
        LogInfo(msg=f"[FATAL] {reason}"),
        EmitEvent(event=Shutdown(reason=reason)),
    ]


def on_critical_node_exit(event, context, node_name):
    """
    监控关键节点退出。

    踏板节点和 Controller Manager 发生任何进程退出，
    均认为系统已经不具备正常运行条件。
    """
    return shutdown_launch(
        f"Critical node '{node_name}' exited "
        f"with return code {event.returncode}."
    )


def on_controllers_loaded(event, context, activate_command):
    """
    检查控制器加载结果。

    只有全部控制器成功加载后才执行激活操作。
    """
    if event.returncode != 0:
        return shutdown_launch(
            "Controller loading failed. Aborting Leonardo bringup."
        )

    return [
        LogInfo(msg="[INFO] All controllers loaded successfully."),
        LogInfo(msg="[INFO] Activating controllers..."),
        activate_command,
    ]


def on_controllers_activated(event, context, rviz_node):
    """
    检查控制器激活结果。

    只有控制器全部成功激活后才启动 RViz。
    """
    if event.returncode != 0:
        return shutdown_launch(
            "Controller activation failed. Aborting Leonardo bringup."
        )

    return [
        LogInfo(msg="[INFO] All controllers activated successfully."),
        LogInfo(msg="[INFO] Starting RViz..."),
        rviz_node,
    ]


def on_pedal_ready(event, context, robot_actions):
    """
    处理踏板 Ready 监听进程退出事件。

    ros2 topic echo --once 成功接收到 Ready 消息后，
    其进程正常退出，才允许启动机器人系统。
    """
    if event.returncode != 0:
        return shutdown_launch(
            "Failed to receive foot pedal ready signal. "
            "Robot startup has been aborted."
        )

    return [
        LogInfo(
            msg=(
                "[INFO] Foot pedal is ready. Starting Leonardo robot system..."
            )
        ),
        *robot_actions,
    ]


# =========================================================================
# 2. Launch 主入口
# =========================================================================


def generate_launch_description():

    # ---------------------------------------------------------------------
    # 2.1 路径配置
    # ---------------------------------------------------------------------

    share_desc = get_package_share_directory("leonardo_description")

    share_bringup = get_package_share_directory("leonardo_bringup")

    robot_desc_file = os.path.join(
        share_desc,
        "urdf",
        "leonardo.urdf.xacro",
    )

    rviz_config_file = os.path.join(
        share_bringup,
        "rviz",
        "leonardo_config.rviz",
    )

    controllers_yaml_file = os.path.join(
        share_bringup,
        "config",
        "leonardo_controllers.yaml",
    )

    controller_manager = f"/{ROBOT_NAMESPACE}/controller_manager"

    # ---------------------------------------------------------------------
    # 2.2 机器人描述
    # ---------------------------------------------------------------------

    from launch.substitutions import Command
    from launch_ros.parameter_descriptions import ParameterValue

    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                robot_desc_file,
            ]
        ),
        value_type=str,
    )

    # =========================================================================
    # 3. 第一阶段：踏板初始化
    # =========================================================================

    foot_pedal_node = Node(
        package="leonardo_human_interfaces",
        executable="foot_pedal_node",
        namespace=ROBOT_NAMESPACE,
        name="foot_pedal_node",
        parameters=[
            controllers_yaml_file,
        ],
        output="screen",
    )

    # ---------------------------------------------------------------------
    # 3.1 等待踏板 Ready 信号
    #
    # 使用 transient_local QoS，接收踏板节点已经发布的就绪消息。
    # --once 表示收到第一条消息后立即正常退出。
    # ---------------------------------------------------------------------

    wait_for_pedal_ready = ExecuteProcess(
        cmd=[
            "ros2",
            "topic",
            "echo",
            "--once",
            "--qos-reliability",
            "reliable",
            "--qos-durability",
            "transient_local",
            PEDAL_READY_TOPIC,
            "std_msgs/msg/Bool",
        ],
        output="screen",
    )

    # ---------------------------------------------------------------------
    # 3.2 踏板节点退出监控
    # ---------------------------------------------------------------------

    pedal_exit_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=foot_pedal_node,
            on_exit=lambda event, context: on_critical_node_exit(
                event,
                context,
                "foot_pedal_node",
            ),
        )
    )

    # =========================================================================
    # 4. 第二阶段：机器人系统初始化
    #
    # 以下节点只有在踏板 Ready 后才会启动。
    # =========================================================================

    # ---------------------------------------------------------------------
    # 4.1 Robot State Publisher
    # ---------------------------------------------------------------------

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=ROBOT_NAMESPACE,
        parameters=[
            {
                "robot_description": robot_description,
            }
        ],
        remappings=[
            ("/tf", f"/{ROBOT_NAMESPACE}/tf"),
            ("/tf_static", f"/{ROBOT_NAMESPACE}/tf_static"),
        ],
        output="screen",
    )

    # ---------------------------------------------------------------------
    # 4.2 Controller Manager
    # ---------------------------------------------------------------------

    controller_manager_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace=ROBOT_NAMESPACE,
        parameters=[
            controllers_yaml_file,
            {
                "robot_description": robot_description,
            },
        ],
        output="screen",
    )

    controller_manager_exit_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=controller_manager_node,
            on_exit=lambda event, context: on_critical_node_exit(
                event,
                context,
                "controller_manager",
            ),
        )
    )

    # ---------------------------------------------------------------------
    # 4.3 控制器 Spawner
    #
    # 统一加载全部控制器，保持 inactive。
    # ---------------------------------------------------------------------

    load_all_controllers_spawner = Node(
        package="controller_manager",
        executable="spawner",
        namespace=ROBOT_NAMESPACE,
        arguments=[
            *CONTROLLER_NAMES,
            "--controller-manager",
            controller_manager,
            "--controller-manager-timeout",
            "30",
            "--service-call-timeout",
            "30",
            "--inactive",
        ],
        output="screen",
    )

    # ---------------------------------------------------------------------
    # 4.4 控制器激活命令
    # ---------------------------------------------------------------------

    activate_all_controllers_cmd = ExecuteProcess(
        cmd=[
            "ros2",
            "control",
            "switch_controllers",
            "-c",
            controller_manager,
            "--strict",
            "--activate",
            *CONTROLLER_NAMES,
        ],
        output="screen",
    )

    # ---------------------------------------------------------------------
    # 4.5 RViz2
    #
    # 等待控制器全部激活成功后再启动。
    # ---------------------------------------------------------------------

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        namespace=ROBOT_NAMESPACE,
        arguments=[
            "-d",
            rviz_config_file,
        ],
        remappings=[
            ("/tf", f"/{ROBOT_NAMESPACE}/tf"),
            ("/tf_static", f"/{ROBOT_NAMESPACE}/tf_static"),
            (
                "robot_description",
                f"/{ROBOT_NAMESPACE}/robot_description",
            ),
        ],
        output="screen",
    )

    # =========================================================================
    # 5. 控制器生命周期事件
    # =========================================================================

    # ---------------------------------------------------------------------
    # 5.1 控制器加载完成后，检查结果并激活。
    # ---------------------------------------------------------------------

    spawner_exit_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=load_all_controllers_spawner,
            on_exit=lambda event, context: on_controllers_loaded(
                event,
                context,
                activate_all_controllers_cmd,
            ),
        )
    )

    # ---------------------------------------------------------------------
    # 5.2 控制器激活完成后，检查结果并启动 RViz。
    # ---------------------------------------------------------------------

    activation_exit_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=activate_all_controllers_cmd,
            on_exit=lambda event, context: on_controllers_activated(
                event,
                context,
                rviz_node,
            ),
        )
    )

    # =========================================================================
    # 6. 机器人系统启动动作
    # =========================================================================

    robot_actions = [
        # Robot State Publisher
        robot_state_publisher_node,
        # Controller Manager 故障监控
        controller_manager_exit_handler,
        # Controller Manager
        controller_manager_node,
        # 控制器激活结果监控
        activation_exit_handler,
        # 控制器加载结果监控
        spawner_exit_handler,
        # 加载全部控制器
        load_all_controllers_spawner,
    ]

    # =========================================================================
    # 7. Ready 信号监听事件
    # =========================================================================

    pedal_ready_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_pedal_ready,
            on_exit=lambda event, context: on_pedal_ready(
                event,
                context,
                robot_actions,
            ),
        )
    )

    # =========================================================================
    # 8. Launch 启动项组装
    # =========================================================================

    return LaunchDescription(
        [
            # 第一阶段：注册踏板故障监控
            pedal_exit_handler,
            # 第二阶段：启动踏板
            foot_pedal_node,
            # 第三阶段：注册 Ready 监听事件
            pedal_ready_handler,
            # 第四阶段：等待 Ready 信号
            wait_for_pedal_ready,
        ]
    )
