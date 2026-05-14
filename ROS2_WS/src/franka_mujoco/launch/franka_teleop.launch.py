"""
franka_mujoco teleop.launch.py
==============================
Launches all nodes required for Franka Emika Panda dual-arm teleoperation:

  1. MoveIt (moveit_resources_panda_moveit_config demo.launch.py)
     - Provides /compute_ik  (used by moveit_dual_ik_node)

  2. franka_mujoco_node      – MuJoCo physics simulation + viewer
  3. moveit_dual_ik_node     – Calls /compute_ik, publishes /joint_target
  4. perception_control_node – Laptop camera → MediaPipe hands → /ee_target

Usage
-----
  ros2 launch franka_mujoco teleop.launch.py

Arguments
---------
  moveit_delay  seconds to wait for MoveIt before starting other nodes (default: 6.0)
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    LogInfo,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    # ─────────────────────────────────────────────
    # Launch arguments
    # ─────────────────────────────────────────────
    moveit_delay_arg = DeclareLaunchArgument(
        'moveit_delay',
        default_value='6.0',
        description='Seconds to wait for MoveIt to fully start before launching other nodes',
    )

    stream_url_arg = DeclareLaunchArgument(
        'stream_url',
        default_value='',
        description=(
            'Video stream URL for the perception node. '
            'Leave empty to use the local camera (index 0). '
            'Example: http://192.168.1.10:5001/video'
        ),
    )

    moveit_delay = LaunchConfiguration('moveit_delay')
    stream_url   = LaunchConfiguration('stream_url')

    # ─────────────────────────────────────────────
    # 1. MoveIt  (provides /compute_ik)
    # ─────────────────────────────────────────────
    moveit_pkg_share = get_package_share_directory('moveit_resources_panda_moveit_config')

    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_pkg_share, 'launch', 'demo.launch.py')
        ),
    )

    # ─────────────────────────────────────────────
    # 2. MuJoCo simulation node
    # ─────────────────────────────────────────────
    mujoco_node = Node(
        package='franka_mujoco',
        executable='franka_mujoco_node',
        name='dual_panda_node',
        output='screen',
        emulate_tty=True,
    )

    # ─────────────────────────────────────────────
    # 3. MoveIt dual IK node  (waits for /compute_ik)
    # ─────────────────────────────────────────────
    ik_node = Node(
        package='franka_mujoco',
        executable='moveit_dual_ik_node',
        name='moveit_dual_ik_node',
        output='screen',
        emulate_tty=True,
    )

    # ─────────────────────────────────────────────
    # 4. Perception node — camera hand tracking
    # ─────────────────────────────────────────────
    perception_node = Node(
        package='franka_mujoco',
        executable='perception_control_node',
        name='hand_gesture_teleop',
        output='screen',
        emulate_tty=True,
        parameters=[{'stream_url': stream_url}],
    )

    # ─────────────────────────────────────────────
    # Delay our nodes until MoveIt is ready
    # ─────────────────────────────────────────────
    delayed_nodes = TimerAction(
        period=moveit_delay,
        actions=[
            LogInfo(msg='[teleop.launch] MoveIt delay elapsed — starting teleoperation nodes'),
            mujoco_node,
            ik_node,
            perception_node,
        ],
    )

    return LaunchDescription([
        moveit_delay_arg,
        stream_url_arg,
        LogInfo(msg='[teleop.launch] Starting MoveIt…'),
        moveit_launch,
        LogInfo(msg='[teleop.launch] MoveIt launched — waiting for startup delay before spawning teleop nodes…'),
        delayed_nodes,
    ])
