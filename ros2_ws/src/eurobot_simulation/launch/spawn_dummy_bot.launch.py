"""Spawn the dummy robot into a running Gazebo (Fortress) world and bridge it to ROS 2.

  ros2 launch eurobot_simulation spawn_dummy_bot.launch.py world:=eurobot_table x:=-1.25 y:=0.0 yaw:=0.0
"""
import math
import os
from xml.etree import ElementTree
import sys
import tempfile
from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    SetLaunchConfiguration,
    ExecuteProcess,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node

from eurobot_navigation.broadside import CAMERA_LINK_POSE, GRIPPER, render_broadside_sdf
from eurobot_navigation.stone_instances import STONE_NAMES
from eurobot_navigation.geometry import TEAM_HOME

PKG = get_package_share_directory('eurobot_arena')
MODEL = os.path.join(PKG, 'models', 'dummy_bot', 'model.sdf')
BRIDGE = os.path.join(PKG, 'config', 'dummy_bot_bridge.yaml')
NAVIGATION = get_package_share_directory('eurobot_navigation')
DRIVETRAIN_CONFIG = os.path.join(NAVIGATION, "config", "drivetrain.yaml")
MOTION_CONFIG = os.path.join(NAVIGATION, 'config', 'wheel_motion.yaml')


def static_tf(parent, child, x, y, z, qx=0.0, qy=0.0, qz=0.0, qw=1.0):
    return Node(package='tf2_ros', executable='static_transform_publisher',
                arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                           '--qx', str(qx), '--qy', str(qy), '--qz', str(qz),
                           '--qw', str(qw), '--frame-id', parent,
                           '--child-frame-id', child],
                parameters=[{'use_sim_time': True}])


def _spawn_exit_actions(returncode, attachment_bridge):
    if returncode == 0:
        return [attachment_bridge]
    return [Shutdown(reason=f'dummy_bot spawn failed with exit code {returncode}')]


def _service_wait_exit_actions(returncode, spawn):
    if returncode == 0:
        return [spawn]
    return [Shutdown(reason=f'Gazebo create service wait failed with exit code {returncode}')]


def generate_launch_description():
    team_side = LaunchConfiguration("team_side")
    args = [DeclareLaunchArgument("team_side", default_value="yellow", choices=list(TEAM_HOME))]
    for axis in ("x", "y", "yaw"):
        defaults = {team: getattr(pose, axis) for team, pose in TEAM_HOME.items()}
        args.append(DeclareLaunchArgument(
            axis, default_value=PythonExpression([str(defaults), "['", team_side, "']"])
        ))
    args.append(DeclareLaunchArgument("world", default_value="eurobot_table"))
    args.append(DeclareLaunchArgument('enable_ekf', default_value='false'))
    args.append(DeclareLaunchArgument('gripper_profile', default_value='broadside', choices=['broadside', 'short_face']))
    args.append(DeclareLaunchArgument("guarded_actuators", default_value="false", choices=["true", "false"]))
    variant_directory = None

    def select_robot(context):
        nonlocal variant_directory
        profile = LaunchConfiguration('gripper_profile').perform(context)
        if profile == 'short_face':
            return [SetLaunchConfiguration('robot_sdf', MODEL),
                    SetLaunchConfiguration('bridge_config', BRIDGE), *camera_frames(False)]
        if profile != 'broadside':
            raise ValueError(f'unknown gripper profile {profile}')
        variant_directory = tempfile.TemporaryDirectory(prefix='excalibots-broadside-')
        variant = os.path.join(variant_directory.name, 'model.sdf')
        guard = None
        if LaunchConfiguration("guarded_actuators").perform(context) == "true":
            guard = os.path.join(get_package_prefix("eurobot_simulation"), "lib",
                                 "libexcalibots_guarded_actuators.so")
        render_broadside_sdf(MODEL, variant, guarded_actuators=guard)
        bridge_variant = os.path.join(variant_directory.name, 'bridge.yaml')
        with open(BRIDGE, encoding="utf-8") as source, open(bridge_variant, "w", encoding="utf-8") as destination:
            for row in source:
                if "wrist_joint/cmd_pos" in row or "/scan," in row:
                    continue
                if guard is not None and "ros_topic_name: /joint_states," in row:
                    row = row.replace("/world/eurobot_table/model/dummy_bot/joint_state",
                                      "/eurobot/simulation/actuators/joint_states")
                destination.write(row)
        if guard is not None:
            with open(bridge_variant, "a", encoding="utf-8") as destination:
                destination.write(
                    "- {ros_topic_name: /eurobot/mission_state, gz_topic_name: /eurobot/mission_state, "
                    "ros_type_name: std_msgs/msg/String, gz_type_name: ignition.msgs.StringMsg, "
                    "direction: ROS_TO_GZ}\n"
                )
                prefix = "/eurobot/simulation/actuators"
                for name, ros_type, gz_type, direction in (
                    ("permit", "Bool", "Boolean", "ROS_TO_GZ"),
                    ("status", "String", "StringMsg", "GZ_TO_ROS"),
                    ("cutoff", "String", "StringMsg", "GZ_TO_ROS"),
                    ("effort", "String", "StringMsg", "GZ_TO_ROS"),
                ):
                    destination.write(
                        f"- {{ros_topic_name: {prefix}/{name}, gz_topic_name: {prefix}/{name}, "
                        f"ros_type_name: std_msgs/msg/{ros_type}, gz_type_name: ignition.msgs.{gz_type}, "
                        f"direction: {direction}}}\n"
                    )
        return [SetLaunchConfiguration('robot_sdf', variant),
                SetLaunchConfiguration('bridge_config', bridge_variant), *camera_frames(True)]

    publish_wheel_tf = ParameterValue(
        PythonExpression([
            "'false' if '",
            LaunchConfiguration('enable_ekf'),
            "' == 'true' else 'true'",
        ]),
        value_type=bool,
    )
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', LaunchConfiguration('world'),
                            '-file', LaunchConfiguration('robot_sdf'), '-name', 'dummy_bot',
                            '-x', LaunchConfiguration('x'),
                            '-y', LaunchConfiguration('y'),
                            '-z', '0.0',
                            '-Y', LaunchConfiguration('yaw')])

    startup_detacher = Node(
        package='eurobot_navigation',
        executable='startup_detacher',
        output='screen',
    )
    wait_for_create_service = ExecuteProcess(
        cmd=[
            sys.executable,
            os.path.join(
                get_package_prefix('eurobot_simulation'),
                'lib',
                'eurobot_simulation',
                'wait_for_gazebo_service.py',
            ),
            LaunchConfiguration('world'),
        ],
        output='screen',
        name='wait_for_gazebo_create_service',
    )

    def on_service_wait_exit(event, context):
        del context
        return _service_wait_exit_actions(event.returncode, spawn)

    def on_spawn_exit(event, context):
        del context
        return _spawn_exit_actions(event.returncode, attachment_bridge)

    detach_after_spawn = RegisterEventHandler(
        OnProcessExit(target_action=spawn, on_exit=on_spawn_exit)
    )
    spawn_after_service_ready = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_create_service,
            on_exit=on_service_wait_exit,
        )
    )

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': LaunchConfiguration('bridge_config'), 'use_sim_time': True}])

    attachment_bridge_args = []
    for stone in STONE_NAMES:
        attachment_bridge_args.extend([
            f'/eurobot/gripper/attach/{stone}@std_msgs/msg/Empty]ignition.msgs.Empty',
            f'/eurobot/gripper/detach/{stone}@std_msgs/msg/Empty]ignition.msgs.Empty',
            (
                f'/eurobot/gripper/gazebo_attachment_state/{stone}'
                '@std_msgs/msg/String[ignition.msgs.StringMsg'
            ),
        ])
    attachment_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=attachment_bridge_args,
        parameters=[{'use_sim_time': True}],
    )

    def on_attachment_bridge_start(event, context):
        del event, context
        return [startup_detacher]

    start_detacher_after_attachment_bridge = RegisterEventHandler(
        OnProcessStart(
            target_action=attachment_bridge,
            on_start=on_attachment_bridge_start,
        )
    )

    wheel_feedback = Node(
        package='eurobot_navigation',
        executable='wheel_feedback_node',
        name='wheel_feedback',
        output='screen',
        parameters=[
            DRIVETRAIN_CONFIG,
            MOTION_CONFIG,
            {
                'use_sim_time': True,
                'publish_tf': publish_wheel_tf,
                'imu_yaw_rate_enabled': False,
            },
        ],
    )

    def camera_frames(broadside):
        if broadside:
            camera_pose = CAMERA_LINK_POSE
            gripper_x = GRIPPER.gripper_offset
        else:
            camera_pose = map(float, ElementTree.parse(MODEL).findtext(".//sensor[@name='camera']/pose").split())
            gripper_x = 0.22
        x, y, z, roll, pitch, yaw = camera_pose
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        return [
            static_tf('base_link', 'gripper_base', gripper_x, 0, 0.005),
            static_tf('base_link', 'camera_link', x, y, z,
                      sr * cp * cy - cr * sp * sy,
                      cr * sp * cy + sr * cp * sy,
                      cr * cp * sy - sr * sp * cy,
                      cr * cp * cy + sr * sp * sy),
        ]

    tfs = [static_tf('base_link', 'base_footprint', 0, 0, -0.04),
           static_tf('base_link', 'lidar_link', 0.02, 0, 0.27),
           static_tf('camera_link', 'camera_optical_frame', 0, 0, 0,
                     0.5, -0.5, 0.5, -0.5),
           static_tf('base_link', 'imu_link', 0, 0, 0.105)]

    return LaunchDescription([
        SetEnvironmentVariable(
            name='FASTDDS_BUILTIN_TRANSPORTS',
            value='UDPv4',
        ),
        *args,
        OpaqueFunction(function=select_robot),
        spawn_after_service_ready,
        detach_after_spawn,
        start_detacher_after_attachment_bridge,
        bridge,
        wait_for_create_service,
        wheel_feedback,
        *tfs,
    ])
