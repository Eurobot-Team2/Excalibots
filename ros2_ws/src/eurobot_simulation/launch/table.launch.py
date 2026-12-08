import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    arena_share = get_package_share_directory("eurobot_arena")
    simulation_share = get_package_share_directory("eurobot_simulation")
    gazebo_share = get_package_share_directory("ros_gz_sim")

    world_file = os.path.join(simulation_share, "worlds", "arena.world")
    gazebo_launch = os.path.join(gazebo_share, "launch", "gz_sim.launch.py")

    resource_paths = [
        os.path.join(arena_share, "models"),
        os.path.join(simulation_share, "models"),
    ]

    for variable in ("IGN_GAZEBO_RESOURCE_PATH", "GZ_SIM_RESOURCE_PATH"):
        existing = os.environ.get(variable, "")
        paths = resource_paths + ([existing] if existing else [])
        resource_path = os.pathsep.join(paths)

        # Apply both variables for compatibility with the installed Gazebo version.
        if variable == "IGN_GAZEBO_RESOURCE_PATH":
            ignition_path = resource_path
        else:
            gz_path = resource_path

    return LaunchDescription([
        DeclareLaunchArgument(
            "headless",
            default_value="true",
            description="Run Gazebo without the GUI for reliable WSL2 simulation.",
        ),
        SetEnvironmentVariable(
            name="IGN_GAZEBO_RESOURCE_PATH",
            value=ignition_path,
        ),
        SetEnvironmentVariable(
            name="GZ_SIM_RESOURCE_PATH",
            value=gz_path,
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={
                "gz_args": PythonExpression([
                    "'-r -s ", world_file, "' if '",
                    LaunchConfiguration("headless"),
                    "' == 'true' else '-r ",
                    world_file,
                    "'",
                ]),
            }.items(),
        ),
    ])
