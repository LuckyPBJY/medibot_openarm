"""Launch the policy client node (server must already be running).

Run from a shell where the ``openarm`` conda env is active:

    ros2 launch openarm_policy_client policy_client.launch.py \
        mode:=joint config_path:=$HOME/Medibot_openarm/data_collection/config.yaml

The node is started as ``python3 -m ...`` rather than via the colcon-generated
console script, because the workspace build may use the system Python while
placo/openpi-client live in the conda ``openarm`` environment.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    config_default = os.environ.get(
        "MEDIBOT_CONFIG_PATH",
        os.path.join(
            os.environ.get("MEDIBOT_OPENARM_ROOT", ""),
            "data_collection",
            "config.yaml",
        ),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("python_executable", default_value="python3"),
            DeclareLaunchArgument("mode", default_value="joint"),
            DeclareLaunchArgument("config_path", default_value=config_default),
            DeclareLaunchArgument("server_host", default_value="127.0.0.1"),
            DeclareLaunchArgument("server_port", default_value="8000"),
            DeclareLaunchArgument("dry_run", default_value="false"),
            DeclareLaunchArgument("auto_enable", default_value="false"),
            ExecuteProcess(
                output="screen",
                cmd=[
                    LaunchConfiguration("python_executable"),
                    "-m",
                    "openarm_policy_client.policy_client_node",
                    "--ros-args",
                    "-p",
                    ["mode:=", LaunchConfiguration("mode")],
                    "-p",
                    ["config_path:=", LaunchConfiguration("config_path")],
                    "-p",
                    ["server_host:=", LaunchConfiguration("server_host")],
                    "-p",
                    ["server_port:=", LaunchConfiguration("server_port")],
                    "-p",
                    ["dry_run:=", LaunchConfiguration("dry_run")],
                    "-p",
                    ["auto_enable:=", LaunchConfiguration("auto_enable")],
                ],
            ),
        ]
    )
