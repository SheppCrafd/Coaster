"""
arena.launch.py -- Gazebo Harmonic + the 14-cone hero course + the robot + ROS 2
bridge + the avoider node (runs the trained RL policy).

    ros2 launch lekiwi_sim arena.launch.py sensor:=lidar episodes:=50
    ros2 launch lekiwi_sim arena.launch.py sensor:=ultrasonic episodes:=50
    # headless (batch):
    ros2 launch lekiwi_sim arena.launch.py sensor:=lidar episodes:=200 \\
        gz_extra:='-s --headless-rendering '
    # a specific policy file:
    ros2 launch lekiwi_sim arena.launch.py sensor:=lidar policy:=/abs/path/policy_lidar.onnx

Run  python sim/gen_urdf.py  and  python sim/gen_arena_sdf.py  first so the URDF
and world are current, then  colcon build --packages-select lekiwi_sim  and
source install/setup.bash.  The avoider node needs  onnxruntime  in the ROS env.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("lekiwi_sim")
    ros_gz_sim = get_package_share_directory("ros_gz_sim")

    world = os.path.join(pkg, "worlds", "arena.sdf")
    urdf = os.path.join(pkg, "description", "lekiwi_bot.urdf")
    bridge_cfg = os.path.join(pkg, "config", "bridge.yaml")

    sensor = LaunchConfiguration("sensor")
    policy = LaunchConfiguration("policy")
    episodes = LaunchConfiguration("episodes")
    pinned = LaunchConfiguration("pinned")
    gz_extra = LaunchConfiguration("gz_extra")

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": ["-r -v3 ", gz_extra, world],
                          "on_exit_shutdown": "true"}.items(),
    )

    spawn = Node(
        package="ros_gz_sim", executable="create", output="screen",
        arguments=["-world", "arena", "-file", urdf, "-name", "lekiwi_bot",
                   "-x", "0", "-y", "0", "-z", "0.05"],   # footprint centre; the node re-poses per episode
    )

    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        parameters=[{"config_file": bridge_cfg, "use_sim_time": True}],
    )

    avoider = Node(
        package="lekiwi_sim", executable="avoider", output="screen",
        parameters=[{"sensor": sensor, "policy": policy, "episodes": episodes,
                     "pinned": pinned, "use_sim_time": True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("sensor", default_value="lidar"),
        DeclareLaunchArgument("policy", default_value="",
                              description="path to policy_<sensor>.onnx (default: sim/rl/checkpoints/)"),
        DeclareLaunchArgument("episodes", default_value="50"),
        DeclareLaunchArgument("pinned", default_value="false"),
        DeclareLaunchArgument("gz_extra", default_value="",
                              description="extra gz sim args, e.g. '-s --headless-rendering '"),
        gz, bridge, spawn,
        TimerAction(period=6.0, actions=[avoider]),   # let Gazebo + spawn settle
    ])
