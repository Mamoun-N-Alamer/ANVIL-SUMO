"""Launch Gazebo Fortress and the ROS bridge; controller remains opt-in."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node

def generate_launch_description():
    root = Path(get_package_share_directory("anvil_sim"))
    resource = str(root / "models")
    previous = os.environ.get("IGN_GAZEBO_RESOURCE_PATH")
    if previous:
        resource += os.pathsep + previous
    return LaunchDescription([
        DeclareLaunchArgument("bridge", default_value="true", description="Start ROS/Gazebo bridge"),
        SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", resource),
        ExecuteProcess(cmd=["ign", "gazebo", "-r", str(root / "worlds" / "sumo_training.sdf")], output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="anvil_bridge",
             parameters=[{"config_file": str(root / "config" / "bridge.yaml")}],
             output="screen", condition=IfCondition(LaunchConfiguration("bridge"))),
    ])
