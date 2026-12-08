"""Publish a robot description (xacro or urdf) with robot_state_publisher, for Isaac Sim's
"File > Import from ROS2 URDF Node" to read.

    ros2 launch offroad_sim_bringup robot_description.launch.py robot:=jackal        # robots/jackal/jackal.urdf.xacro
    ros2 launch offroad_sim_bringup robot_description.launch.py xacro_file:=/any/robot.urdf.xacro
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def repo_root():
    if os.environ.get("OFFROAD_ROOT"):
        return os.environ["OFFROAD_ROOT"]
    return os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "..", ".."))


def rsp(context):
    xf = LaunchConfiguration("xacro_file").perform(context)
    robot = LaunchConfiguration("robot").perform(context)
    if not xf:
        if not robot:
            raise RuntimeError("robot:=<name> (robots/<name>/<name>.urdf.xacro) or xacro_file:=<path> is required")
        xf = os.path.join(repo_root(), "robots", robot, f"{robot}.urdf.xacro")
    if not os.path.exists(xf):
        raise RuntimeError(f"robot description not found: {xf}")
    return [Node(package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",
                 output="screen",
                 parameters=[{"robot_description": ParameterValue(
                     Command(["xacro ", xf, " ", LaunchConfiguration("xacro_args")]), value_type=str)}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="", description="robot name in robots/ (jackal, husky, warthog)"),
        DeclareLaunchArgument("xacro_file", default_value="", description="any .urdf.xacro / .urdf instead"),
        DeclareLaunchArgument("xacro_args", default_value="", description="extra xacro arguments, e.g. 'is_sim:=true'"),
        OpaqueFunction(function=rsp),
    ])
