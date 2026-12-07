"""Publish a robot description (xacro or urdf) with robot_state_publisher, for Isaac Sim's
"Import from ROS2 URDF Node" (or tools/import_urdf_from_ros.py) to read.

    ros2 launch offroad_sim_bringup robot_description.launch.py \
        xacro_file:=<repo>/robots/warthog/warthog.urdf.xacro
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = LaunchConfiguration("xacro_file")
    return LaunchDescription([
        DeclareLaunchArgument("xacro_file", description="robot .urdf.xacro (or .urdf) to publish"),
        DeclareLaunchArgument("xacro_args", default_value="", description="extra xacro arguments, e.g. 'is_sim:=true'"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",
             output="screen",
             parameters=[{"robot_description": ParameterValue(
                 Command(["xacro ", xacro_file, " ", LaunchConfiguration("xacro_args")]), value_type=str)}]),
    ])
