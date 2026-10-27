"""WeldBot ROS 2 런치: robot_state_publisher(URDF+토치) + WeldBot 브리지 (+ 선택: rosbridge, rviz2).

ros2 launch weldbot_ros weldbot.launch.py server:=http://127.0.0.1:8765 rosbridge:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc = get_package_share_directory("soarm101_7dof_description")
    urdf = open(os.path.join(desc, "urdf", "weldbot.urdf"), encoding="utf-8").read()
    server = LaunchConfiguration("server")
    return LaunchDescription([
        DeclareLaunchArgument("server", default_value="http://127.0.0.1:8765"),
        DeclareLaunchArgument("rosbridge", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}], output="screen"),
        Node(package="weldbot_ros", executable="bridge", parameters=[{"server": server}], output="screen"),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(os.path.join(get_package_share_directory("rosbridge_server"),
                                                    "launch", "rosbridge_websocket_launch.xml")),
            condition=IfCondition(LaunchConfiguration("rosbridge"))),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", os.path.join(get_package_share_directory("weldbot_ros"), "rviz", "weldbot.rviz")]),
    ])
