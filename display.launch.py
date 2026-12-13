"""Shows the robot arm in RViz with a window of sliders to move each joint.

Run it with:  ros2 launch display.launch.py   (from inside the robot_arm folder)
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    with open(os.path.join(HERE, "arm.urdf")) as f:
        robot_description = f.read()

    return LaunchDescription([
        # Reads the joint angles and publishes where every part of the robot is
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
        ),
        # Small window with one slider per joint
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
        ),
        # 3D view, already set up to show the robot
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", os.path.join(HERE, "arm.rviz")],
        ),
    ])
