#!/usr/bin/env python3
"""
Launch file for real-time Cartesian Jogging via MoveIt Servo.
Publishes JointTrajectory targets to /arm_trajectory_controller from /servo_node/delta_twist_cmds.
"""

import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, FindExecutable
from ament_index_python.packages import get_package_share_directory


def load_yaml(package_name, file_path):
    pkg_path = get_package_share_directory(package_name)
    abs_path = os.path.join(pkg_path, file_path)
    with open(abs_path, 'r') as f:
        return yaml.safe_load(f)


def generate_launch_description():
    pkg_description_dir = get_package_share_directory('arm_description')
    pkg_moveit_dir = get_package_share_directory('arm_moveit_config')

    # Robot Description
    xacro_file = os.path.join(pkg_description_dir, 'urdf', 'arm.urdf.xacro')
    robot_description = {
        'robot_description': ParameterValue(
            Command([FindExecutable(name='xacro'), ' ', xacro_file, ' use_mock_hardware:=true use_gazebo:=false']),
            value_type=str
        )
    }

    # Semantic Description
    srdf_path = os.path.join(pkg_moveit_dir, 'config', 'arm.srdf')
    with open(srdf_path, 'r') as f:
        robot_description_semantic = {'robot_description_semantic': f.read()}

    kinematics_yaml = load_yaml('arm_moveit_config', 'config/kinematics.yaml')
    joint_limits_yaml = load_yaml('arm_moveit_config', 'config/joint_limits.yaml')
    servo_yaml = load_yaml('arm_moveit_config', 'config/moveit_servo.yaml')

    node_servo = Node(
        package='moveit_servo',
        executable='servo_node_main',
        name='servo_node',
        output='screen',
        parameters=[
            servo_yaml,
            robot_description,
            robot_description_semantic,
            {'robot_description_kinematics': kinematics_yaml},
            {'robot_description_planning': joint_limits_yaml}
        ]
    )

    return LaunchDescription([node_servo])
