#!/usr/bin/env python3
"""
Launch file to visualize the 6-DOF Agricultural Arm in RViz2 with joint sliders.

Usage:
  ros2 launch arm_description view_arm.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_arm_description = FindPackageShare('arm_description')

    # Launch arguments
    use_mock_hw_arg = DeclareLaunchArgument(
        'use_mock_hardware',
        default_value='true',
        description='Use ros2_control mock hardware interface'
    )
    use_gazebo_arg = DeclareLaunchArgument(
        'use_gazebo',
        default_value='false',
        description='Enable Gazebo Sim ros2_control plugin'
    )
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=PathJoinSubstitution([pkg_arm_description, 'rviz', 'view_arm.rviz']),
        description='Absolute path to RViz configuration file'
    )

    # Process Xacro into robot_description XML
    xacro_file = PathJoinSubstitution([pkg_arm_description, 'urdf', 'arm.urdf.xacro'])
    robot_description_content = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ',
            xacro_file, ' ',
            'use_mock_hardware:=', LaunchConfiguration('use_mock_hardware'), ' ',
            'use_gazebo:=', LaunchConfiguration('use_gazebo')
        ]),
        value_type=str
    )
    robot_description = {'robot_description': robot_description_content}

    # 1. Robot State Publisher (broadcasts /tf transforms from /joint_states)
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    # 2. Joint State Publisher GUI (slider widget to manually articulate joints)
    node_joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen'
    )

    # 3. RViz2 (Visual Digital Twin)
    node_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')]
    )

    return LaunchDescription([
        use_mock_hw_arg,
        use_gazebo_arg,
        rviz_config_arg,
        node_robot_state_publisher,
        node_joint_state_publisher_gui,
        node_rviz
    ])
