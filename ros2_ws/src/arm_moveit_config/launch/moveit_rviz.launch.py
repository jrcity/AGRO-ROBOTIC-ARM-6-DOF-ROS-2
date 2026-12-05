#!/usr/bin/env python3
"""
Complete MoveIt 2 Demo Launch File for 6-DOF Agricultural Arm.
Runs ros2_control with mock hardware, robot_state_publisher, controllers,
move_group (OMPL pipeline), and RViz2 MotionPlanning display with interactive markers.

Target: ROS 2 Jazzy Jalisco / MoveIt 2
"""

import os
import yaml
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def load_yaml(package_name, file_path):
    pkg_path = get_package_share_directory(package_name)
    abs_path = os.path.join(pkg_path, file_path)
    try:
        with open(abs_path, 'r') as f:
            return yaml.safe_load(f)
    except Exception as e:
        print(f"[ERROR] Could not load yaml {abs_path}: {e}")
        return {}


def generate_launch_description():
    pkg_description_dir = get_package_share_directory('arm_description')
    pkg_moveit_dir = get_package_share_directory('arm_moveit_config')

    # 1. Robot Description (Xacro URDF)
    xacro_file = os.path.join(pkg_description_dir, 'urdf', 'arm.urdf.xacro')
    robot_description_content = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ',
            xacro_file, ' ',
            'use_mock_hardware:=true ',
            'use_gazebo:=false'
        ]),
        value_type=str
    )
    robot_description = {'robot_description': robot_description_content}

    # 2. Semantic Robot Description (SRDF)
    srdf_file = os.path.join(pkg_moveit_dir, 'config', 'arm.srdf')
    with open(srdf_file, 'r') as f:
        robot_description_semantic_content = f.read()
    robot_description_semantic = {'robot_description_semantic': robot_description_semantic_content}

    # 3. Kinematics (MUST be scoped under 'robot_description_kinematics')
    kinematics_yaml = load_yaml('arm_moveit_config', 'config/kinematics.yaml')
    robot_description_kinematics = {'robot_description_kinematics': kinematics_yaml}

    # 4. Joint Limits (MUST be scoped under 'robot_description_planning')
    joint_limits_yaml = load_yaml('arm_moveit_config', 'config/joint_limits.yaml')
    robot_description_planning = {'robot_description_planning': joint_limits_yaml}

    # 5. Planning Pipelines (OMPL)
    ompl_planning_yaml = load_yaml('arm_moveit_config', 'config/ompl_planning.yaml')
    planning_pipelines = {
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': ompl_planning_yaml.get('ompl', ompl_planning_yaml)
    }

    # 6. MoveIt Controllers & Trajectory Execution
    controllers_yaml = load_yaml('arm_moveit_config', 'config/moveit_controllers.yaml')
    trajectory_execution = {
        'moveit_manage_controllers': True,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.05,
    }

    # 7. Planning Scene Monitor Parameters
    planning_scene_monitor_parameters = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
    }

    # 8. Node: Robot State Publisher
    node_rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    # 9. Node: ros2_control controller_manager (with mock hardware)
    ros2_controllers_path = os.path.join(pkg_description_dir, 'config', 'ros2_controllers.yaml')
    node_cm = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='screen',
        parameters=[robot_description, ros2_controllers_path]
    )

    # 10. Spawner: Joint State Broadcaster
    spawner_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen'
    )

    # 11. Spawner: Arm Trajectory Controller
    spawner_arm = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_trajectory_controller', '--controller-manager', '/controller_manager'],
        output='screen'
    )

    # 12. Spawner: Gripper Controller
    spawner_gripper = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_controller', '--controller-manager', '/controller_manager'],
        output='screen'
    )

    # 13. Node: move_group
    node_move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            planning_pipelines,
            controllers_yaml,
            trajectory_execution,
            planning_scene_monitor_parameters,
        ]
    )

    # 14. Node: RViz2 with MoveIt MotionPlanning plugin
    rviz_config_file = os.path.join(pkg_moveit_dir, 'rviz', 'moveit.rviz')
    node_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            planning_pipelines
        ]
    )

    # Sequence controllers after joint state broadcaster
    delay_spawners_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawner_jsb,
            on_exit=[spawner_arm, spawner_gripper],
        )
    )

    return LaunchDescription([
        node_rsp,
        node_cm,
        spawner_jsb,
        delay_spawners_after_jsb,
        node_move_group,
        node_rviz
    ])
