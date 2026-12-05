#!/usr/bin/env python3
"""
Autonomous Pick-and-Place Demo Node for Agricultural Harvesting in ROS 2 Jazzy.

Visualizes:
1. Ripe tomato (bright red sphere) mounted on a mock plant stem.
2. Harvest collection bin (slate blue container).
3. Live arm and claw movements: Approach -> Grasp -> Lift -> Bin Transfer -> Release -> Home.
4. Attached fruit tracking: The tomato physically moves with the gripper during transfer.

Target: ROS 2 Jazzy Jalisco / MoveIt 2
"""

import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
from visualization_msgs.msg import Marker
from moveit_msgs.msg import (
    CollisionObject,
    AttachedCollisionObject,
    PlanningScene,
    MotionPlanRequest,
    Constraints,
    JointConstraint
)
from moveit_msgs.action import MoveGroup
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


class AgriculturalHarvestDemo(Node):
    def __init__(self):
        super().__init__('agricultural_harvest_demo')
        self.get_logger().info('=== Starting 6-DOF Agricultural Pick-and-Place Demo ===')

        # RViz Marker Publisher for guaranteed visual rendering of fruit, stem, and bin
        self.marker_pub = self.create_publisher(Marker, '/visualization_marker', 10)

        # MoveIt Planning Scene Publishers
        self.scene_pub = self.create_publisher(PlanningScene, '/planning_scene', 10)
        self.collision_pub = self.create_publisher(CollisionObject, '/collision_object', 10)

        # Action Client for MoveGroup (Primary Motion Planner)
        self.move_group_client = ActionClient(self, MoveGroup, '/move_action')

        # Action Client for direct Arm Joint Trajectory Controller
        self.arm_client = ActionClient(
            self, FollowJointTrajectory, '/arm_trajectory_controller/follow_joint_trajectory'
        )

        # Action Client for direct Gripper Trajectory Controller
        self.gripper_client = ActionClient(
            self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory'
        )

        time.sleep(1.0)  # Wait for node discovery

    def publish_environment_markers(self):
        """Publishes the crop stem and the collection bin into RViz."""
        now = self.get_clock().now().to_msg()

        # 1. Mock Plant Stem (Dark Green Cylinder)
        stem = Marker()
        stem.header.frame_id = 'base_link'
        stem.header.stamp = now
        stem.ns = 'harvest_scene'
        stem.id = 101
        stem.type = Marker.CYLINDER
        stem.action = Marker.ADD
        stem.pose.position.x = 0.18
        stem.pose.position.y = 0.0
        stem.pose.position.z = 0.09
        stem.pose.orientation.w = 1.0
        stem.scale.x = 0.012
        stem.scale.y = 0.012
        stem.scale.z = 0.08
        stem.color.r = 0.15
        stem.color.g = 0.65
        stem.color.b = 0.20
        stem.color.a = 1.0
        self.marker_pub.publish(stem)

        # 2. Collection Bin Box (Slate Blue Container at +90 deg / left)
        bin_box = Marker()
        bin_box.header.frame_id = 'base_link'
        bin_box.header.stamp = now
        bin_box.ns = 'harvest_scene'
        bin_box.id = 102
        bin_box.type = Marker.CUBE
        bin_box.action = Marker.ADD
        bin_box.pose.position.x = 0.0
        bin_box.pose.position.y = 0.22
        bin_box.pose.position.z = -0.04
        bin_box.pose.orientation.w = 1.0
        bin_box.scale.x = 0.12
        bin_box.scale.y = 0.14
        bin_box.scale.z = 0.06
        bin_box.color.r = 0.25
        bin_box.color.g = 0.45
        bin_box.color.b = 0.75
        bin_box.color.a = 0.75
        self.marker_pub.publish(bin_box)

    def spawn_virtual_fruit(self, x=0.18, y=0.0, z=0.04, radius=0.024):
        """Spawns a virtual ripe tomato (bright red sphere) in RViz & MoveIt."""
        self.get_logger().info(f'Spawning virtual ripe fruit at [{x:.2f}, {y:.2f}, {z:.2f}]...')

        # 1. Publish RViz 3D Marker (Visible immediately in 3D viewport)
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'agricultural_fruit'
        marker.id = 1
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = z
        marker.pose.orientation.w = 1.0
        marker.scale.x = radius * 2.0
        marker.scale.y = radius * 2.0
        marker.scale.z = radius * 2.0
        # Ripe tomato red
        marker.color.r = 0.95
        marker.color.g = 0.10
        marker.color.b = 0.10
        marker.color.a = 1.0
        self.marker_pub.publish(marker)

        # 2. Publish MoveIt Collision Object
        obj = CollisionObject()
        obj.header.frame_id = 'base_link'
        obj.id = 'ripe_tomato'
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [radius]

        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        pose.orientation.w = 1.0

        obj.primitives.append(sphere)
        obj.primitive_poses.append(pose)
        obj.operation = CollisionObject.ADD
        self.collision_pub.publish(obj)
        time.sleep(0.5)

    def attach_fruit_to_gripper(self):
        """Attaches fruit to tool0 frame so it visually and kinematically tracks the gripper."""
        self.get_logger().info('Attaching fruit to gripper jaw...')

        # Update RViz Marker to track 'tool0' link directly between the claw tips!
        marker = Marker()
        marker.header.frame_id = 'tool0'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'agricultural_fruit'
        marker.id = 1
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = 0.0
        marker.pose.position.y = 0.0
        marker.pose.position.z = 0.0
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.048
        marker.scale.y = 0.048
        marker.scale.z = 0.048
        marker.color.r = 0.95
        marker.color.g = 0.10
        marker.color.b = 0.10
        marker.color.a = 1.0
        self.marker_pub.publish(marker)

        # Update MoveIt Planning Scene
        attached_obj = AttachedCollisionObject()
        attached_obj.link_name = 'tool0'
        attached_obj.object.id = 'ripe_tomato'
        attached_obj.object.operation = CollisionObject.ADD
        attached_obj.touch_links = ['gripper_left_finger', 'gripper_right_finger', 'gripper_base_link', 'tool0']

        scene_msg = PlanningScene()
        scene_msg.is_diff = True
        scene_msg.robot_state.attached_collision_objects.append(attached_obj)
        self.scene_pub.publish(scene_msg)
        time.sleep(0.3)

    def detach_fruit(self):
        """Detaches fruit from gripper and deposits it into the harvest collection bin."""
        self.get_logger().info('Releasing fruit into harvest bin...')

        # Move Marker into the collection bin
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'agricultural_fruit'
        marker.id = 1
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = 0.0
        marker.pose.position.y = 0.22
        marker.pose.position.z = -0.03
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.048
        marker.scale.y = 0.048
        marker.scale.z = 0.048
        marker.color.r = 0.85
        marker.color.g = 0.10
        marker.color.b = 0.10
        marker.color.a = 1.0
        self.marker_pub.publish(marker)

        # Remove from MoveIt attached objects
        attached_obj = AttachedCollisionObject()
        attached_obj.link_name = 'tool0'
        attached_obj.object.id = 'ripe_tomato'
        attached_obj.object.operation = CollisionObject.REMOVE

        scene_msg = PlanningScene()
        scene_msg.is_diff = True
        scene_msg.robot_state.attached_collision_objects.append(attached_obj)
        self.scene_pub.publish(scene_msg)
        time.sleep(0.3)

    def command_gripper(self, jaw_angle_rad):
        """Commands gripper servo: 0.0 rad (open) to 0.55 rad (closed)."""
        if not self.gripper_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn('Gripper action server not available, skipping.')
            return

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.header.stamp = self.get_clock().now().to_msg()
        goal.trajectory.header.frame_id = 'gripper_base_link'
        goal.trajectory.joint_names = ['joint6_gripper']

        point = JointTrajectoryPoint()
        point.positions = [float(jaw_angle_rad)]
        point.velocities = [0.0]
        point.time_from_start.sec = 1
        point.time_from_start.nanosec = 0
        goal.trajectory.points.append(point)

        send_future = self.gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if goal_handle and goal_handle.accepted:
            res_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_future)

        time.sleep(0.5)

    def move_to_joints(self, j1, j2, j3, j4, j5, description='Target'):
        """Plans and executes arm joint trajectory with smooth interpolation and visualization."""
        self.get_logger().info(f'Moving arm to {description}...')

        # Option A: Try MoveGroup planning action server if available
        if self.move_group_client.wait_for_server(timeout_sec=2.0):
            req = MotionPlanRequest()
            req.group_name = 'arm'
            req.allowed_planning_time = 2.5
            req.max_velocity_scaling_factor = 0.5
            req.max_acceleration_scaling_factor = 0.5

            joint_names = ['joint1_base', 'joint2_shoulder', 'joint3_elbow', 'joint4_wrist_pitch', 'joint5_wrist_roll']
            targets = [j1, j2, j3, j4, j5]

            constraints = Constraints()
            for name, val in zip(joint_names, targets):
                jc = JointConstraint()
                jc.joint_name = name
                jc.position = float(val)
                jc.tolerance_above = 0.02
                jc.tolerance_below = 0.02
                jc.weight = 1.0
                constraints.joint_constraints.append(jc)

            req.goal_constraints.append(constraints)

            goal = MoveGroup.Goal()
            goal.request = req
            goal.planning_options.plan_only = False

            send_future = self.move_group_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_future)
            goal_handle = send_future.result()
            if goal_handle and goal_handle.accepted:
                res_future = goal_handle.get_result_async()
                rclpy.spin_until_future_complete(self, res_future)
                time.sleep(0.5)
                return True

        # Option B: Fallback to direct FollowJointTrajectory on arm_trajectory_controller
        self.get_logger().info(f'Executing {description} via arm_trajectory_controller...')
        if not self.arm_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Neither MoveGroup nor arm_trajectory_controller is available!')
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.header.stamp = self.get_clock().now().to_msg()
        goal.trajectory.header.frame_id = 'base_link'
        goal.trajectory.joint_names = [
            'joint1_base', 'joint2_shoulder', 'joint3_elbow', 'joint4_wrist_pitch', 'joint5_wrist_roll'
        ]

        point = JointTrajectoryPoint()
        point.positions = [float(j1), float(j2), float(j3), float(j4), float(j5)]
        point.velocities = [0.0, 0.0, 0.0, 0.0, 0.0]
        point.time_from_start.sec = 2
        point.time_from_start.nanosec = 0
        goal.trajectory.points.append(point)

        send_future = self.arm_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if goal_handle and goal_handle.accepted:
            res_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_future)

        time.sleep(0.5)
        return True

    def execute_harvest_cycle(self):
        """Full Agricultural Harvesting Routine."""
        # 1. Publish Scene Environment (Plant Stem & Harvest Bin)
        self.publish_environment_markers()

        # 2. Spawn Ripe Tomato
        self.spawn_virtual_fruit(x=0.18, y=0.0, z=0.035, radius=0.024)

        # 3. Open Gripper Jaws
        self.get_logger().info('[Step 1/7] Opening Gripper...')
        self.command_gripper(0.0)

        # 4. Move to Standby (Above Crop)
        self.get_logger().info('[Step 2/7] Moving to Standby pose...')
        self.move_to_joints(0.0, -0.45, 0.70, -0.25, 0.0, 'Standby (Pre-Approach)')

        # 5. Approach Fruit (Descend to Grasp Position)
        self.get_logger().info('[Step 3/7] Lowering Gripper to Grasp Pose...')
        self.move_to_joints(0.0, -0.68, 1.02, -0.34, 0.0, 'Fruit Grasp Point')

        # 6. Grasp Fruit & Attach
        self.get_logger().info('[Step 4/7] Clamping Gripper onto Fruit...')
        self.command_gripper(0.55)
        self.attach_fruit_to_gripper()

        # 7. Lift Fruit (Vertical Retreat)
        self.get_logger().info('[Step 5/7] Lifting Fruit from Stem...')
        self.move_to_joints(0.0, -0.40, 0.60, -0.20, 0.0, 'Stem Separation / Lift')

        # 8. Transfer to Collection Bin (+90 deg rotation)
        self.get_logger().info('[Step 6/7] Transferring to Collection Bin (+90 deg)...')
        self.move_to_joints(1.57, -0.35, 0.65, -0.20, 0.0, 'Collection Bin Drop')

        # 9. Release Fruit into Bin & Return Home
        self.get_logger().info('[Step 7/7] Releasing Fruit into Bin and Returning Home...')
        self.command_gripper(0.0)
        self.detach_fruit()
        self.move_to_joints(0.0, 0.0, 0.0, 0.0, 0.0, 'Home Pose')

        self.get_logger().info('=== Pick-and-Place Cycle Successfully Completed! ===')


def main(args=None):
    rclpy.init(args=args)
    node = AgriculturalHarvestDemo()
    try:
        node.execute_harvest_cycle()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
