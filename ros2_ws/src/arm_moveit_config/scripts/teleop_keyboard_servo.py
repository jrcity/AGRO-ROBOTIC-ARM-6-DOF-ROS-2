#!/usr/bin/env python3
"""
Keyboard Teleoperation Node for MoveIt Servo Cartesian Jogging.
Publishes real-time TwistStamped velocity commands to /servo_node/delta_twist_cmds.

Key Controls:
  [W] / [S] : Forward / Backward (+X / -X)
  [A] / [D] : Left / Right       (+Y / -Y)
  [R] / [F] : Up / Down          (+Z / -Z)
  [Q] / [E] : Yaw CCW / CW       (+Rz / -Rz)
  [SPACE]   : Instant Stop (Zero velocity)
  [CTRL+C]  : Quit
"""

import sys
import select
import termios
import tty
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped


USAGE_TEXT = """
======================================================
  6-DOF ARM MOVEIT SERVO CARTESIAN KEYBOARD TELEOP
======================================================
  Linear Controls:
        [W] (+X Forward)
  [A] (-Y)    [D] (+Y)
        [S] (-X Backward)

  Vertical: [R] (+Z Up)    |  [F] (-Z Down)
  Rotation: [Q] (+Yaw CCW) |  [E] (-Yaw CW)
  Halt:     [SPACE] Stop

  Press [Ctrl+C] to exit.
------------------------------------------------------
"""

LIN_STEP = 0.04   # m/s (40 mm/s)
ANG_STEP = 0.25   # rad/s (~15 deg/s)


def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.05)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, settings)
    return key


class KeyboardServoTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_servo_teleop')
        self.pub = self.create_publisher(TwistStamped, '/servo_node/delta_twist_cmds', 10)
        self.timer = self.create_timer(0.05, self.publish_twist) # 20 Hz publish loop

        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.wz = 0.0
        self.settings = termios.tcgetattr(sys.stdin)
        print(USAGE_TEXT)

    def publish_twist(self):
        key = get_key(self.settings)

        if key in ['w', 'W']:
            self.vx = LIN_STEP
        elif key in ['s', 'S']:
            self.vx = -LIN_STEP
        elif key in ['a', 'A']:
            self.vy = LIN_STEP
        elif key in ['d', 'D']:
            self.vy = -LIN_STEP
        elif key in ['r', 'R']:
            self.vz = LIN_STEP
        elif key in ['f', 'F']:
            self.vz = -LIN_STEP
        elif key in ['q', 'Q']:
            self.wz = ANG_STEP
        elif key in ['e', 'E']:
            self.wz = -ANG_STEP
        elif key == ' ':
            self.vx = self.vy = self.vz = self.wz = 0.0
        elif key == '\x03': # CTRL+C
            raise KeyboardInterrupt

        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = self.vx
        msg.twist.linear.y = self.vy
        msg.twist.linear.z = self.vz
        msg.twist.angular.z = self.wz

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardServoTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Stop robot before exiting
        stop_msg = TwistStamped()
        stop_msg.header.stamp = node.get_clock().now().to_msg()
        stop_msg.header.frame_id = 'base_link'
        node.pub.publish(stop_msg)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
