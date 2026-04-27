#!/usr/bin/env python3
"""
farm_demo.py  —  Strawberry-Picking Robot Demo Node
====================================================
Performs a two-phase demonstration for the examiners:

  Phase 1 — Drive forward 0.5 m
    Publishes linear velocity on /cmd_vel for a calculated duration,
    then sends a stop command.

  Phase 2 — Picking pose
    Sends position commands to all four arm joints over several steps
    so the motion looks smooth in the simulation.

Usage (after launching the main simulation):
  ros2 run my_robot_bringup farm_demo

Or directly:
  python3 farm_demo.py

Topics published:
  /cmd_vel                  geometry_msgs/Twist   — base movement
  /waist_joint/cmd_pos      std_msgs/Float64      — arm DOF 1
  /shoulder_joint/cmd_pos   std_msgs/Float64      — arm DOF 2
  /elbow_joint/cmd_pos      std_msgs/Float64      — arm DOF 3
  /wrist_joint/cmd_pos      std_msgs/Float64      — arm DOF 4
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64


# ── Demo parameters ────────────────────────────────────────────────────────────
DRIVE_SPEED      = 0.2          # m/s  — comfortable speed for examiners to see
DRIVE_DISTANCE   = 0.5          # m    — as specified
DRIVE_DURATION   = DRIVE_DISTANCE / DRIVE_SPEED   # = 2.5 s

# Picking pose (radians) — arm reaches forward and down toward a mound
# Arm mount is ~0.32 m above ground; total reach is 0.62 m.
# These angles bring the wrist tip to ~0.3 m in front and ~0.05 m above ground.
PICK_WAIST    =  0.0     # face forward (no yaw rotation needed)
PICK_SHOULDER =  0.65    # ~37°  lift upper arm forward and up
PICK_ELBOW    = -1.10    # ~-63° fold forearm sharply downward
PICK_WRIST    = -0.50    # ~-29° tilt wrist toward the ground

POSE_STEPS      = 20     # number of interpolation steps for smooth motion
POSE_STEP_HZ    = 10.0   # steps per second  →  total pose time ≈ 2 s


class FarmDemo(Node):
    def __init__(self):
        super().__init__('farm_demo')

        # Publishers
        self.cmd_vel_pub    = self.create_publisher(Twist,   '/cmd_vel',               10)
        self.waist_pub      = self.create_publisher(Float64, '/waist_joint/cmd_pos',   10)
        self.shoulder_pub   = self.create_publisher(Float64, '/shoulder_joint/cmd_pos',10)
        self.elbow_pub      = self.create_publisher(Float64, '/elbow_joint/cmd_pos',   10)
        self.wrist_pub      = self.create_publisher(Float64, '/wrist_joint/cmd_pos',   10)

        self.get_logger().info('=== Strawberry Farm Demo starting ===')
        self.get_logger().info(f'Phase 1: driving {DRIVE_DISTANCE} m forward at {DRIVE_SPEED} m/s')

        # ── State machine ──────────────────────────────────────────────
        self._phase          = 'drive'
        self._phase2_step    = 0
        self._phase2_started = False

        # Wait 1 s for Gazebo/bridge to stabilise before sending commands
        self._startup_timer = self.create_timer(1.0, self._startup_cb)

    # ── Startup delay ──────────────────────────────────────────────────────────
    def _startup_cb(self):
        self._startup_timer.cancel()
        self._start_drive()

    # ── Phase 1: Drive forward ─────────────────────────────────────────────────
    def _start_drive(self):
        self._drive_timer = self.create_timer(0.05, self._drive_cb)   # 20 Hz
        self._drive_deadline = self.get_clock().now() + Duration(
            seconds=DRIVE_DURATION)

    def _drive_cb(self):
        if self.get_clock().now() < self._drive_deadline:
            msg = Twist()
            msg.linear.x = DRIVE_SPEED
            self.cmd_vel_pub.publish(msg)
        else:
            # Stop the robot
            self.cmd_vel_pub.publish(Twist())   # all-zeros = stop
            self._drive_timer.cancel()
            self.get_logger().info(
                f'Phase 1 complete — drove {DRIVE_DISTANCE} m forward.')
            self.get_logger().info('Phase 2: moving arm to picking pose …')
            # Short pause before moving arm
            self._pause_timer = self.create_timer(0.5, self._start_arm_pose)

    # ── Phase 2: Arm picking pose ──────────────────────────────────────────────
    def _start_arm_pose(self):
        self._pause_timer.cancel()
        self._pose_timer = self.create_timer(1.0 / POSE_STEP_HZ, self._pose_cb)

    def _pose_cb(self):
        step = self._phase2_step
        if step > POSE_STEPS:
            self._pose_timer.cancel()
            self.get_logger().info(
                'Phase 2 complete — arm is in picking pose.')
            self.get_logger().info(
                f'  waist={PICK_WAIST:.2f} rad  '
                f'shoulder={PICK_SHOULDER:.2f} rad  '
                f'elbow={PICK_ELBOW:.2f} rad  '
                f'wrist={PICK_WRIST:.2f} rad')
            self.get_logger().info('=== Demo complete! Press Ctrl+C to exit. ===')
            return

        # Linear interpolation from 0 → target
        t = step / POSE_STEPS          # 0.0 … 1.0
        # Use smooth-step (3t²-2t³) for a nicer motion curve
        t_smooth = t * t * (3.0 - 2.0 * t)

        def lerp(target: float) -> Float64:
            msg = Float64()
            msg.data = target * t_smooth
            return msg

        self.waist_pub.publish(lerp(PICK_WAIST))
        self.shoulder_pub.publish(lerp(PICK_SHOULDER))
        self.elbow_pub.publish(lerp(PICK_ELBOW))
        self.wrist_pub.publish(lerp(PICK_WRIST))

        self._phase2_step += 1


def main(args=None):
    rclpy.init(args=args)
    node = FarmDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
