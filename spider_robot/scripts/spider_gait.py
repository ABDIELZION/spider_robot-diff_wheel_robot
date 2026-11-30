#!/usr/bin/env python3
"""Open-loop alternating gait for the eight-legged spider robot."""
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64


class SpiderGait(Node):
    def __init__(self):
        super().__init__("spider_gait")
        self.declare_parameter("period", 2.0)
        self.declare_parameter("stance_fraction", 0.65)
        self.declare_parameter("stride_angle", 0.30)
        self.declare_parameter("lift_angle", 0.20)
        self.declare_parameter("lift_knee_angle", 0.30)
        self.declare_parameter("publish_rate", 30.0)
        # World-frame destination, in metres. Gazebo odometry is the feedback source.
        self.declare_parameter("goal_x", 2.0)
        self.declare_parameter("goal_y", 0.0)
        self.declare_parameter("goal_tolerance", 0.15)
        self.declare_parameter("turn_gain", 1.5)
        self.period = float(self.get_parameter("period").value)
        self.stance_fraction = float(self.get_parameter("stance_fraction").value)
        self.stride = float(self.get_parameter("stride_angle").value)
        self.lift_hip = float(self.get_parameter("lift_angle").value)
        self.lift_knee = float(self.get_parameter("lift_knee_angle").value)
        self.goal_x = float(self.get_parameter("goal_x").value)
        self.goal_y = float(self.get_parameter("goal_y").value)
        self.goal_tolerance = float(self.get_parameter("goal_tolerance").value)
        self.turn_gain = float(self.get_parameter("turn_gain").value)
        self.pose = None
        self.create_subscription(Odometry, "/model/spider_robot/odometry", self.odometry_callback, 10)
        rate = float(self.get_parameter("publish_rate").value)
        if self.period <= 0.0 or rate <= 0.0:
            raise ValueError("period and publish_rate must be positive")
        if not 0.0 < self.stance_fraction < 1.0:
            raise ValueError("stance_fraction must be between 0 and 1")

        # Opposite corners move together; the complementary four legs provide support.
        self.phase_offset = {
            "L1": 0.0, "R1": math.pi,
            "L2": math.pi, "R2": 0.0,
            "L3": 0.0, "R3": math.pi,
            "L4": math.pi, "R4": 0.0,
        }
        self.joint_publishers = {
            f"{leg}_joint{joint}": self.create_publisher(
                Float64, f"/model/spider_robot/joint/{leg}_joint{joint}/cmd_pos", 10
            )
            for leg in self.phase_offset for joint in (1, 2, 3)
        }
        self.started_at = self.get_clock().now()
        self.timer = self.create_timer(1.0 / rate, self.publish_gait)
        self.get_logger().info(
            f"Walking toward world goal ({self.goal_x:.2f}, {self.goal_y:.2f}); "
            "waiting for Gazebo odometry"
        )

    def odometry_callback(self, msg):
        self.pose = msg.pose.pose

    def publish_gait(self):
        if self.pose is None:
            return
        x, y = self.pose.position.x, self.pose.position.y
        dx, dy = self.goal_x - x, self.goal_y - y
        distance = math.hypot(dx, dy)
        if distance <= self.goal_tolerance:
            # Stop all joints at their neutral angles once the goal is reached.
            for topic, publisher in self.joint_publishers.items():
                msg = Float64()
                msg.data = 0.0
                publisher.publish(msg)
            return

        q = self.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        heading_error = math.atan2(math.sin(math.atan2(dy, dx) - yaw), math.cos(math.atan2(dy, dx) - yaw))
        # Keep the regular walking cycle, but bias the stride to turn toward the goal.
        turn = max(-0.7, min(0.7, self.turn_gain * heading_error))
        elapsed = (self.get_clock().now() - self.started_at).nanoseconds * 1e-9
        cycle = (elapsed / self.period) % 1.0
        for leg, offset in self.phase_offset.items():
            phase = (cycle + offset / (2.0 * math.pi)) % 1.0
            if phase < self.stance_fraction:
                # Stance: foot planted, leg sweeps backward relative to the body.
                u = phase / self.stance_fraction
                coxa = self.stride * (0.5 - u)
                lift = 0.0
            else:
                # Swing: lift the foot, then return the leg forward.
                u = (phase - self.stance_fraction) / (1.0 - self.stance_fraction)
                coxa = self.stride * (-0.5 + u)
                lift = math.sin(math.pi * u)
            side = 1.0 if leg.startswith("L") else -1.0
            targets = (
                coxa * (1.0 + side * turn),
                self.lift_hip * lift,
                -self.lift_knee * lift,
            )
            for joint, angle in enumerate(targets, start=1):
                msg = Float64()
                msg.data = float(angle)
                self.joint_publishers[f"{leg}_joint{joint}"].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SpiderGait()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
