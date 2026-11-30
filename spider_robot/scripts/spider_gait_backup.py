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
        self.declare_parameter("goal_tolerance", 0.15)
        self.declare_parameter("turn_gain", 1.5)
        self.period = float(self.get_parameter("period").value)
        self.stance_fraction = float(self.get_parameter("stance_fraction").value)
        self.stride = float(self.get_parameter("stride_angle").value)
        self.lift_hip = float(self.get_parameter("lift_angle").value)
        self.lift_knee = float(self.get_parameter("lift_knee_angle").value)
        self.goal_tolerance = float(self.get_parameter("goal_tolerance").value)
        self.turn_gain = float(self.get_parameter("turn_gain").value)
        # World-frame coordinates for the three checkered flags, visited in order.
        self.flag_destinations = [(-1.0, 0.0), (-2.0, -0.15), (-3.0, -0.30)]
        self.destination_index = 0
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
            "Following the three check-flag destinations; waiting for Gazebo odometry"
        )

    def odometry_callback(self, msg):
        self.pose = msg.pose.pose

    def publish_gait(self):
        if self.pose is None:
            return
        x, y = self.pose.position.x, self.pose.position.y
        while self.destination_index < len(self.flag_destinations):
            target_x, target_y = self.flag_destinations[self.destination_index]
            if math.hypot(target_x - x, target_y - y) <= self.goal_tolerance:
                self.get_logger().info(
                    f"Reached check flag {self.destination_index + 1}/{len(self.flag_destinations)}"
                )
                self.destination_index += 1
                continue
            break
        if self.destination_index >= len(self.flag_destinations):
            for publisher in self.joint_publishers.values():
                msg = Float64()
                msg.data = 0.0
                publisher.publish(msg)
            return
        dx, dy = target_x - x, target_y - y
        q = self.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        heading_error = math.atan2(math.sin(math.atan2(dy, dx) - yaw), math.cos(math.atan2(dy, dx) - yaw))
        turn = max(-1.1, min(1.1, self.turn_gain * heading_error))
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
            targets = (
                coxa * (1.0 + (1.0 if leg.startswith("L") else -1.0) * turn),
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
