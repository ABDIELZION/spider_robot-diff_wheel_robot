#!/usr/bin/env python3
"""Publish odometry as the TF transform required by online SLAM."""

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdomTfBroadcaster(Node):
    def __init__(self):
        super().__init__("spider_odom_tf_broadcaster")
        self.broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            Odometry, "/model/spider_robot/odometry", self.publish_transform, 10
        )

    def publish_transform(self, odometry):
        transform = TransformStamped()
        transform.header = odometry.header
        transform.header.frame_id = odometry.header.frame_id or "odom"
        transform.child_frame_id = odometry.child_frame_id or "base_footprint"
        transform.transform.translation.x = odometry.pose.pose.position.x
        transform.transform.translation.y = odometry.pose.pose.position.y
        transform.transform.translation.z = odometry.pose.pose.position.z
        transform.transform.rotation = odometry.pose.pose.orientation
        self.broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTfBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
