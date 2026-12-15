#!/usr/bin/env python3
"""Publish one test trajectory for the right arm to /joint_trajectory.

The second point is deliberately fast, so the executor has to stretch it.
"""
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = [f"RF_J{i}" for i in range(1, 7)]
HOME = [0.5, 0.0, 0.0, 1.0, 0.0, 0.0]
TARGET = [0.2, -0.4, 0.3, 1.6, 0.5, -0.3]


def main():
    rclpy.init()
    node = Node("send_test_trajectory")
    pub = node.create_publisher(JointTrajectory, "/joint_trajectory",
                                QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    msg = JointTrajectory()
    msg.joint_names = JOINTS
    for t, q in ((0.0, HOME), (0.3, TARGET)):
        p = JointTrajectoryPoint()
        p.positions = q
        p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
        msg.points.append(p)
    # Wait for the executor to subscribe before publishing.
    for _ in range(50):
        if pub.get_subscription_count() > 0:
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    pub.publish(msg)
    node.get_logger().info("Test trajectory published")
    rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
