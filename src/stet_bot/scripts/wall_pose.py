#!/usr/bin/env python3
"""Bound skid-steer drift with opposite walls measured in the known lab."""
from collections import deque
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan


def stamp(message):
    return rclpy.time.Time.from_msg(message.header.stamp).nanoseconds


def centre(ranges, angle_min, angle_increment, yaw):
    # The lab is aligned with odom at spawn. The inside wall faces are at
    # +/-2.90 m. Opposite walls must agree, so a pillar cannot act as a wall.
    angles = yaw + angle_min + np.arange(len(ranges)) * angle_increment
    distances = np.asarray(ranges)
    valid = np.isfinite(distances) & (distances > .29) & (distances < 10.)
    if valid.sum() < 80:
        return None
    rays = np.stack((np.cos(angles[valid]), np.sin(angles[valid])))
    low, high = np.percentile(rays * distances[valid], [2, 98], axis=1)
    if np.any(np.abs(high - low - 5.80) > .055):
        return None
    # LiDAR is 150 mm behind the base origin.
    return -(low + high) / 2 + .15 * np.array([math.cos(yaw), math.sin(yaw)])


class WallPose(Node):
    def __init__(self):
        super().__init__('wall_pose')
        self.history = deque(maxlen=40)
        self.output = self.create_publisher(PoseWithCovarianceStamped, '/wall_pose', 5)
        self.create_subscription(Imu, '/imu', self.imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)

    def imu(self, msg):
        q = msg.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.history.append((stamp(msg), yaw, msg.angular_velocity.z))

    def scan(self, msg):
        if not self.history:
            return
        t = stamp(msg)
        sample, yaw, rate = min(self.history, key=lambda item: abs(item[0]-t))
        dt = (t-sample)*1e-9
        if abs(dt) > .05:
            return
        xy = centre(msg.ranges, msg.angle_min, msg.angle_increment, yaw + dt*rate)
        if xy is None:
            return
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = 'odom'
        pose.pose.pose.orientation.w = 1.
        pose.pose.pose.position.x, pose.pose.pose.position.y = map(float, xy)
        pose.pose.covariance[0] = pose.pose.covariance[7] = .015**2
        self.output.publish(pose)


if __name__ == '__main__':
    rclpy.init()
    node = WallPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
