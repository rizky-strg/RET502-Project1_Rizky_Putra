#!/usr/bin/env python3
"""Publish one authoritative robot pose from Gazebo's actual world pose.

The Gazebo world origin is the arena centre. Vision / map coordinates start at
its bottom-left, so the conversion is only a fixed translation. The same pose
is used by the planner, controller, RViz RobotModel, and TF. This avoids drift,
alignment races, and competing robot transforms.
"""

import math
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster


def clean_frame(value: str) -> str:
    return value.strip().strip('/').replace('::', '/')


def yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class GazeboGroundTruthPose(Node):
    def __init__(self) -> None:
        super().__init__('gazebo_ground_truth_pose')

        self.declare_parameter('input_topic', '/sim/gazebo_robot_pose')
        self.declare_parameter('robot_entity', 'robot')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base')
        self.declare_parameter('gazebo_origin_x', -0.90)
        self.declare_parameter('gazebo_origin_y', -0.65)
        self.declare_parameter('pose_z', 0.0)
        self.declare_parameter('publish_tf', True)

        self.robot_entity = clean_frame(
            str(self.get_parameter('robot_entity').value)
        )
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.origin_x = float(self.get_parameter('gazebo_origin_x').value)
        self.origin_y = float(self.get_parameter('gazebo_origin_y').value)
        self.pose_z = float(self.get_parameter('pose_z').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)

        self.pose_pub = self.create_publisher(
            PoseStamped, '/sim/robot_pose', 20
        )
        self.odom_pub = self.create_publisher(
            Odometry, '/sim/ground_truth_odom', 20
        )
        self.tf_broadcaster = TransformBroadcaster(self)

        self.last_pose: Optional[tuple[float, float, float, float]] = None
        self.last_match_time = time.monotonic()
        self.last_warning_time = 0.0

        self.create_subscription(
            TFMessage,
            str(self.get_parameter('input_topic').value),
            self.pose_callback,
            20,
        )

        self.get_logger().info(
            'Ground-truth aktif: /sim/gazebo_robot_pose -> '
            '/sim/robot_pose' + (' + TF map->base' if self.publish_tf else ' (TF disabled)')
        )

    def is_robot_transform(self, transform: TransformStamped) -> bool:
        child = clean_frame(transform.child_frame_id)
        if not child:
            return False

        parts = [part for part in child.split('/') if part]
        return (
            child == self.robot_entity
            or (parts and parts[-1] == self.robot_entity)
            or child.endswith('/' + self.robot_entity)
        )

    def choose_robot_transform(
        self, message: TFMessage
    ) -> Optional[TransformStamped]:
        matches = [
            transform
            for transform in message.transforms
            if self.is_robot_transform(transform)
        ]
        if not matches:
            return None

        # Prefer an exact model-frame name over nested links.
        matches.sort(
            key=lambda transform: (
                clean_frame(transform.child_frame_id) != self.robot_entity,
                len(clean_frame(transform.child_frame_id)),
            )
        )
        return matches[0]

    def pose_callback(self, message: TFMessage) -> None:
        transform = self.choose_robot_transform(message)
        if transform is None:
            now = time.monotonic()
            if now - self.last_warning_time >= 5.0:
                examples = ', '.join(
                    clean_frame(item.child_frame_id)
                    for item in message.transforms[:8]
                )
                self.get_logger().warn(
                    f'Model "{self.robot_entity}" belum ditemukan. '
                    f'Frame terlihat: [{examples}]'
                )
                self.last_warning_time = now
            return

        stamp = transform.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()

        gz_x = float(transform.transform.translation.x)
        gz_y = float(transform.transform.translation.y)
        map_x = gz_x - self.origin_x
        map_y = gz_y - self.origin_y
        yaw = yaw_from_quaternion(transform.transform.rotation)

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.map_frame
        pose.pose.position.x = map_x
        pose.pose.position.y = map_y
        pose.pose.position.z = self.pose_z
        pose.pose.orientation = transform.transform.rotation
        self.pose_pub.publish(pose)

        now_seconds = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        vx = 0.0
        vy = 0.0
        wz = 0.0
        if self.last_pose is not None:
            last_x, last_y, last_yaw, last_time = self.last_pose
            dt = now_seconds - last_time
            if 0.001 < dt < 1.0:
                world_vx = (map_x - last_x) / dt
                world_vy = (map_y - last_y) / dt
                vx = world_vx * math.cos(yaw) + world_vy * math.sin(yaw)
                vy = -world_vx * math.sin(yaw) + world_vy * math.cos(yaw)
                angle_delta = math.atan2(
                    math.sin(yaw - last_yaw),
                    math.cos(yaw - last_yaw),
                )
                wz = angle_delta / dt
        self.last_pose = (map_x, map_y, yaw, now_seconds)

        odom = Odometry()
        odom.header = pose.header
        odom.child_frame_id = self.base_frame
        odom.pose.pose = pose.pose
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header = pose.header
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = map_x
        tf.transform.translation.y = map_y
        tf.transform.translation.z = self.pose_z
        tf.transform.rotation = pose.pose.orientation
        if self.publish_tf:
            self.tf_broadcaster.sendTransform(tf)
        self.last_match_time = time.monotonic()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GazeboGroundTruthPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
