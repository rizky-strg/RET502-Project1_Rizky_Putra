#!/usr/bin/env python3
"""Align Gazebo odometry to the physical map and publish simulation TF.

Gazebo DiffDrive odometry may be relative to its own start frame. This node uses
one initial physical AprilTag pose and the matching simulation odometry sample to
calculate map -> odom, then publishes odom -> base from /sim/odom.
"""

import math
import time
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class SimOdomTf(Node):
    def __init__(self) -> None:
        super().__init__('sim_odom_tf')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base')
        self.declare_parameter('alignment_delay_s', 4.0)

        self.broadcaster = TransformBroadcaster(self)
        self.actual_pose: Optional[PoseStamped] = None
        self.map_to_odom: Optional[Tuple[float, float, float]] = None
        self.started_at = time.monotonic()

        self.create_subscription(PoseStamped, '/vision/robot_pose', self.actual_callback, 10)
        self.create_subscription(Odometry, '/sim/odom', self.odom_callback, 20)
        self.get_logger().info('Menunggu pose aktual dan odometry Gazebo untuk alignment TF')

    def actual_callback(self, msg: PoseStamped) -> None:
        self.actual_pose = msg

    def initialize_alignment(self, odom: Odometry) -> None:
        if self.actual_pose is None or self.map_to_odom is not None:
            return
        if time.monotonic() - self.started_at < float(self.get_parameter('alignment_delay_s').value):
            return

        actual = self.actual_pose.pose
        simulated = odom.pose.pose
        map_yaw = yaw_from_quaternion(
            actual.orientation.x,
            actual.orientation.y,
            actual.orientation.z,
            actual.orientation.w,
        )
        odom_yaw = yaw_from_quaternion(
            simulated.orientation.x,
            simulated.orientation.y,
            simulated.orientation.z,
            simulated.orientation.w,
        )
        yaw = math.atan2(math.sin(map_yaw - odom_yaw), math.cos(map_yaw - odom_yaw))
        c, s = math.cos(yaw), math.sin(yaw)
        rotated_x = c * simulated.position.x - s * simulated.position.y
        rotated_y = s * simulated.position.x + c * simulated.position.y
        tx = actual.position.x - rotated_x
        ty = actual.position.y - rotated_y
        self.map_to_odom = (tx, ty, yaw)
        self.get_logger().info(
            f'TF simulation aligned: map->odom x={tx:.3f}, y={ty:.3f}, yaw={math.degrees(yaw):.1f} deg'
        )

    def odom_callback(self, msg: Odometry) -> None:
        self.initialize_alignment(msg)
        stamp = msg.header.stamp

        if self.map_to_odom is not None:
            tx, ty, yaw = self.map_to_odom
            map_tf = TransformStamped()
            map_tf.header.stamp = stamp
            map_tf.header.frame_id = str(self.get_parameter('map_frame').value)
            map_tf.child_frame_id = str(self.get_parameter('odom_frame').value)
            map_tf.transform.translation.x = tx
            map_tf.transform.translation.y = ty
            map_tf.transform.translation.z = 0.0
            map_tf.transform.rotation.z = math.sin(yaw * 0.5)
            map_tf.transform.rotation.w = math.cos(yaw * 0.5)
            self.broadcaster.sendTransform(map_tf)

        base_tf = TransformStamped()
        base_tf.header.stamp = stamp
        base_tf.header.frame_id = str(self.get_parameter('odom_frame').value)
        base_tf.child_frame_id = str(self.get_parameter('base_frame').value)
        base_tf.transform.translation.x = msg.pose.pose.position.x
        base_tf.transform.translation.y = msg.pose.pose.position.y
        base_tf.transform.translation.z = msg.pose.pose.position.z
        base_tf.transform.rotation = msg.pose.pose.orientation
        self.broadcaster.sendTransform(base_tf)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimOdomTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
