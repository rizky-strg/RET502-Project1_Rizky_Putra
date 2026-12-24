#!/usr/bin/env python3
"""Pose ground-truth robot dari Gazebo -> PoseStamped di frame `map`.

Input : /sim/gazebo_robot_pose (tf2_msgs/TFMessage dari gz /model/robot/pose)
Output: /robot/pose_gt (PoseStamped, frame map, titik poros roda)
        TF map -> base bila publish_tf=true (mode localization:=ground_truth)

Gazebo world origin = pusat lapangan; map origin = pojok kiri-bawah.
"""

import os
import sys

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from course_lib import Course  # noqa: E402


def clean(name: str) -> str:
    return name.strip().strip('/').replace('::', '/')


class GtPose(Node):
    def __init__(self) -> None:
        super().__init__('gt_pose')
        self.declare_parameter('course_file', '')
        self.declare_parameter('input_topic', '/sim/gazebo_robot_pose')
        self.declare_parameter('robot_entity', 'robot')
        self.declare_parameter('pose_topic', '/robot/pose_gt')
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('base_frame', 'base')
        self.declare_parameter('map_frame', 'map')

        course_file = str(self.get_parameter('course_file').value) or None
        self.course = Course(course_file)
        self.entity = clean(str(self.get_parameter('robot_entity').value))
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.pub = self.create_publisher(PoseStamped, str(self.get_parameter('pose_topic').value), 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(TFMessage, str(self.get_parameter('input_topic').value), self.on_msg, 20)
        self.warned = False
        self.get_logger().info(f'Ground-truth pose aktif (publish_tf={self.publish_tf})')

    def on_msg(self, msg: TFMessage) -> None:
        chosen = None
        for tr in msg.transforms:
            child = clean(tr.child_frame_id)
            if child == self.entity or child.endswith('/' + self.entity):
                if chosen is None or len(child) < len(clean(chosen.child_frame_id)):
                    chosen = tr
        if chosen is None:
            if not self.warned and msg.transforms:
                self.warned = True
                names = ', '.join(clean(t.child_frame_id) for t in msg.transforms[:6])
                self.get_logger().warn(f'Entitas "{self.entity}" tidak ada di pose message: [{names}]')
            return
        t = chosen.transform
        mx, my = self.course.world_to_map(t.translation.x, t.translation.y)
        out = PoseStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.map_frame
        out.pose.position.x, out.pose.position.y = mx, my
        out.pose.orientation = t.rotation
        self.pub.publish(out)
        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header = out.header
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x, tf.transform.translation.y = mx, my
            tf.transform.rotation = t.rotation
            self.tf_broadcaster.sendTransform(tf)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GtPose()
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
