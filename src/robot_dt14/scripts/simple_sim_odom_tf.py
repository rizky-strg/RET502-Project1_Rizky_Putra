#!/usr/bin/env python3
"""Publish odom -> base directly from Gazebo differential-drive odometry."""

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class SimpleSimOdomTf(Node):
    def __init__(self) -> None:
        super().__init__('simple_sim_odom_tf')
        self.declare_parameter('odom_topic', '/sim/odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base')
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(
            Odometry,
            str(self.get_parameter('odom_topic').value),
            self.callback,
            30,
        )

    def callback(self, msg: Odometry) -> None:
        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = str(self.get_parameter('odom_frame').value)
        tf.child_frame_id = str(self.get_parameter('base_frame').value)
        tf.transform.translation.x = msg.pose.pose.position.x
        tf.transform.translation.y = msg.pose.pose.position.y
        tf.transform.translation.z = msg.pose.pose.position.z
        tf.transform.rotation = msg.pose.pose.orientation
        self.broadcaster.sendTransform(tf)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimpleSimOdomTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
