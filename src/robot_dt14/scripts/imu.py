#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
import math

class ImuYawNode(Node):

    def __init__(self):

        super().__init__('imu_yaw_node')

        self.create_subscription(
            Imu,
            '/imu',
            self.imu_callback,
            10
        )

        self.yaw_pub=self.create_publisher(
            Float32,
            '/imu_yaw',
            10
        )

        self.get_logger().info(
            'IMU Yaw Node Aktif'
        )

    def imu_callback(self,msg):

        qx=msg.orientation.x
        qy=msg.orientation.y
        qz=msg.orientation.z
        qw=msg.orientation.w

        siny_cosp=2.0*(qw*qz + qx*qy)

        cosy_cosp=1.0-2.0*(qy*qy + qz*qz)

        yaw=math.atan2(
            siny_cosp,
            cosy_cosp
        )

        yaw_deg=math.degrees(
            yaw
        )

        yaw_msg=Float32()

        yaw_msg.data=float(
            yaw_deg
        )

        self.yaw_pub.publish(
            yaw_msg
        )

def main(args=None):

    rclpy.init(args=args)

    node=ImuYawNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()

if __name__=='__main__':

    main()