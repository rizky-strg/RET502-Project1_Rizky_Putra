#!/usr/bin/env python3

import math
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, value))


def quaternion_to_yaw(q) -> float:
    sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
    cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(sin_yaw, cos_yaw)


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class CmdVelRealCorrector(Node):
    def __init__(self):
        super().__init__('cmd_vel_real_corrector')

        # Tuning awal robot real.
        self.declare_parameter('linear_scale', 1.0)
        self.declare_parameter('angular_scale', 1.0)
        self.declare_parameter('angular_bias', 0.0)

        # Koreksi AprilTag, awalnya dimatikan.
        self.declare_parameter('enable_apriltag_correction', False)
        self.declare_parameter('longitudinal_kp', 0.35)
        self.declare_parameter('lateral_kp', 1.20)
        self.declare_parameter('yaw_kp', 1.00)

        # Deadband agar robot tidak bergetar.
        self.declare_parameter('position_deadband_m', 0.03)
        self.declare_parameter('yaw_deadband_deg', 5.0)

        # Pengaman.
        self.declare_parameter('max_position_error_m', 0.15)
        self.declare_parameter('max_yaw_error_deg', 35.0)
        self.declare_parameter('max_linear_real_mps', 0.12)
        self.declare_parameter('max_angular_real_rps', 0.8)
        self.declare_parameter('pose_timeout_s', 0.7)

        self.sim_pose: Optional[PoseStamped] = None
        self.real_pose: Optional[PoseStamped] = None
        self.vision_ok = False

        self.last_sim_pose_time = 0.0
        self.last_real_pose_time = 0.0

        self.gz_pub = self.create_publisher(
            Twist,
            '/cmd_vel_gz',
            10,
        )

        self.real_pub = self.create_publisher(
            Twist,
            '/cmd_vel_real',
            10,
        )

        self.error_pub = self.create_publisher(
            String,
            '/real_sync/status',
            10,
        )

        self.create_subscription(
            Twist,
            '/cmd_vel_nav',
            self.command_callback,
            10,
        )

        self.create_subscription(
            PoseStamped,
            '/sim/robot_pose',
            self.sim_pose_callback,
            10,
        )

        self.create_subscription(
            PoseStamped,
            '/vision/robot_pose',
            self.real_pose_callback,
            10,
        )

        self.create_subscription(
            Bool,
            '/vision/status',
            self.vision_status_callback,
            10,
        )

        self.watchdog_timer = self.create_timer(
            0.1,
            self.watchdog,
        )

        self.last_command_time = 0.0

        self.get_logger().info(
            'Command splitter aktif. '
            'Gazebo tidak dikoreksi. '
            'Robot real memakai tuning dan koreksi opsional.'
        )

    def sim_pose_callback(self, msg: PoseStamped):
        self.sim_pose = msg
        self.last_sim_pose_time = time.monotonic()

    def real_pose_callback(self, msg: PoseStamped):
        self.real_pose = msg
        self.last_real_pose_time = time.monotonic()

    def vision_status_callback(self, msg: Bool):
        self.vision_ok = bool(msg.data)

    def poses_valid(self) -> bool:
        if not self.vision_ok:
            return False

        if self.sim_pose is None or self.real_pose is None:
            return False

        timeout = float(
            self.get_parameter('pose_timeout_s').value
        )

        now = time.monotonic()

        if now - self.last_sim_pose_time > timeout:
            return False

        if now - self.last_real_pose_time > timeout:
            return False

        return True

    def calculate_error(self):
        sim_x = self.sim_pose.pose.position.x
        sim_y = self.sim_pose.pose.position.y
        sim_yaw = quaternion_to_yaw(
            self.sim_pose.pose.orientation
        )

        real_x = self.real_pose.pose.position.x
        real_y = self.real_pose.pose.position.y
        real_yaw = quaternion_to_yaw(
            self.real_pose.pose.orientation
        )

        # Posisi Gazebo dianggap target yang harus diikuti robot real.
        dx = sim_x - real_x
        dy = sim_y - real_y

        # Ubah error dunia menjadi frame robot real.
        cos_yaw = math.cos(real_yaw)
        sin_yaw = math.sin(real_yaw)

        longitudinal_error = (
            cos_yaw * dx
            + sin_yaw * dy
        )

        lateral_error = (
            -sin_yaw * dx
            + cos_yaw * dy
        )

        yaw_error = wrap_angle(sim_yaw - real_yaw)
        distance_error = math.hypot(dx, dy)

        return (
            longitudinal_error,
            lateral_error,
            yaw_error,
            distance_error,
        )

    def command_callback(self, nav_cmd: Twist):
        self.last_command_time = time.monotonic()

        # Gazebo selalu menerima command asli.
        gazebo_cmd = Twist()
        gazebo_cmd.linear.x = nav_cmd.linear.x
        gazebo_cmd.linear.y = nav_cmd.linear.y
        gazebo_cmd.linear.z = nav_cmd.linear.z
        gazebo_cmd.angular.x = nav_cmd.angular.x
        gazebo_cmd.angular.y = nav_cmd.angular.y
        gazebo_cmd.angular.z = nav_cmd.angular.z

        self.gz_pub.publish(gazebo_cmd)

        linear_scale = float(
            self.get_parameter('linear_scale').value
        )

        angular_scale = float(
            self.get_parameter('angular_scale').value
        )

        angular_bias = float(
            self.get_parameter('angular_bias').value
        )

        real_linear = nav_cmd.linear.x * linear_scale
        real_angular = (
            nav_cmd.angular.z * angular_scale
            + angular_bias
        )

        correction_enabled = bool(
            self.get_parameter(
                'enable_apriltag_correction'
            ).value
        )

        status = 'TUNING ONLY'

        if correction_enabled:
            if not self.poses_valid():
                self.real_pub.publish(Twist())
                self.error_pub.publish(
                    String(data='STOP: POSE INVALID')
                )
                return

            (
                longitudinal_error,
                lateral_error,
                yaw_error,
                distance_error,
            ) = self.calculate_error()

            max_position_error = float(
                self.get_parameter(
                    'max_position_error_m'
                ).value
            )

            max_yaw_error = math.radians(
                float(
                    self.get_parameter(
                        'max_yaw_error_deg'
                    ).value
                )
            )

            # Bila selisih terlalu besar, jangan teleport Gazebo.
            # Robot real dihentikan agar dapat ditata ulang.
            if (
                distance_error > max_position_error
                or abs(yaw_error) > max_yaw_error
            ):
                self.real_pub.publish(Twist())

                self.error_pub.publish(
                    String(
                        data=(
                            'SAFETY STOP | '
                            f'position={distance_error:.3f} m | '
                            f'yaw={math.degrees(yaw_error):.1f} deg'
                        )
                    )
                )
                return

            position_deadband = float(
                self.get_parameter(
                    'position_deadband_m'
                ).value
            )

            yaw_deadband = math.radians(
                float(
                    self.get_parameter(
                        'yaw_deadband_deg'
                    ).value
                )
            )

            if abs(longitudinal_error) < position_deadband:
                longitudinal_error = 0.0

            if abs(lateral_error) < position_deadband:
                lateral_error = 0.0

            if abs(yaw_error) < yaw_deadband:
                yaw_error = 0.0

            longitudinal_kp = float(
                self.get_parameter(
                    'longitudinal_kp'
                ).value
            )

            lateral_kp = float(
                self.get_parameter(
                    'lateral_kp'
                ).value
            )

            yaw_kp = float(
                self.get_parameter(
                    'yaw_kp'
                ).value
            )

            real_linear += (
                longitudinal_kp
                * longitudinal_error
            )

            real_angular += (
                lateral_kp * lateral_error
                + yaw_kp * yaw_error
            )

            status = (
                f'CORRECTING | '
                f'position={distance_error:.3f} m | '
                f'yaw={math.degrees(yaw_error):.1f} deg'
            )

        max_linear = float(
            self.get_parameter(
                'max_linear_real_mps'
            ).value
        )

        max_angular = float(
            self.get_parameter(
                'max_angular_real_rps'
            ).value
        )

        real_cmd = Twist()
        real_cmd.linear.x = clamp(
            real_linear,
            -max_linear,
            max_linear,
        )

        real_cmd.angular.z = clamp(
            real_angular,
            -max_angular,
            max_angular,
        )

        self.real_pub.publish(real_cmd)
        self.error_pub.publish(String(data=status))

    def watchdog(self):
        if self.last_command_time == 0.0:
            return

        if time.monotonic() - self.last_command_time > 0.5:
            stop = Twist()
            self.gz_pub.publish(stop)
            self.real_pub.publish(stop)
            self.last_command_time = 0.0

    def destroy_node(self):
        stop = Twist()
        self.gz_pub.publish(stop)
        self.real_pub.publish(stop)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelRealCorrector()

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
