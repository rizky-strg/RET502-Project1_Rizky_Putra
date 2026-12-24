#!/usr/bin/env python3
"""Digital Twin Gazebo Follower untuk coast_guard_sim.

Menggerakkan robot Gazebo (/cmd_vel_gz) secara halus mengikuti robot fisik (/robot/pose_aruco)
menggunakan feed-forward dari /cmd_vel ditambah koreksi posisi & orientasi terhadap /robot/pose_gt.
"""

import math
import os
import sys
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from course_lib import clamp, wrap, yaw_from_quat  # noqa: E402


def yaw_from_pose(msg: PoseStamped) -> float:
    q = msg.pose.orientation
    return yaw_from_quat(q.x, q.y, q.z, q.w)


class GzTwinFollower(Node):
    def __init__(self) -> None:
        super().__init__('gz_twin_follower')
        self.declare_parameter('real_pose_topic', '/robot/pose_aruco')
        self.declare_parameter('sim_pose_topic', '/robot/pose_gt')
        self.declare_parameter('real_cmd_topic', '/cmd_vel')
        self.declare_parameter('gz_cmd_topic', '/cmd_vel_gz')

        self.declare_parameter('control_rate_hz', 30.0)
        self.declare_parameter('real_pose_timeout_s', 0.80)
        self.declare_parameter('sim_pose_timeout_s', 0.80)
        self.declare_parameter('real_cmd_timeout_s', 0.40)

        self.declare_parameter('feedforward_linear_scale', 1.05)
        self.declare_parameter('feedforward_angular_scale', 1.05)

        self.declare_parameter('linear_correction_kp', 3.60)
        self.declare_parameter('heading_correction_kp', 3.80)
        self.declare_parameter('yaw_correction_kp', 2.20)

        self.declare_parameter('max_linear_correction_mps', 0.45)
        self.declare_parameter('max_angular_correction_rps', 2.80)

        self.declare_parameter('max_linear_mps', 0.50)
        self.declare_parameter('max_angular_rps', 3.50)

        self.declare_parameter('position_deadband_m', 0.012)
        self.declare_parameter('yaw_deadband_deg', 2.5)
        self.declare_parameter('drive_heading_limit_deg', 70.0)

        self.declare_parameter('max_linear_accel_mps2', 3.50)
        self.declare_parameter('max_angular_accel_rps2', 12.00)

        self.real_pose: Optional[PoseStamped] = None
        self.sim_pose: Optional[PoseStamped] = None
        self.real_cmd = Twist()

        self.last_real_pose_rx = 0.0
        self.last_sim_pose_rx = 0.0
        self.last_real_cmd_rx = 0.0
        self.last_control_time = time.monotonic()

        self.current_linear = 0.0
        self.current_angular = 0.0

        self.create_subscription(
            PoseStamped, str(self.get_parameter('real_pose_topic').value), self.on_real_pose, 20)
        self.create_subscription(
            PoseStamped, str(self.get_parameter('sim_pose_topic').value), self.on_sim_pose, 20)
        self.create_subscription(
            Twist, str(self.get_parameter('real_cmd_topic').value), self.on_real_cmd, 20)

        self.cmd_pub = self.create_publisher(
            Twist, str(self.get_parameter('gz_cmd_topic').value), 20)
        self.status_pub = self.create_publisher(String, '/digital_twin/follower_status', 10)

        rate = max(5.0, float(self.get_parameter('control_rate_hz').value))
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(1.0 / rate, self.control_loop, clock=self.wall_clock)
        self.get_logger().info('Gazebo Digital Twin Follower aktif.')

    def on_real_pose(self, msg: PoseStamped) -> None:
        self.real_pose = msg
        self.last_real_pose_rx = time.monotonic()

    def on_sim_pose(self, msg: PoseStamped) -> None:
        self.sim_pose = msg
        self.last_sim_pose_rx = time.monotonic()

    def on_real_cmd(self, msg: Twist) -> None:
        self.real_cmd = msg
        self.last_real_cmd_rx = time.monotonic()

    @staticmethod
    def move_toward(cur: float, tgt: float, step: float) -> float:
        if tgt > cur:
            return min(cur + step, tgt)
        if tgt < cur:
            return max(cur - step, tgt)
        return cur

    def publish_stop(self, reason: str) -> None:
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.cmd_pub.publish(Twist())
        self.status_pub.publish(String(data=reason))

    def poses_fresh(self, now: float) -> bool:
        if self.real_pose is None or self.sim_pose is None:
            return False
        return (
            (now - self.last_real_pose_rx) <= float(self.get_parameter('real_pose_timeout_s').value)
            and (now - self.last_sim_pose_rx) <= float(self.get_parameter('sim_pose_timeout_s').value)
        )

    def control_loop(self) -> None:
        now = time.monotonic()
        dt = clamp(now - self.last_control_time, 0.001, 0.20)
        self.last_control_time = now

        if not self.poses_fresh(now):
            self.publish_stop('STOP | MENUNGGU POSE FISIK / GAZEBO')
            return

        assert self.real_pose is not None and self.sim_pose is not None
        rx = float(self.real_pose.pose.position.x)
        ry = float(self.real_pose.pose.position.y)
        ryaw = yaw_from_pose(self.real_pose)

        sx = float(self.sim_pose.pose.position.x)
        sy = float(self.sim_pose.pose.position.y)
        syaw = yaw_from_pose(self.sim_pose)

        dx, dy = rx - sx, ry - sy
        dist = math.hypot(dx, dy)
        target_heading = math.atan2(dy, dx) if dist > 1e-6 else ryaw
        heading_err = wrap(target_heading - syaw)
        yaw_err = wrap(ryaw - syaw)

        cmd_fresh = (now - self.last_real_cmd_rx) <= float(self.get_parameter('real_cmd_timeout_s').value)
        if cmd_fresh:
            ff_lin = float(self.get_parameter('feedforward_linear_scale').value) * float(self.real_cmd.linear.x)
            ff_ang = float(self.get_parameter('feedforward_angular_scale').value) * float(self.real_cmd.angular.z)
        else:
            ff_lin, ff_ang = 0.0, 0.0

        pos_db = float(self.get_parameter('position_deadband_m').value)
        yaw_db = math.radians(float(self.get_parameter('yaw_deadband_deg').value))
        drive_lim = math.radians(float(self.get_parameter('drive_heading_limit_deg').value))

        lin_corr, ang_corr = 0.0, 0.0
        state = 'MATCHED'

        if dist > pos_db:
            max_lin_c = float(self.get_parameter('max_linear_correction_mps').value)
            max_ang_c = float(self.get_parameter('max_angular_correction_rps').value)
            lin_corr = clamp(float(self.get_parameter('linear_correction_kp').value) * dist, 0.0, max_lin_c)
            if abs(heading_err) >= drive_lim:
                lin_corr = 0.0
                state = 'CATCH-UP ALIGN'
            else:
                lin_corr *= max(0.20, math.cos(heading_err))
                state = 'CATCH-UP DRIVE'

            ang_corr = clamp(
                float(self.get_parameter('heading_correction_kp').value) * heading_err
                + 0.25 * float(self.get_parameter('yaw_correction_kp').value) * yaw_err,
                -max_ang_c, max_ang_c)
        elif abs(yaw_err) > yaw_db:
            max_ang_c = float(self.get_parameter('max_angular_correction_rps').value)
            ang_corr = clamp(float(self.get_parameter('yaw_correction_kp').value) * yaw_err, -max_ang_c, max_ang_c)
            state = 'MATCHING YAW'

        tgt_lin = clamp(max(0.0, ff_lin + lin_corr), 0.0, float(self.get_parameter('max_linear_mps').value))
        tgt_ang = clamp(ff_ang + ang_corr, -float(self.get_parameter('max_angular_rps').value),
                        float(self.get_parameter('max_angular_rps').value))

        lin_step = float(self.get_parameter('max_linear_accel_mps2').value) * dt
        ang_step = float(self.get_parameter('max_angular_accel_rps2').value) * dt
        self.current_linear = self.move_toward(self.current_linear, tgt_lin, lin_step)
        self.current_angular = self.move_toward(self.current_angular, tgt_ang, ang_step)

        out = Twist()
        out.linear.x = self.current_linear
        out.angular.z = self.current_angular
        self.cmd_pub.publish(out)
        self.status_pub.publish(String(
            data=f'{state} | lag={dist:.3f}m | cmd=({out.linear.x:.2f},{out.angular.z:.2f})'))

    def destroy_node(self) -> bool:
        try:
            if rclpy.ok():
                self.cmd_pub.publish(Twist())
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GzTwinFollower()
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
