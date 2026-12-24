#!/usr/bin/env python3
# Low-lag Gazebo follower.
# The latest AprilTag pose is the target. /cmd_vel_real is used as feed-forward,
# while pose error is used only as a fast correction. No breadcrumb backlog.

import math
import time
from typing import Optional

import rclpy
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from std_msgs.msg import String


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, value))


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_pose(message: PoseStamped) -> float:
    q = message.pose.orientation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class GazeboRealFollower(Node):
    def __init__(self) -> None:
        super().__init__('gazebo_real_follower')

        self.declare_parameter('control_rate_hz', 30.0)
        self.declare_parameter('real_pose_timeout_s', 0.70)
        self.declare_parameter('sim_pose_timeout_s', 0.70)
        self.declare_parameter('real_cmd_timeout_s', 0.35)

        self.declare_parameter('feedforward_linear_scale', 1.00)
        self.declare_parameter('feedforward_angular_scale', 1.00)

        self.declare_parameter('linear_correction_kp', 3.00)
        self.declare_parameter('heading_correction_kp', 3.20)
        self.declare_parameter('yaw_correction_kp', 1.80)

        self.declare_parameter('max_linear_correction_mps', 0.25)
        self.declare_parameter('max_angular_correction_rps', 1.60)

        self.declare_parameter('max_linear_mps', 0.35)
        self.declare_parameter('max_angular_rps', 2.50)

        self.declare_parameter('position_deadband_m', 0.010)
        self.declare_parameter('yaw_deadband_deg', 2.0)
        self.declare_parameter('drive_heading_limit_deg', 70.0)

        self.declare_parameter('max_linear_accel_mps2', 2.00)
        self.declare_parameter('max_angular_accel_rps2', 8.00)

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
            PoseStamped,
            '/vision/robot_pose',
            self.real_pose_callback,
            20,
        )
        self.create_subscription(
            PoseStamped,
            '/sim/robot_pose',
            self.sim_pose_callback,
            20,
        )
        self.create_subscription(
            Twist,
            '/cmd_vel_real',
            self.real_cmd_callback,
            20,
        )

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_gz', 20)
        self.status_pub = self.create_publisher(
            String,
            '/digital_twin/follower_status',
            10,
        )

        rate = max(1.0, float(self.get_parameter('control_rate_hz').value))
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(
            1.0 / rate,
            self.control_loop,
            clock=self.wall_clock,
        )

        self.get_logger().info(
            'Gazebo realtime follower aktif: latest pose + cmd_vel feed-forward.'
        )

    def real_pose_callback(self, message: PoseStamped) -> None:
        self.real_pose = message
        self.last_real_pose_rx = time.monotonic()

    def sim_pose_callback(self, message: PoseStamped) -> None:
        self.sim_pose = message
        self.last_sim_pose_rx = time.monotonic()

    def real_cmd_callback(self, message: Twist) -> None:
        self.real_cmd = message
        self.last_real_cmd_rx = time.monotonic()

    @staticmethod
    def move_toward(
        current: float,
        target: float,
        maximum_step: float,
    ) -> float:
        if target > current:
            return min(current + maximum_step, target)
        if target < current:
            return max(current - maximum_step, target)
        return current

    def publish_stop(self, reason: str) -> None:
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.cmd_pub.publish(Twist())
        self.status_pub.publish(String(data=reason))

    def poses_fresh(self, now: float) -> bool:
        if self.real_pose is None or self.sim_pose is None:
            return False

        return (
            now - self.last_real_pose_rx
            <= float(self.get_parameter('real_pose_timeout_s').value)
            and now - self.last_sim_pose_rx
            <= float(self.get_parameter('sim_pose_timeout_s').value)
        )

    def control_loop(self) -> None:
        now = time.monotonic()
        dt = clamp(now - self.last_control_time, 0.001, 0.20)
        self.last_control_time = now

        if not self.poses_fresh(now):
            self.publish_stop('STOP | REAL OR GAZEBO POSE LOST')
            return

        assert self.real_pose is not None
        assert self.sim_pose is not None

        real_x = float(self.real_pose.pose.position.x)
        real_y = float(self.real_pose.pose.position.y)
        real_yaw = yaw_from_pose(self.real_pose)

        sim_x = float(self.sim_pose.pose.position.x)
        sim_y = float(self.sim_pose.pose.position.y)
        sim_yaw = yaw_from_pose(self.sim_pose)

        dx = real_x - sim_x
        dy = real_y - sim_y
        distance = math.hypot(dx, dy)

        target_heading = (
            math.atan2(dy, dx)
            if distance > 1.0e-6
            else real_yaw
        )
        heading_error = wrap_angle(target_heading - sim_yaw)
        yaw_error = wrap_angle(real_yaw - sim_yaw)

        cmd_fresh = (
            now - self.last_real_cmd_rx
            <= float(self.get_parameter('real_cmd_timeout_s').value)
        )

        if cmd_fresh:
            ff_linear = (
                float(self.get_parameter('feedforward_linear_scale').value)
                * float(self.real_cmd.linear.x)
            )
            ff_angular = (
                float(self.get_parameter('feedforward_angular_scale').value)
                * float(self.real_cmd.angular.z)
            )
        else:
            ff_linear = 0.0
            ff_angular = 0.0

        position_deadband = float(
            self.get_parameter('position_deadband_m').value
        )
        yaw_deadband = math.radians(
            float(self.get_parameter('yaw_deadband_deg').value)
        )
        drive_heading_limit = math.radians(
            float(self.get_parameter('drive_heading_limit_deg').value)
        )

        linear_correction = 0.0
        angular_correction = 0.0
        state = 'MATCHED'

        if distance > position_deadband:
            linear_correction = clamp(
                float(
                    self.get_parameter('linear_correction_kp').value
                ) * distance,
                0.0,
                float(
                    self.get_parameter(
                        'max_linear_correction_mps'
                    ).value
                ),
            )

            if abs(heading_error) >= drive_heading_limit:
                linear_correction = 0.0
                state = 'CATCH-UP ALIGN'
            else:
                linear_correction *= max(0.20, math.cos(heading_error))
                state = 'CATCH-UP DRIVE'

            angular_correction = clamp(
                float(
                    self.get_parameter(
                        'heading_correction_kp'
                    ).value
                ) * heading_error
                + 0.25
                * float(
                    self.get_parameter('yaw_correction_kp').value
                )
                * yaw_error,
                -float(
                    self.get_parameter(
                        'max_angular_correction_rps'
                    ).value
                ),
                float(
                    self.get_parameter(
                        'max_angular_correction_rps'
                    ).value
                ),
            )
        elif abs(yaw_error) > yaw_deadband:
            angular_correction = clamp(
                float(
                    self.get_parameter('yaw_correction_kp').value
                ) * yaw_error,
                -float(
                    self.get_parameter(
                        'max_angular_correction_rps'
                    ).value
                ),
                float(
                    self.get_parameter(
                        'max_angular_correction_rps'
                    ).value
                ),
            )
            state = 'MATCHING YAW'

        target_linear = clamp(
            max(0.0, ff_linear + linear_correction),
            0.0,
            float(self.get_parameter('max_linear_mps').value),
        )
        target_angular = clamp(
            ff_angular + angular_correction,
            -float(self.get_parameter('max_angular_rps').value),
            float(self.get_parameter('max_angular_rps').value),
        )

        linear_step = (
            float(self.get_parameter('max_linear_accel_mps2').value)
            * dt
        )
        angular_step = (
            float(self.get_parameter('max_angular_accel_rps2').value)
            * dt
        )

        self.current_linear = self.move_toward(
            self.current_linear,
            target_linear,
            linear_step,
        )
        self.current_angular = self.move_toward(
            self.current_angular,
            target_angular,
            angular_step,
        )

        command = Twist()
        command.linear.x = self.current_linear
        command.angular.z = self.current_angular
        self.cmd_pub.publish(command)

        self.status_pub.publish(
            String(
                data=(
                    f'{state} | lag={distance:.3f} m | '
                    f'ff=({ff_linear:.3f},{ff_angular:.3f}) | '
                    f'cmd=({command.linear.x:.3f},'
                    f'{command.angular.z:.3f})'
                )
            )
        )

    def destroy_node(self) -> bool:
        self.cmd_pub.publish(Twist())
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GazeboRealFollower()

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
