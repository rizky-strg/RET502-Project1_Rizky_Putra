#!/usr/bin/env python3
# Real-robot path controller with smooth alignment, settle time, and linear ramp.

import math
import time
from typing import Optional

import rclpy
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, value))


def move_toward(current: float, target: float, maximum_step: float) -> float:
    if target > current:
        return min(current + maximum_step, target)
    if target < current:
        return max(current - maximum_step, target)
    return current


class PathController(Node):
    def __init__(self) -> None:
        super().__init__('path_controller')

        self.declare_parameter('control_rate_hz', 20.0)

        # Kecepatan maju sengaja dipisahkan dari kecepatan putar.
        self.declare_parameter('max_linear_mps', 0.025)
        self.declare_parameter('max_angular_rps', 0.18)

        # ALIGN: putar di tempat. Nilai angular diperkecil saat error mengecil.
        self.declare_parameter('align_angular_kp', 0.55)
        self.declare_parameter('align_min_angular_rps', 0.08)
        self.declare_parameter('align_enter_deg', 15.0)
        self.declare_parameter('align_exit_deg', 5.0)
        self.declare_parameter('align_settle_s', 0.20)

        # Pulsa adaptif: dekat arah target, pulsa menjadi lebih pendek.
        self.declare_parameter('turn_pulse_on_min_s', 0.05)
        self.declare_parameter('turn_pulse_on_max_s', 0.10)
        self.declare_parameter('turn_pulse_period_s', 0.28)

        # DRIVE: koreksi kecil sambil maju.
        self.declare_parameter('angular_kp', 0.55)
        self.declare_parameter('steering_deadband_deg', 3.0)
        self.declare_parameter('max_drive_angular_rps', 0.08)
        self.declare_parameter('drive_full_speed_error_deg', 3.0)
        self.declare_parameter('drive_stop_error_deg', 15.0)

        # Percepatan maju dibatasi agar tidak langsung melonjak.
        self.declare_parameter('max_linear_accel_mps2', 0.06)
        self.declare_parameter('max_linear_decel_mps2', 0.12)

        self.declare_parameter('lookahead_m', 0.12)
        self.declare_parameter('goal_tolerance_m', 0.07)
        self.declare_parameter('heading_filter_alpha', 0.25)
        self.declare_parameter('pose_timeout_s', 1.0)
        self.declare_parameter('path_timeout_s', 1.5)
        self.declare_parameter('status_grace_s', 0.80)
        self.declare_parameter('enabled_on_start', False)

        self.robot_pose: Optional[PoseStamped] = None
        self.target_pose: Optional[PoseStamped] = None
        self.path: Optional[Path] = None

        self.vision_ok = False
        self.path_ok = False
        self.enabled = bool(self.get_parameter('enabled_on_start').value)

        self.last_pose_time = 0.0
        self.last_path_time = 0.0
        self.last_control_time = time.monotonic()
        self.last_vision_ok_time = 0.0
        self.last_path_ok_time = 0.0

        self.motion_mode = 'DRIVE'
        self.align_cycle_start = time.monotonic()
        self.align_settle_until = 0.0
        self.filtered_heading: Optional[float] = None
        self.current_linear_cmd = 0.0

        self.create_subscription(
            PoseStamped, '/vision/robot_pose', self.robot_callback, 10
        )
        self.create_subscription(
            PoseStamped, '/vision/target_pose', self.target_callback, 10
        )
        self.create_subscription(
            Path, '/navigation/path', self.path_callback, 10
        )
        self.create_subscription(
            Bool, '/vision/status', self.vision_callback, 10
        )
        self.create_subscription(
            Bool, '/navigation/path_valid', self.path_status_callback, 10
        )

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(
            String, '/navigation/status', 10
        )
        self.enable_service = self.create_service(
            SetBool, '/navigation/enable', self.enable_callback
        )

        period = 1.0 / max(
            1.0,
            float(self.get_parameter('control_rate_hz').value),
        )
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(
            period,
            self.control_loop,
            clock=self.wall_clock,
        )

        self.get_logger().info(
            'Smooth controller aktif: adaptive alignment + settle + linear ramp.'
        )

    def robot_callback(self, msg: PoseStamped) -> None:
        self.robot_pose = msg
        self.last_pose_time = time.monotonic()

    def target_callback(self, msg: PoseStamped) -> None:
        self.target_pose = msg

    def path_callback(self, msg: Path) -> None:
        # Jangan timpa jalur valid terakhir dengan satu frame Path kosong.
        # path_valid tetap menjadi pengaman bila planner benar-benar gagal.
        if not msg.poses:
            return
        self.path = msg
        self.last_path_time = time.monotonic()

    def vision_callback(self, msg: Bool) -> None:
        self.vision_ok = bool(msg.data)
        if self.vision_ok:
            self.last_vision_ok_time = time.monotonic()

    def path_status_callback(self, msg: Bool) -> None:
        self.path_ok = bool(msg.data)
        if self.path_ok:
            self.last_path_ok_time = time.monotonic()

    def enable_callback(
        self,
        request: SetBool.Request,
        response: SetBool.Response,
    ) -> SetBool.Response:
        self.enabled = bool(request.data)
        response.success = True
        response.message = (
            'Navigation enabled'
            if self.enabled
            else 'Navigation disabled'
        )

        self.motion_mode = 'DRIVE'
        self.filtered_heading = None
        self.current_linear_cmd = 0.0
        self.align_cycle_start = time.monotonic()
        self.align_settle_until = 0.0
        self.last_control_time = time.monotonic()

        if not self.enabled:
            self.publish_stop('DISABLED')

        self.get_logger().warn(response.message)
        return response

    def publish_stop(self, reason: str) -> None:
        self.current_linear_cmd = 0.0
        self.cmd_pub.publish(Twist())
        self.status_pub.publish(String(data=reason))

    def select_lookahead(
        self,
        robot_x: float,
        robot_y: float,
    ) -> Optional[PoseStamped]:
        if self.path is None or not self.path.poses:
            return None

        distances = [
            math.hypot(
                pose.pose.position.x - robot_x,
                pose.pose.position.y - robot_y,
            )
            for pose in self.path.poses
        ]

        closest = min(
            range(len(distances)),
            key=distances.__getitem__,
        )

        lookahead_distance = float(
            self.get_parameter('lookahead_m').value
        )

        cumulative = 0.0
        previous = self.path.poses[closest]

        for index in range(closest + 1, len(self.path.poses)):
            current = self.path.poses[index]
            cumulative += math.hypot(
                current.pose.position.x - previous.pose.position.x,
                current.pose.position.y - previous.pose.position.y,
            )

            if cumulative >= lookahead_distance:
                return current

            previous = current

        return self.path.poses[-1]

    def filter_heading(self, raw_heading: float) -> float:
        alpha = clamp(
            float(self.get_parameter('heading_filter_alpha').value),
            0.0,
            1.0,
        )

        if self.filtered_heading is None:
            self.filtered_heading = raw_heading
            return raw_heading

        delta = wrap_angle(raw_heading - self.filtered_heading)
        self.filtered_heading = wrap_angle(
            self.filtered_heading + alpha * delta
        )
        return self.filtered_heading

    def publish_alignment(
        self,
        now: float,
        error: float,
        goal_distance: float,
    ) -> None:
        abs_error_deg = abs(math.degrees(error))
        align_enter = max(
            1.0,
            float(self.get_parameter('align_enter_deg').value),
        )
        align_exit = max(
            0.0,
            float(self.get_parameter('align_exit_deg').value),
        )

        max_angular = max(
            0.0,
            float(self.get_parameter('max_angular_rps').value),
        )
        min_angular = clamp(
            float(self.get_parameter('align_min_angular_rps').value),
            0.0,
            max_angular,
        )
        align_kp = max(
            0.0,
            float(self.get_parameter('align_angular_kp').value),
        )

        # Saat error mengecil, command angular ikut mengecil.
        angular_magnitude = clamp(
            align_kp * abs(error),
            min_angular,
            max_angular,
        )

        pulse_on_min = max(
            0.05,
            float(self.get_parameter('turn_pulse_on_min_s').value),
        )
        pulse_on_max = max(
            pulse_on_min,
            float(self.get_parameter('turn_pulse_on_max_s').value),
        )
        pulse_period = max(
            pulse_on_max + 0.05,
            float(self.get_parameter('turn_pulse_period_s').value),
        )

        error_fraction = clamp(
            (abs_error_deg - align_exit) /
            max(1.0, align_enter - align_exit),
            0.0,
            1.0,
        )
        pulse_on = (
            pulse_on_min
            + error_fraction * (pulse_on_max - pulse_on_min)
        )

        phase = (now - self.align_cycle_start) % pulse_period
        cmd = Twist()

        if phase < pulse_on:
            cmd.angular.z = math.copysign(angular_magnitude, error)
            pulse_state = 'TURN'
        else:
            cmd.angular.z = 0.0
            pulse_state = 'WAIT'

        self.current_linear_cmd = 0.0
        self.cmd_pub.publish(cmd)
        self.status_pub.publish(
            String(
                data=(
                    f'ALIGNING {pulse_state} | '
                    f'goal={goal_distance:.3f} m | '
                    f'error={math.degrees(error):.1f} deg | '
                    f'w={cmd.angular.z:.3f}'
                )
            )
        )

    def update_linear_command(
        self,
        now: float,
        target_linear: float,
    ) -> float:
        dt = clamp(now - self.last_control_time, 0.0, 0.20)
        self.last_control_time = now

        if target_linear >= self.current_linear_cmd:
            rate = max(
                0.0,
                float(self.get_parameter('max_linear_accel_mps2').value),
            )
        else:
            rate = max(
                0.0,
                float(self.get_parameter('max_linear_decel_mps2').value),
            )

        self.current_linear_cmd = move_toward(
            self.current_linear_cmd,
            target_linear,
            rate * dt,
        )
        return self.current_linear_cmd

    def control_loop(self) -> None:
        now = time.monotonic()

        if not self.enabled:
            self.last_control_time = now
            self.publish_stop('DISABLED')
            return

        pose_timeout = float(
            self.get_parameter('pose_timeout_s').value
        )
        path_timeout = float(
            self.get_parameter('path_timeout_s').value
        )

        if (
            self.robot_pose is None
            or now - self.last_pose_time > pose_timeout
        ):
            self.last_control_time = now
            self.publish_stop('ROBOT POSE LOST')
            return

        if (
            self.path is None
            or now - self.last_path_time > path_timeout
        ):
            self.last_control_time = now
            self.publish_stop('PATH STALE')
            return

        status_grace = max(
            0.0,
            float(self.get_parameter('status_grace_s').value),
        )
        vision_valid = (
            self.vision_ok
            or now - self.last_vision_ok_time <= status_grace
        )
        path_valid = (
            self.path_ok
            or now - self.last_path_ok_time <= status_grace
        )

        if not vision_valid:
            self.last_control_time = now
            self.publish_stop('VISION INVALID')
            return
        if not path_valid:
            self.last_control_time = now
            self.publish_stop('PATH INVALID')
            return
        if self.target_pose is None:
            self.last_control_time = now
            self.publish_stop('TARGET POSE MISSING')
            return

        robot_x = self.robot_pose.pose.position.x
        robot_y = self.robot_pose.pose.position.y

        q = self.robot_pose.pose.orientation
        robot_yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)

        goal_distance = math.hypot(
            self.target_pose.pose.position.x - robot_x,
            self.target_pose.pose.position.y - robot_y,
        )

        if goal_distance <= float(
            self.get_parameter('goal_tolerance_m').value
        ):
            self.motion_mode = 'DRIVE'
            self.last_control_time = now
            self.publish_stop('TARGET REACHED')
            return

        lookahead = self.select_lookahead(robot_x, robot_y)

        if lookahead is None:
            self.last_control_time = now
            self.publish_stop('NO WAYPOINT')
            return

        dx = lookahead.pose.position.x - robot_x
        dy = lookahead.pose.position.y - robot_y

        raw_heading = math.atan2(dy, dx)
        heading = self.filter_heading(raw_heading)
        error = wrap_angle(heading - robot_yaw)
        abs_error_deg = abs(math.degrees(error))

        align_enter = float(
            self.get_parameter('align_enter_deg').value
        )
        align_exit = float(
            self.get_parameter('align_exit_deg').value
        )

        if self.motion_mode == 'ALIGN':
            if abs_error_deg <= align_exit:
                self.motion_mode = 'DRIVE'
                self.current_linear_cmd = 0.0
                self.align_settle_until = now + max(
                    0.0,
                    float(self.get_parameter('align_settle_s').value),
                )
                self.last_control_time = now
                self.cmd_pub.publish(Twist())
                self.status_pub.publish(
                    String(
                        data=(
                            f'ALIGN SETTLE | '
                            f'goal={goal_distance:.3f} m | '
                            f'error={math.degrees(error):.1f} deg'
                        )
                    )
                )
                return

            self.last_control_time = now
            self.publish_alignment(now, error, goal_distance)
            return

        if abs_error_deg >= align_enter:
            self.motion_mode = 'ALIGN'
            self.current_linear_cmd = 0.0
            self.align_cycle_start = now
            self.last_control_time = now
            self.publish_alignment(now, error, goal_distance)
            return

        if now < self.align_settle_until:
            self.last_control_time = now
            self.publish_stop(
                f'ALIGN SETTLE | error={math.degrees(error):.1f} deg'
            )
            return

        max_linear = float(
            self.get_parameter('max_linear_mps').value
        )
        max_drive_angular = float(
            self.get_parameter('max_drive_angular_rps').value
        )
        angular_kp = float(
            self.get_parameter('angular_kp').value
        )
        steering_deadband = math.radians(
            float(
                self.get_parameter('steering_deadband_deg').value
            )
        )

        cmd = Twist()

        if abs(error) <= steering_deadband:
            cmd.angular.z = 0.0
        else:
            cmd.angular.z = clamp(
                angular_kp * error,
                -max_drive_angular,
                max_drive_angular,
            )

        full_speed_error = max(
            0.0,
            float(
                self.get_parameter('drive_full_speed_error_deg').value
            ),
        )
        stop_error = max(
            full_speed_error + 0.1,
            float(self.get_parameter('drive_stop_error_deg').value),
        )

        if abs_error_deg <= full_speed_error:
            heading_scale = 1.0
        elif abs_error_deg >= stop_error:
            heading_scale = 0.0
        else:
            heading_scale = (
                (stop_error - abs_error_deg) /
                (stop_error - full_speed_error)
            )
            # Kuadrat membuat perlambatan lebih halus saat heading belum lurus.
            heading_scale *= heading_scale

        # Guard anti-diam: konfigurasi lama punya celah 18-25 derajat.
        # Pada celah itu linear sudah nol, tetapi controller belum masuk ALIGN,
        # sehingga robot dapat diam sampai posenya digeser. Paksa masuk ALIGN
        # setiap kali DRIVE menghasilkan linear nol karena error arah.
        if heading_scale <= 1.0e-6 and abs_error_deg > math.degrees(steering_deadband):
            self.motion_mode = 'ALIGN'
            self.current_linear_cmd = 0.0
            self.align_cycle_start = now
            self.last_control_time = now
            self.publish_alignment(now, error, goal_distance)
            return

        distance_scale = clamp(
            goal_distance / 0.30,
            0.25,
            1.0,
        )
        target_linear = max_linear * heading_scale * distance_scale
        cmd.linear.x = self.update_linear_command(now, target_linear)

        self.cmd_pub.publish(cmd)
        self.status_pub.publish(
            String(
                data=(
                    f'FOLLOWING PATH | '
                    f'goal={goal_distance:.3f} m | '
                    f'error={math.degrees(error):.1f} deg | '
                    f'v={cmd.linear.x:.3f} w={cmd.angular.z:.3f}'
                )
            )
        )

    def destroy_node(self) -> bool:
        self.cmd_pub.publish(Twist())
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PathController()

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
