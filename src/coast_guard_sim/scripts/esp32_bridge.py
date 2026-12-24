#!/usr/bin/env python3
"""Jembatan UDP dua arah antara ROS 2 (coast_guard_sim) dan robot fisik ESP32 DT-14.

ROS -> ESP32 (UDP port 8888):
  - /cmd_vel          -> "L<linear_mps> A<angular_rps>\n" (20 Hz + timeout stop)
  - /robot/led_status -> "LED R<0|1> G<0|1> B<0|1>\n" (Merah=DONE, Hijau=OBJ_12, Biru=OBJ_11)
  - /mission/command  -> "zero_imu" -> "IMU_ZERO\n", "stop"/"reset" -> "STOP\n"

ESP32 -> ROS (UDP port 8889):
  - Telemetry "TEL Y<yaw> P<pitch> R<roll> OK<0|1> L<pwmL> R<pwmR> LED<r><g><b>"
    -> /real/imu (sensor_msgs/Imu)
    -> /imu_yaw (std_msgs/Float32, derajat)
    -> /esp32/telemetry (std_msgs/String JSON)
"""

import json
import math
import re
import socket
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, String

TEL_RE = re.compile(
    r'TEL\s+Y([+-]?\d+(?:\.\d+)?)\s+P([+-]?\d+(?:\.\d+)?)\s+R([+-]?\d+(?:\.\d+)?)\s+'
    r'OK([01])\s+L([+-]?\d+)\s+R([+-]?\d+)\s+LED([01])([01])([01])'
)


def euler_to_quat(roll: float, pitch: float, yaw: float):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qx, qy, qz, qw


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


class Esp32Bridge(Node):
    def __init__(self) -> None:
        super().__init__('esp32_bridge')
        self.declare_parameter('esp32_ip', '192.168.0.50')
        self.declare_parameter('esp32_port', 8888)
        self.declare_parameter('local_port', 8889)
        self.declare_parameter('send_rate_hz', 20.0)
        self.declare_parameter('command_timeout_s', 0.40)
        self.declare_parameter('linear_scale', 1.0)
        self.declare_parameter('angular_scale', 1.0)
        self.declare_parameter('max_linear_mps', 0.35)
        self.declare_parameter('max_angular_rps', 2.0)
        self.declare_parameter('invert_imu_yaw', False)
        self.declare_parameter('esp32_imu_pid', False)
        self.declare_parameter('esp32_min_pwm', -1)
        self.declare_parameter('esp32_max_pwm', -1)
        self.declare_parameter('no_reverse_turn', False)
        self.declare_parameter('wheel_separation_m', 0.166)
        self.declare_parameter('imu_frame_id', 'imu_link')

        cfg_ip = str(self.get_parameter('esp32_ip').value).strip()
        self.auto_ip = cfg_ip.lower() in ('', 'auto', 'broadcast', '255.255.255.255')
        self.ip = '255.255.255.255' if self.auto_ip else cfg_ip
        self.port = int(self.get_parameter('esp32_port').value)
        self.local_port = int(self.get_parameter('local_port').value)
        self.cmd_timeout = float(self.get_parameter('command_timeout_s').value)
        self.lin_scale = float(self.get_parameter('linear_scale').value)
        self.ang_scale = float(self.get_parameter('angular_scale').value)
        self.max_lin = float(self.get_parameter('max_linear_mps').value)
        self.max_ang = float(self.get_parameter('max_angular_rps').value)
        self.invert_yaw = bool(self.get_parameter('invert_imu_yaw').value)
        self.esp32_imu_pid = bool(self.get_parameter('esp32_imu_pid').value)
        self.esp32_min_pwm = int(self.get_parameter('esp32_min_pwm').value)
        self.esp32_max_pwm = int(self.get_parameter('esp32_max_pwm').value)
        self.no_reverse_turn = bool(self.get_parameter('no_reverse_turn').value)
        self.wheel_sep = float(self.get_parameter('wheel_separation_m').value)
        self.imu_frame = str(self.get_parameter('imu_frame_id').value)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        try:
            self.sock.bind(('0.0.0.0', self.local_port))
        except OSError as exc:
            self.get_logger().warn(f'Gagal bind port telemetry {self.local_port}: {exc}; pakai port ephemeral')
            self.sock.bind(('0.0.0.0', 0))
        self.sock.setblocking(False)

        self.latest_cmd = Twist()
        self.last_cmd_time: Optional[float] = None
        self.led_state = (False, False, False)
        self.last_led_send = 0.0
        self.last_rx_time: Optional[float] = None
        self.last_ping_time = 0.0
        self.last_tel_warn = time.monotonic()
        self.last_imu_warn = 0.0
        self.last_mot_log = 0.0
        self.connected_logged = False

        self.imu_pub = self.create_publisher(Imu, '/real/imu', 20)
        self.yaw_pub = self.create_publisher(Float32, '/imu_yaw', 20)
        self.tel_pub = self.create_publisher(String, '/esp32/telemetry', 10)

        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 20)
        self.create_subscription(String, '/robot/led_status', self.on_led_status, 10)
        self.create_subscription(String, '/mission/command', self.on_command, 10)

        rate = max(5.0, float(self.get_parameter('send_rate_hz').value))
        self.create_timer(1.0 / rate, self.tx_loop)
        self.create_timer(0.005, self.rx_loop)

        self._send_raw('PING\n')
        self._send_led()
        self.get_logger().info(
            f'ESP32 Bridge aktif -> target={self.ip}:{self.port} | listen=0.0.0.0:{self.local_port}')

    def _send_raw(self, text: str) -> None:
        try:
            self.sock.sendto(text.encode('ascii'), (self.ip, self.port))
        except OSError as exc:
            self.get_logger().debug(f'UDP kirim gagal ke {self.ip}:{self.port}: {exc}')

    def _send_led(self) -> None:
        r, g, b = self.led_state
        self._send_raw(f'LED R{int(r)} G{int(g)} B{int(b)}\n')
        self.last_led_send = time.monotonic()

    def on_cmd_vel(self, msg: Twist) -> None:
        self.latest_cmd = msg
        self.last_cmd_time = time.monotonic()

    def on_led_status(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            new_led = (bool(d.get('red', False)),
                       bool(d.get('green', False)),
                       bool(d.get('blue', False)))
        except Exception:
            return
        if new_led != self.led_state:
            self.led_state = new_led
            self._send_led()

    def on_command(self, msg: String) -> None:
        cmd = msg.data.strip().lower()
        if cmd == 'zero_imu':
            self._send_raw('IMU_ZERO\n')
            self.get_logger().info('Mengirim IMU_ZERO ke ESP32')
        elif cmd == 'cal_imu':
            self._send_raw('IMU_CAL\n')
            self.get_logger().info('Mengirim IMU_CAL ke ESP32')
        elif cmd in ('stop', 'reset'):
            self.latest_cmd = Twist()
            self.last_cmd_time = None
            self.led_state = (False, False, False)
            self._send_raw('STOP\n')
            self._send_led()

    def tx_loop(self) -> None:
        now = time.monotonic()
        if self.last_cmd_time is None or (now - self.last_cmd_time) > self.cmd_timeout:
            lin, ang = 0.0, 0.0
        else:
            lin = clamp(float(self.latest_cmd.linear.x) * self.lin_scale, -self.max_lin, self.max_lin)
            ang = clamp(float(self.latest_cmd.angular.z) * self.ang_scale, -self.max_ang, self.max_ang)
            # Modif belok tanpa 1-maju 1-mundur: tahan roda dalam (0) & putar roda luar maju
            # (kecuali bila linear.x < -0.005 untuk mundur darurat menghindar rintangan)
            if self.no_reverse_turn and abs(ang) > 0.04 and lin >= -0.005:
                min_lin = abs(ang) * (self.wheel_sep * 0.5)
                if lin < min_lin:
                    lin = min(self.max_lin, min_lin)

        if not self.auto_ip or self.last_rx_time is not None:
            self._send_raw(f'L{lin:.3f} A{ang:.3f}\n')

        if now - self.last_led_send > 0.5:
            self._send_led()

        if (self.last_rx_time is None or (now - self.last_rx_time) > 2.0) and (now - self.last_ping_time > 1.5):
            self.last_ping_time = now
            self._send_raw('PING\n')

        if (self.last_rx_time is None or (now - self.last_rx_time) > 3.5) and (now - self.last_tel_warn > 6.0):
            self.last_tel_warn = now
            self.get_logger().warn(
                f'Belum ada telemetry UDP/IMU dari ESP32 (target={self.ip}:{self.port}). '
                'Cek WiFi/IP ESP32 di Serial Monitor ("i").')

    def rx_loop(self) -> None:
        while True:
            try:
                data, addr = self.sock.recvfrom(512)
            except BlockingIOError:
                break
            except OSError:
                break

            now = time.monotonic()
            self.last_rx_time = now
            if self.ip != addr[0]:
                old_ip = self.ip
                self.ip = addr[0]
                self.auto_ip = False
                self.connected_logged = True
                if old_ip in ('255.255.255.255', ''):
                    self.get_logger().info(f'ESP32 ditemukan otomatis di IP {self.ip}:{self.port}')
                else:
                    self.get_logger().warn(
                        f'Telemetry ESP32 masuk dari IP {self.ip} (bukan {old_ip}) -> '
                        f'target perintah motor otomatis dialihkan ke {self.ip}:{self.port}!')
                self._send_raw(f'IMU_PID {int(self.esp32_imu_pid)}\n')
                if self.esp32_min_pwm >= 0 and self.esp32_max_pwm >= 40:
                    self._send_raw(f'PWM_LIMIT {self.esp32_min_pwm} {self.esp32_max_pwm}\n')
            elif not self.connected_logged:
                self.connected_logged = True
                self.get_logger().info(f'Telemetry ESP32 diterima dari {addr[0]}')
                self._send_raw(f'IMU_PID {int(self.esp32_imu_pid)}\n')
                if self.esp32_min_pwm >= 0 and self.esp32_max_pwm >= 40:
                    self._send_raw(f'PWM_LIMIT {self.esp32_min_pwm} {self.esp32_max_pwm}\n')

            text = data.decode('ascii', errors='ignore')
            for line in text.splitlines():
                m = TEL_RE.search(line)
                if not m:
                    continue
                yaw_deg = float(m.group(1))
                pitch_deg = float(m.group(2))
                roll_deg = float(m.group(3))
                imu_ok = (m.group(4) == '1')
                pwm_l = int(m.group(5))
                pwm_r = int(m.group(6))
                leds = {'red': m.group(7) == '1', 'green': m.group(8) == '1', 'blue': m.group(9) == '1'}

                if self.invert_yaw:
                    yaw_deg = -yaw_deg

                if imu_ok:
                    yaw_rad = math.radians(yaw_deg)
                    pitch_rad = math.radians(pitch_deg)
                    roll_rad = math.radians(roll_deg)
                    qx, qy, qz, qw = euler_to_quat(roll_rad, pitch_rad, yaw_rad)

                    imu_msg = Imu()
                    imu_msg.header.stamp = self.get_clock().now().to_msg()
                    imu_msg.header.frame_id = self.imu_frame
                    imu_msg.orientation.x = qx
                    imu_msg.orientation.y = qy
                    imu_msg.orientation.z = qz
                    imu_msg.orientation.w = qw
                    self.imu_pub.publish(imu_msg)
                    self.yaw_pub.publish(Float32(data=float(yaw_deg)))
                elif (now - self.last_imu_warn) > 6.0:
                    self.last_imu_warn = now
                    self.get_logger().warn('Telemetry ESP32 masuk tetapi IMU GY-25 OK=0 (cek wiring RX16/TX17).')

                self.tel_pub.publish(String(data=json.dumps({
                    'ip': addr[0],
                    'imu_ok': imu_ok,
                    'yaw_deg': yaw_deg,
                    'pitch_deg': pitch_deg,
                    'roll_deg': roll_deg,
                    'pwm_left': pwm_l,
                    'pwm_right': pwm_r,
                    'leds': leds,
                })))
                if (abs(pwm_l) > 0 or abs(pwm_r) > 0) and (now - self.last_mot_log) > 2.0:
                    self.last_mot_log = now
                    self.get_logger().info(
                        f'ESP32 Aktif | PWM L={pwm_l} R={pwm_r} | IMU OK={int(imu_ok)} Yaw={yaw_deg:.1f}°')

    def destroy_node(self) -> bool:
        try:
            self.led_state = (False, False, False)
            self._send_raw('STOP\n')
            self._send_led()
            self.sock.close()
        finally:
            return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Esp32Bridge()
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
