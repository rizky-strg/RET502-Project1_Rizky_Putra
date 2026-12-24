#!/usr/bin/env python3
"""Forward ROS Twist commands to an ESP32 over UDP.

Packet format is intentionally compatible with the original project:
    L0.120 A-0.350\n
The ESP32 should convert linear / angular velocity to left and right wheel speed.
"""

import socket
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Esp32UdpBridge(Node):
    def __init__(self) -> None:
        super().__init__('esp32_udp_bridge')
        self.declare_parameter('esp32_ip', '192.168.0.50')
        self.declare_parameter('esp32_port', 8888)
        self.declare_parameter('send_rate_hz', 20.0)
        self.declare_parameter('command_timeout_s', 0.35)

        self.ip = str(self.get_parameter('esp32_ip').value)
        self.port = int(self.get_parameter('esp32_port').value)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.latest_cmd = Twist()
        self.last_cmd_time: Optional[float] = None

        self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        period = 1.0 / max(1.0, float(self.get_parameter('send_rate_hz').value))
        self.timer = self.create_timer(period, self.send_latest)
        self.get_logger().info(f'ESP32 UDP bridge aktif -> {self.ip}:{self.port}')

    def cmd_callback(self, msg: Twist) -> None:
        self.latest_cmd = msg
        self.last_cmd_time = time.monotonic()

    def send_packet(self, linear: float, angular: float) -> None:
        packet = f'L{linear:.3f} A{angular:.3f}\n'.encode('ascii')
        try:
            self.sock.sendto(packet, (self.ip, self.port))
        except OSError as exc:
            self.get_logger().error(f'UDP send failed: {exc}')

    def send_latest(self) -> None:
        timeout = float(self.get_parameter('command_timeout_s').value)
        if self.last_cmd_time is None or time.monotonic() - self.last_cmd_time > timeout:
            self.send_packet(0.0, 0.0)
            return
        self.send_packet(self.latest_cmd.linear.x, self.latest_cmd.angular.z)

    def destroy_node(self) -> bool:
        try:
            self.send_packet(0.0, 0.0)
            self.sock.close()
        finally:
            return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Esp32UdpBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
