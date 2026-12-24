#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point
from std_msgs.msg import String, Bool, Float32
import math
import socket
import threading

class ControllerNode(Node):
    def __init__(self):
        super().__init__('controller_node')
        
        # === SUBSCRIPTION ===
        self.robot_pos_sub = self.create_subscription(
            Point, '/robot_pos', self.robot_pos_callback, 10)
        
        self.waypoint_sub = self.create_subscription(
            Point, '/waypoint', self.target_callback, 10)
        
        self.yaw_sub = self.create_subscription(
            Float32, '/robot_yaw', self.yaw_callback, 10)
        
        self.status_sub = self.create_subscription(
            String, '/vision_status', self.status_callback, 10)
        
        # KEMBALI KE TOPIK ASLI: /path_ready
        self.path_ready_sub = self.create_subscription(
            Bool, '/path_ready', self.path_ready_callback, 10)
        
        # === PUBLISHER ===
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # === WIFI KE ESP32 ===
        self.esp32_ip = "192.168.0.50"
        self.esp32_port = 8888
        self.pc_port = 8889
        
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('0.0.0.0', self.pc_port))
        self.sock.settimeout(0.01)
        
        self.running = True
        self.receive_thread = threading.Thread(target=self.receive_odometry)
        self.receive_thread.daemon = True
        self.receive_thread.start()
        
        self.esp32_odom = {'linear': 0.0, 'angular': 0.0}
        
        # === PARAMETER KONTROL & VARIABEL POSISI ===
        self.robot_x = None
        self.robot_y = None
        self.target_x = None
        self.target_y = None
        
        self.yaw = 0.0
        self.path_ready = False
        self.pivot_mode = False
        
        # ==========================================================
        # CONFIGURATION ZONE (OFFSET)
        # ==========================================================
        self.YAW_OFFSET_DEG = 90.0 
        self.max_linear_vel = 0.20
        self.max_angular_vel = 0.40
        self.distance_threshold = 25.0
        
        self.get_logger().info('🚀 Controller Node aktif - Menunggu pemicu /path_ready...')
        
    def receive_odometry(self):
        while self.running:
            try:
                data, addr = self.sock.recvfrom(1024)
            except:
                pass
        
    def send_to_esp32(self, linear_vel, angular_vel):
        try:
            command = f"L{linear_vel:.3f} A{angular_vel:.3f}\n"
            self.sock.sendto(command.encode(), (self.esp32_ip, self.esp32_port))
        except Exception as e:
            self.get_logger().error(f"Send error: {e}")
        
    def robot_pos_callback(self, msg: Point):
        self.robot_x = msg.x
        self.robot_y = msg.y
        
    def target_callback(self, msg: Point):
        self.target_x = msg.x
        self.target_y = msg.y
        
    def yaw_callback(self, msg: Float32):
        self.yaw = math.radians(msg.data)
        
    def status_callback(self, msg: String):
        pass
        
    def path_ready_callback(self, msg: Bool):
        self.path_ready = msg.data
        if self.path_ready:
            self.get_logger().info("❇️ NAVIGASI AKTIF (Path Ready = True)")
        else:
            self.pivot_mode = False
            self.send_to_esp32(0.0, 0.0)
            self.get_logger().warn("⚠️ NAVIGASI NON-AKTIF (Path Ready = False)")
        
    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle
        
    def control_loop(self):
        if not self.path_ready:
            self.send_to_esp32(0.0, 0.0)
            twist = Twist()
            self.cmd_pub.publish(twist)
            return
            
        if self.robot_x is None or self.target_x is None:
            return
            
        cmd = Twist()
        
        dx = self.target_x - self.robot_x
        dy = self.target_y - self.robot_y
        
        distance = math.sqrt(dx * dx + dy * dy)
        target_angle = math.atan2(dy, dx)
        
        yaw_corrected = self.normalize_angle(self.yaw + math.radians(self.YAW_OFFSET_DEG))
        error = self.normalize_angle(target_angle - yaw_corrected)
        
        if abs(error) > math.radians(15):
            self.pivot_mode = True
        elif abs(error) < math.radians(5):
            self.pivot_mode = False
            
        print(f"ROBOT=({self.robot_x:.0f},{self.robot_y:.0f}) -> WP=({self.target_x:.0f},{self.target_y:.0f}) | DIST={distance:.1f} | ERR={math.degrees(error):.1f}°")
        
        if distance < self.distance_threshold:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            print("STATUS = STOP / ARRIVED AT WAYPOINT")
        elif self.pivot_mode:
            cmd.linear.x = 0.0
            cmd.angular.z = self.max_angular_vel if error > 0 else -self.max_angular_vel
            print(f"STATUS = PIVOT {'KANAN' if error > 0 else 'KIRI'}")
        else:
            cmd.linear.x = self.max_linear_vel
            cmd.angular.z = 0.0
            print("STATUS = MAJU LURUS")
            
        self.send_to_esp32(cmd.linear.x, cmd.angular.z)
        self.cmd_pub.publish(cmd)
        
    def __del__(self):
        self.running = False
        if hasattr(self, 'sock'):
            self.sock.close()

def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
    timer = node.create_timer(0.05, node.control_loop)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()