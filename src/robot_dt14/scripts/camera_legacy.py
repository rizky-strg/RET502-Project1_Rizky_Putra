#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Point
from std_msgs.msg import Float32
from cv_bridge import CvBridge
import cv2
import numpy as np
import threading
import heapq
import time
import math  

class CameraTrackingNode(Node):

    def __init__(self):
        super().__init__('camera_tracking_node')
        self.bridge = CvBridge()

        self.subscription = self.create_subscription(
            Image,
            '/overhead_camera/image_raw',
            self.image_callback,
            2
        )

        self.imu_subscription = self.create_subscription(
            Imu,
            '/imu',
            self.imu_callback,
            10
        )

        self.robot_pub = self.create_publisher(
            Point,
            '/robot_pos',
            10
        )

        self.target_pub = self.create_publisher(
            Point,
            '/target_pos',
            10
        )

        self.yaw_pub = self.create_publisher(
            Float32,
            '/robot_yaw',
            10
        )
        self.waypoint_pub = self.create_publisher(
            Point,
            '/waypoint',
            10
        )
        
        self.path_index = 0
        self.robot_yaw = 0.0
        self.imu_gyro_z = 0.0
        self.get_logger().info('Camera Tracking Active - All Walls Tracking Mode Fixed')

    def astar(self, grid, start, goal):
        rows = len(grid)
        cols = len(grid[0])
        open_set = []
        heapq.heappush(open_set, (0, start))
        came_from = {}
        g_score = {start: 0}

        def heuristic(a, b):
            return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)

        while open_set:
            current = heapq.heappop(open_set)[1]

            if current == goal:
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.append(start)
                return path[::-1]

            x, y = current
            neighbors = [
                (x+1, y), (x-1, y), (x, y+1), (x, y-1),
                (x+1, y+1), (x-1, y-1), (x+1, y-1), (x-1, y+1)
            ]

            for nx, ny in neighbors:
                if nx < 0 or ny < 0 or nx >= cols or ny >= rows:
                    continue
                if grid[ny][nx] == 1:
                    continue

                weight = 1.414 if (nx != x and ny != y) else 1.0
                tentative = g_score[current] + weight

                if (nx, ny) not in g_score or tentative < g_score[(nx, ny)]:
                    came_from[(nx, ny)] = current
                    g_score[(nx, ny)] = tentative
                    f_score = tentative + heuristic((nx, ny), goal)
                    heapq.heappush(open_set, (f_score, (nx, ny)))

        return None

    def imu_callback(self, msg):
        self.imu_gyro_z = msg.angular_velocity.z

        qx = msg.orientation.x
        qy = msg.orientation.y
        qz = msg.orientation.z
        qw = msg.orientation.w

        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw_rad = np.arctan2(siny_cosp, cosy_cosp)
        yaw_deg = np.degrees(yaw_rad)

        self.robot_yaw = yaw_deg

        yaw_msg = Float32()
        yaw_msg.data = float(self.robot_yaw)
        self.yaw_pub.publish(yaw_msg)

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

            robot_center = None
            target_center = None

            # ==================================================
            # TARGET BIRU
            # ==================================================
            lower_blue = np.array([100, 80, 50])
            upper_blue = np.array([140, 255, 255])
            mask_blue = cv2.inRange(hsv, lower_blue, upper_blue)
            contours_blue, _ = cv2.findContours(mask_blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            for cnt in contours_blue:
                if cv2.contourArea(cnt) > 300:
                    x, y, w, h = cv2.boundingRect(cnt)
                    cx = x + w//2
                    cy = y + h//2
                    target_center = (cx, cy)
                    cv2.rectangle(frame, (x, y), (x+w, y+h), (255, 0, 0), 2)
                    cv2.circle(frame, (cx, cy), 5, (0, 255, 255), -1)
                    break

            # ==================================================
            # ROBOT COKLAT
            # ==================================================
            lower_brown = np.array([5, 20, 50])
            upper_brown = np.array([25, 180, 220])
            mask_brown = cv2.inRange(hsv, lower_brown, upper_brown)
            contours_brown, _ = cv2.findContours(mask_brown, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            for cnt in contours_brown:
                if cv2.contourArea(cnt) > 500:
                    x, y, w, h = cv2.boundingRect(cnt)
                    cx = x + w//2
                    cy = y + h//2
                    robot_center = (cx, cy)
                    cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 0, 255), 2) # Mengubah warna pembungkus robot coklat ke Merah murni agar kontras
                    cv2.circle(frame, (cx, cy), 5, (0, 255, 0), -1)
                    break

            # ==================================================
            # MASKS GENERATION FOR WALLS (BLACK & WHITE)
            # ==================================================
            lower_black = np.array([0, 0, 0])
            upper_black = np.array([180, 255, 60])
            mask_black = cv2.inRange(hsv, lower_black, upper_black)

            lower_white = np.array([0, 0, 160])
            upper_white = np.array([180, 40, 255])
            mask_white = cv2.inRange(hsv, lower_white, upper_white)

            # Filter bodi dan roda robot agar aman dari tracking rintangan hitam
            if robot_center is not None:
                cv2.circle(mask_black, robot_center, 65, 0, -1)
            if target_center is not None:
                cv2.circle(mask_black, target_center, 40, 0, -1)

            # ==================================================
            # VISUALISASI SEPARASI KONTUR (O1, O2, O3, O4...)
            # ==================================================
            obstacle_count = 0

            # 1. Gambar kotak MERAH untuk 4 Dinding Hitam Tengah secara individual
            contours_black, _ = cv2.findContours(mask_black.copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours_black:
                if cv2.contourArea(cnt) > 100:
                    obstacle_count += 1
                    x, y, w, h = cv2.boundingRect(cnt)
                    cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 0, 255), 2) # Border MERAH
                    cv2.putText(frame, f"O{obstacle_count}", (x+5, y+15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)

            # 2. Gambar kotak MERAH untuk Dinding Abu-Abu/Putih Tepi Luar Arena
            contours_white, _ = cv2.findContours(mask_white.copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours_white:
                if cv2.contourArea(cnt) > 500: # Batas luas area luar lapangan lebih besar
                    obstacle_count += 1
                    x, y, w, h = cv2.boundingRect(cnt)
                    cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 0, 255), 2) # Border MERAH
                    cv2.putText(frame, f"O{obstacle_count}", (x+15, y+25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

            # ==================================================
            # LOGIKA INFLASI A* (GABUNGAN DI BELAKANG LAYAR)
            # ==================================================
            mask_wall = cv2.bitwise_or(mask_black, mask_white)
            
            kernel = np.ones((3, 3), np.uint8)
            mask_wall = cv2.morphologyEx(mask_wall, cv2.MORPH_OPEN, kernel)
            mask_wall = cv2.morphologyEx(mask_wall, cv2.MORPH_CLOSE, kernel)

            # Penebalan konstan aman untuk jarak gerak robot ~20cm agar waypoint berada di tengah lorong
            inflation_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (25, 25))
            mask_wall_inflated = cv2.dilate(mask_wall, inflation_kernel)

            if robot_center is not None:
                cv2.circle(mask_wall_inflated, robot_center, 45, 0, -1)
            if target_center is not None:
                cv2.circle(mask_wall_inflated, target_center, 45, 0, -1)

            # ==================================================
            # OCCUPANCY GRID DATA 50x50
            # ==================================================
            GRID_X = 50
            GRID_Y = 50
            grid = np.zeros((GRID_Y, GRID_X), dtype=np.uint8)

            h_img, w_img = mask_wall_inflated.shape
            cell_w = w_img / GRID_X
            cell_h = h_img / GRID_Y

            robot_grid_x, robot_grid_y = 0, 0
            target_grid_x, target_grid_y = 0, 0

            if robot_center is not None:
                robot_grid_x = max(0, min(GRID_X-1, int(robot_center[0] / cell_w)))
                robot_grid_y = max(0, min(GRID_Y-1, int(robot_center[1] / cell_h)))

            if target_center is not None:
                target_grid_x = max(0, min(GRID_X-1, int(target_center[0] / cell_w)))
                target_grid_y = max(0, min(GRID_Y-1, int(target_center[1] / cell_h)))

            for gy in range(GRID_Y):
                for gx in range(GRID_X):
                    x1 = int(gx * cell_w)
                    y1 = int(gy * cell_h)
                    x2 = int((gx + 1) * cell_w)
                    y2 = int((gy + 1) * cell_h)

                    roi = mask_wall_inflated[y1:y2, x1:x2]
                    if np.count_nonzero(roi) > 3:
                        grid[gy, gx] = 1

            if robot_center is not None:
                self.robot_pub.publish(Point(x=float(robot_grid_x), y=float(robot_grid_y), z=0.0))
            if target_center is not None:
                self.target_pub.publish(Point(x=float(target_grid_x), y=float(target_grid_y), z=0.0))

            # ==================================================
            # PATH PLANNING A* & PROYEKSI WAYPOINT W1, W2...
            # ==================================================
            start = (robot_grid_x, robot_grid_y)
            goal = (target_grid_x, target_grid_y)

            path = self.astar(grid, start, goal)

            if path is not None and len(path) > 1:
                astar_waypoints = path[::5]
                if path[-1] not in astar_waypoints:
                    astar_waypoints.append(path[-1])

                if self.path_index >= len(astar_waypoints):
                    self.path_index = len(astar_waypoints) - 1

                # Tampilkan Waypoint W1, W2 dengan warna Hijau (aktif) / Cyan (antrean)
                for idx, (gx, gy) in enumerate(astar_waypoints):
                    px = int(gx * cell_w)
                    py = int(gy * cell_h)
                    color = (0, 255, 0) if idx == self.path_index else (255, 255, 0)
                    cv2.circle(frame, (px, py), 6, color, -1)
                    cv2.putText(frame, f"W{idx+1}", (px+5, py-5), cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1)

                wp_grid_x, wp_grid_y = astar_waypoints[self.path_index]
                wp_pixel_x = float(int(wp_grid_x * cell_w))
                wp_pixel_y = float(int(wp_grid_y * cell_h))
                
                self.waypoint_pub.publish(Point(x=wp_pixel_x, y=wp_pixel_y, z=0.0))

                dist_wp = math.sqrt((robot_grid_x - wp_grid_x)**2 + (robot_grid_y - wp_grid_y)**2)
                if dist_wp < 2.2 and self.path_index < len(astar_waypoints) - 1:
                    self.path_index += 1

            # ==================================================
            # TELEMETRI INFORMASI DI LAYAR UTAMA
            # ==================================================
            if robot_center is not None:
                cv2.putText(frame, f"ROBOT : ({robot_center[0]},{robot_center[1]})", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            if target_center is not None:
                cv2.putText(frame, f"TARGET : ({target_center[0]},{target_center[1]})", (10, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            
            cv2.putText(frame, f"TOTAL OBSTACLES : {obstacle_count}", (10, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            cv2.putText(frame, f"YAW : {self.robot_yaw:.1f}", (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            cv2.putText(frame, f"PATH INDEX : {self.path_index}", (10, 140), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

            cv2.imshow("Tracking", frame)
            cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(str(e))

def main(args=None):
    rclpy.init(args=args)
    node = CameraTrackingNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        while rclpy.ok():
            time.sleep(0.03)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()