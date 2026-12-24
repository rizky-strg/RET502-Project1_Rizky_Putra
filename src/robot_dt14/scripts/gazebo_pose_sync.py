#!/usr/bin/env python3
"""Synchronize white target, red obstacles, and optionally robot pose into Gazebo."""

import math
import shutil
import subprocess
from typing import List, Optional, Tuple

import rclpy
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import PoseArray, PoseStamped
from rclpy.node import Node


class GazeboPoseSync(Node):
    def __init__(self) -> None:
        super().__init__('gazebo_pose_sync')
        self.declare_parameter('world_name', 'main_world')
        self.declare_parameter('target_entity', 'target')
        self.declare_parameter('robot_entity', 'robot')
        self.declare_parameter('obstacle_entity_prefix', 'dynamic_obstacle_')
        self.declare_parameter('obstacle_pool_size', 5)
        self.declare_parameter('gazebo_origin_x', -0.90)
        self.declare_parameter('gazebo_origin_y', -0.65)
        self.declare_parameter('target_z', 0.045)
        self.declare_parameter('robot_z', 0.055)
        self.declare_parameter('obstacle_z', 0.055)
        self.declare_parameter('target_update_threshold_m', 0.020)
        self.declare_parameter('obstacle_update_threshold_m', 0.010)
        self.declare_parameter('obstacle_yaw_threshold_deg', 2.0)
        self.declare_parameter('sync_robot_initial_pose', True)
        self.declare_parameter('continuous_robot_sync', False)
        self.declare_parameter('sync_rate_hz', 5.0)

        self.target_pose: Optional[PoseStamped] = None
        self.robot_pose: Optional[PoseStamped] = None
        self.obstacle_points: List[Tuple[float, float, float]] = []
        self.obstacles_received = False

        self.last_target_sent: Optional[Tuple[float, float]] = None
        self.last_robot_sent: Optional[Tuple[float, float, float]] = None
        self.robot_initialized = False
        pool_size = max(1, int(self.get_parameter('obstacle_pool_size').value))
        self.last_obstacles_sent: List[Optional[Tuple[float, float, float, bool]]] = [None] * pool_size
        self.gz_available = shutil.which('gz') is not None

        self.create_subscription(PoseStamped, '/vision/target_pose', self.target_callback, 10)
        self.create_subscription(PoseStamped, '/vision/robot_pose', self.robot_callback, 10)
        self.create_subscription(PoseArray, '/vision/obstacle_poses', self.obstacle_callback, 10)
        period = 1.0 / max(0.2, float(self.get_parameter('sync_rate_hz').value))
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(
            period,
            self.sync,
            clock=self.wall_clock,
        )

        if self.gz_available:
            self.get_logger().info(
                f'Gazebo dynamic sync aktif; obstacle pool={pool_size}'
            )
        else:
            self.get_logger().error('Command `gz` tidak ditemukan; pose sync dinonaktifkan')

    def target_callback(self, msg: PoseStamped) -> None:
        self.target_pose = msg

    def robot_callback(self, msg: PoseStamped) -> None:
        self.robot_pose = msg

    def obstacle_callback(self, msg: PoseArray) -> None:
        self.obstacle_points = []
        for pose in msg.poses:
            q = pose.orientation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z),
            )
            self.obstacle_points.append(
                (float(pose.position.x), float(pose.position.y), yaw)
            )
        self.obstacles_received = True

    @staticmethod
    def yaw_from_pose(msg: PoseStamped) -> float:
        q = msg.pose.orientation
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def map_to_gazebo(self, x: float, y: float) -> Tuple[float, float]:
        return (
            x + float(self.get_parameter('gazebo_origin_x').value),
            y + float(self.get_parameter('gazebo_origin_y').value),
        )

    def set_pose(self, entity: str, x: float, y: float, z: float, yaw: float = 0.0) -> bool:
        world = str(self.get_parameter('world_name').value)
        qz = math.sin(yaw * 0.5)
        qw = math.cos(yaw * 0.5)
        request = (
            f'name: "{entity}" '
            f'position: {{x: {x:.6f}, y: {y:.6f}, z: {z:.6f}}} '
            f'orientation: {{x: 0.0, y: 0.0, z: {qz:.8f}, w: {qw:.8f}}}'
        )
        command = [
            'gz', 'service',
            '-s', f'/world/{world}/set_pose',
            '--reqtype', 'gz.msgs.Pose',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '1000',
            '--req', request,
        ]
        try:
            result = subprocess.run(
                command,
                capture_output=True,
                text=True,
                timeout=1.5,
                check=False,
            )
            if result.returncode != 0:
                self.get_logger().warn(f'set_pose {entity} gagal: {result.stderr.strip()}')
                return False
            return True
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.get_logger().warn(f'set_pose {entity} error: {exc}')
            return False

    def sync_target(self) -> None:
        if self.target_pose is None:
            return
        target_x = self.target_pose.pose.position.x
        target_y = self.target_pose.pose.position.y
        moved = (
            self.last_target_sent is None
            or math.hypot(
                target_x - self.last_target_sent[0],
                target_y - self.last_target_sent[1],
            ) >= float(self.get_parameter('target_update_threshold_m').value)
        )
        if not moved:
            return
        gz_x, gz_y = self.map_to_gazebo(target_x, target_y)
        if self.set_pose(
            str(self.get_parameter('target_entity').value),
            gz_x,
            gz_y,
            float(self.get_parameter('target_z').value),
        ):
            self.last_target_sent = (target_x, target_y)

    def sync_robot(self) -> None:
        sync_initial = bool(self.get_parameter('sync_robot_initial_pose').value)
        continuous = bool(self.get_parameter('continuous_robot_sync').value)
        should_sync = self.robot_pose is not None and (
            continuous or (sync_initial and not self.robot_initialized)
        )
        if not should_sync or self.robot_pose is None:
            return
        robot_x = self.robot_pose.pose.position.x
        robot_y = self.robot_pose.pose.position.y
        yaw = self.yaw_from_pose(self.robot_pose)
        gz_x, gz_y = self.map_to_gazebo(robot_x, robot_y)
        if self.set_pose(
            str(self.get_parameter('robot_entity').value),
            gz_x,
            gz_y,
            float(self.get_parameter('robot_z').value),
            yaw,
        ):
            self.last_robot_sent = (robot_x, robot_y, yaw)
            self.robot_initialized = True
            if not continuous:
                self.get_logger().info('Pose awal Gazebo disamakan dengan robot aktual')

    def sync_obstacles(self) -> None:
        if not self.obstacles_received:
            return

        prefix = str(self.get_parameter('obstacle_entity_prefix').value)
        pool_size = max(1, int(self.get_parameter('obstacle_pool_size').value))
        threshold = float(self.get_parameter('obstacle_update_threshold_m').value)
        yaw_threshold = math.radians(
            float(self.get_parameter('obstacle_yaw_threshold_deg').value)
        )
        obstacle_z = float(self.get_parameter('obstacle_z').value)
        active_count = min(len(self.obstacle_points), pool_size)

        for index in range(pool_size):
            active = index < active_count
            if active:
                map_x, map_y, yaw = self.obstacle_points[index]
                gz_x, gz_y = self.map_to_gazebo(map_x, map_y)
                z = obstacle_z
            else:
                # Park unused models below and outside the arena.
                gz_x = 3.0 + 0.15 * index
                gz_y = 3.0
                z = -0.50
                yaw = 0.0

            last = self.last_obstacles_sent[index]
            yaw_delta = 0.0 if last is None else abs(
                math.atan2(math.sin(yaw - last[2]), math.cos(yaw - last[2]))
            )
            # Balok simetris 180 derajat; pi dan 0 mewakili pose yang sama.
            yaw_delta = min(yaw_delta, abs(math.pi - yaw_delta))
            changed = (
                last is None
                or last[3] != active
                or math.hypot(gz_x - last[0], gz_y - last[1]) >= threshold
                or yaw_delta >= yaw_threshold
            )
            if not changed:
                continue

            if self.set_pose(f'{prefix}{index}', gz_x, gz_y, z, yaw):
                self.last_obstacles_sent[index] = (gz_x, gz_y, yaw, active)

    def sync(self) -> None:
        if not self.gz_available:
            return
        self.sync_target()
        self.sync_robot()
        self.sync_obstacles()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GazeboPoseSync()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
