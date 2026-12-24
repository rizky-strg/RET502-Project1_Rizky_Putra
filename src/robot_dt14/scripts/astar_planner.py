#!/usr/bin/env python3
"""Small dynamic A* planner for an overhead-camera occupancy grid."""

import heapq
import math
from collections import deque
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import rclpy
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from std_msgs.msg import Bool, String

GridCell = Tuple[int, int]


class AStarPlanner(Node):
    def __init__(self) -> None:
        super().__init__('astar_planner')
        self.declare_parameter('replan_period_s', 0.35)
        self.declare_parameter('occupied_threshold', 50)
        self.declare_parameter('path_frame', 'map')
        self.declare_parameter('fallback_erode_cells', 2)

        self.grid: Optional[OccupancyGrid] = None
        self.robot_pose: Optional[PoseStamped] = None
        self.target_pose: Optional[PoseStamped] = None

        self.create_subscription(OccupancyGrid, '/vision/occupancy_grid', self.grid_callback, 10)
        self.create_subscription(PoseStamped, '/vision/robot_pose', self.robot_callback, 10)
        self.create_subscription(PoseStamped, '/vision/target_pose', self.target_callback, 10)
        self.path_pub = self.create_publisher(Path, '/navigation/path', 10)
        self.status_pub = self.create_publisher(Bool, '/navigation/path_valid', 10)
        self.debug_pub = self.create_publisher(String, '/navigation/planner_status', 10)
        self.last_debug_reason = ''
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(
            float(self.get_parameter('replan_period_s').value),
            self.plan,
            clock=self.wall_clock,
        )
        self.get_logger().info('Dynamic A* planner aktif')

    def grid_callback(self, msg: OccupancyGrid) -> None:
        self.grid = msg

    def robot_callback(self, msg: PoseStamped) -> None:
        self.robot_pose = msg

    def target_callback(self, msg: PoseStamped) -> None:
        self.target_pose = msg

    @staticmethod
    def inside(cell: GridCell, width: int, height: int) -> bool:
        return 0 <= cell[0] < width and 0 <= cell[1] < height

    def world_to_grid(self, x: float, y: float, grid: OccupancyGrid) -> GridCell:
        gx = int((x - grid.info.origin.position.x) / grid.info.resolution)
        gy = int((y - grid.info.origin.position.y) / grid.info.resolution)
        return gx, gy

    @staticmethod
    def grid_to_world(cell: GridCell, grid: OccupancyGrid) -> Tuple[float, float]:
        x = grid.info.origin.position.x + (cell[0] + 0.5) * grid.info.resolution
        y = grid.info.origin.position.y + (cell[1] + 0.5) * grid.info.resolution
        return x, y

    def occupancy(self, grid: OccupancyGrid) -> List[bool]:
        threshold = int(self.get_parameter('occupied_threshold').value)
        return [value < 0 or value >= threshold for value in grid.data]

    @staticmethod
    def cell_index(cell: GridCell, width: int) -> int:
        return cell[1] * width + cell[0]

    def nearest_free(
        self,
        start: GridCell,
        occupied: Sequence[bool],
        width: int,
        height: int,
        max_radius: int = 12,
    ) -> Optional[GridCell]:
        if self.inside(start, width, height) and not occupied[self.cell_index(start, width)]:
            return start
        queue = deque([(start, 0)])
        visited = {start}
        while queue:
            cell, radius = queue.popleft()
            if radius > max_radius:
                break
            if self.inside(cell, width, height) and not occupied[self.cell_index(cell, width)]:
                return cell
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nxt = (cell[0] + dx, cell[1] + dy)
                if nxt not in visited:
                    visited.add(nxt)
                    queue.append((nxt, radius + 1))
        return None

    def neighbors(
        self,
        cell: GridCell,
        occupied: Sequence[bool],
        width: int,
        height: int,
    ) -> Iterable[Tuple[GridCell, float]]:
        x, y = cell
        for dx, dy in (
            (1, 0), (-1, 0), (0, 1), (0, -1),
            (1, 1), (1, -1), (-1, 1), (-1, -1),
        ):
            nxt = (x + dx, y + dy)
            if not self.inside(nxt, width, height):
                continue
            if occupied[self.cell_index(nxt, width)]:
                continue
            if dx != 0 and dy != 0:
                # Prevent diagonal corner cutting through two inflated obstacles.
                side_a = (x + dx, y)
                side_b = (x, y + dy)
                if occupied[self.cell_index(side_a, width)] or occupied[self.cell_index(side_b, width)]:
                    continue
                cost = math.sqrt(2.0)
            else:
                cost = 1.0
            yield nxt, cost

    def astar(
        self,
        start: GridCell,
        goal: GridCell,
        occupied: Sequence[bool],
        width: int,
        height: int,
    ) -> Optional[List[GridCell]]:
        queue: List[Tuple[float, int, GridCell]] = []
        counter = 0
        heapq.heappush(queue, (0.0, counter, start))
        came_from: Dict[GridCell, GridCell] = {}
        g_score: Dict[GridCell, float] = {start: 0.0}
        closed = set()

        while queue:
            _, _, current = heapq.heappop(queue)
            if current in closed:
                continue
            if current == goal:
                path = [current]
                while current in came_from:
                    current = came_from[current]
                    path.append(current)
                path.reverse()
                return path
            closed.add(current)

            for nxt, step_cost in self.neighbors(current, occupied, width, height):
                tentative = g_score[current] + step_cost
                if tentative >= g_score.get(nxt, float('inf')):
                    continue
                came_from[nxt] = current
                g_score[nxt] = tentative
                heuristic = math.hypot(goal[0] - nxt[0], goal[1] - nxt[1])
                counter += 1
                heapq.heappush(queue, (tentative + heuristic, counter, nxt))
        return None

    def line_free(
        self,
        start: GridCell,
        end: GridCell,
        occupied: Sequence[bool],
        width: int,
        height: int,
    ) -> bool:
        x0, y0 = start
        x1, y1 = end
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        while True:
            cell = (x0, y0)
            if not self.inside(cell, width, height) or occupied[self.cell_index(cell, width)]:
                return False
            if x0 == x1 and y0 == y1:
                return True
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy

    def simplify(
        self,
        path: List[GridCell],
        occupied: Sequence[bool],
        width: int,
        height: int,
    ) -> List[GridCell]:
        if len(path) <= 2:
            return path
        simplified = [path[0]]
        anchor = 0
        while anchor < len(path) - 1:
            candidate = len(path) - 1
            while candidate > anchor + 1:
                if self.line_free(path[anchor], path[candidate], occupied, width, height):
                    break
                candidate -= 1
            simplified.append(path[candidate])
            anchor = candidate
        return simplified


    @staticmethod
    def erode_occupied(
        occupied: Sequence[bool],
        width: int,
        height: int,
        cells: int,
    ) -> List[bool]:
        """Shrink the already-inflated obstacle mask by a few grid cells.

        This is only a fallback for conservative camera masks. The outer field
        boundary remains occupied, so the planner can never leave the arena.
        """
        grid = [bool(value) for value in occupied]
        for _ in range(max(0, cells)):
            previous = grid
            updated = previous.copy()
            for y in range(1, height - 1):
                for x in range(1, width - 1):
                    index = y * width + x
                    if not previous[index]:
                        updated[index] = False
                        continue
                    # Morphological erosion with a 3x3 kernel: an obstacle cell
                    # survives only when all surrounding cells are occupied.
                    keep = True
                    for dy in (-1, 0, 1):
                        for dx in (-1, 0, 1):
                            if not previous[(y + dy) * width + (x + dx)]:
                                keep = False
                                break
                        if not keep:
                            break
                    updated[index] = keep
            grid = updated
            for x in range(width):
                grid[x] = True
                grid[(height - 1) * width + x] = True
            for y in range(height):
                grid[y * width] = True
                grid[y * width + width - 1] = True
        return grid

    def report(self, reason: str) -> None:
        self.debug_pub.publish(String(data=reason))
        if reason != self.last_debug_reason:
            self.get_logger().warn(reason)
            self.last_debug_reason = reason

    def publish_empty(self, reason: str) -> None:
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(self.get_parameter('path_frame').value)
        self.path_pub.publish(msg)
        self.status_pub.publish(Bool(data=False))
        self.report(reason)

    def plan(self) -> None:
        if self.grid is None or self.robot_pose is None or self.target_pose is None:
            missing = []
            if self.grid is None:
                missing.append('grid')
            if self.robot_pose is None:
                missing.append('robot_pose')
            if self.target_pose is None:
                missing.append('target_pose')
            self.publish_empty('WAITING: ' + ', '.join(missing))
            return
        grid = self.grid
        width = int(grid.info.width)
        height = int(grid.info.height)
        if width <= 0 or height <= 0 or len(grid.data) != width * height:
            self.publish_empty('INVALID GRID')
            return

        occupied = self.occupancy(grid)
        raw_start = self.world_to_grid(
            self.robot_pose.pose.position.x,
            self.robot_pose.pose.position.y,
            grid,
        )
        raw_goal = self.world_to_grid(
            self.target_pose.pose.position.x,
            self.target_pose.pose.position.y,
            grid,
        )
        start = self.nearest_free(raw_start, occupied, width, height)
        goal = self.nearest_free(raw_goal, occupied, width, height)
        if start is None or goal is None:
            occupied_ratio = sum(occupied) / max(1, len(occupied))
            self.publish_empty(
                f'NO FREE START/GOAL | raw_start={raw_start} raw_goal={raw_goal} '
                f'occupied={occupied_ratio:.1%}'
            )
            return

        cells = self.astar(start, goal, occupied, width, height)
        used_occupied = occupied
        fallback_used = 0

        # Camera masks can be slightly too conservative because shadows and
        # antialiasing make walls look thicker. If the safe map has no route,
        # progressively shrink only the inflated margin by 1-2 cells.
        if not cells:
            max_fallback = max(0, int(self.get_parameter('fallback_erode_cells').value))
            for reduction in range(1, max_fallback + 1):
                relaxed = self.erode_occupied(occupied, width, height, reduction)
                relaxed_start = self.nearest_free(raw_start, relaxed, width, height)
                relaxed_goal = self.nearest_free(raw_goal, relaxed, width, height)
                if relaxed_start is None or relaxed_goal is None:
                    continue
                candidate = self.astar(relaxed_start, relaxed_goal, relaxed, width, height)
                if candidate:
                    cells = candidate
                    start = relaxed_start
                    goal = relaxed_goal
                    used_occupied = relaxed
                    fallback_used = reduction
                    break

        if not cells:
            occupied_ratio = sum(occupied) / max(1, len(occupied))
            self.publish_empty(
                f'NO ROUTE | start={start} goal={goal} occupied={occupied_ratio:.1%} '
                f'fallback={int(self.get_parameter("fallback_erode_cells").value)} cells'
            )
            return
        cells = self.simplify(cells, used_occupied, width, height)

        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = str(self.get_parameter('path_frame').value)
        for cell in cells:
            x, y = self.grid_to_world(cell, grid)
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        # Keep the final goal at the exact target center instead of the cell center.
        path.poses[-1].pose.position.x = self.target_pose.pose.position.x
        path.poses[-1].pose.position.y = self.target_pose.pose.position.y
        self.path_pub.publish(path)
        self.status_pub.publish(Bool(data=True))
        suffix = f' | relaxed={fallback_used} cell(s)' if fallback_used else ''
        self.report(f'PATH OK | waypoints={len(path.poses)} start={start} goal={goal}{suffix}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AStarPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
