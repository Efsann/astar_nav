#!/usr/bin/env python3
import math
import heapq
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node

from nav_msgs.msg import OccupancyGrid, Path, Odometry
from geometry_msgs.msg import PoseStamped


@dataclass(frozen=True)
class Cell:
    x: int
    y: int


class AStarPlannerNode(Node):
    def __init__(self):
        super().__init__("astar_planner_node")

        self.declare_parameter("occ_threshold", 50)
        self.declare_parameter("inflation_cells", 2)
        self.declare_parameter("replan_period_s", 1.0)
        self.declare_parameter("odom_topic", "/model/tugbot/odometry")
        self.declare_parameter("goal_topic", "/goal")
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("plan_topic", "/plan")

        self.occ_threshold = int(self.get_parameter("occ_threshold").value)
        self.inflation_cells = int(self.get_parameter("inflation_cells").value)
        self.replan_period_s = float(self.get_parameter("replan_period_s").value)
        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.goal_topic = str(self.get_parameter("goal_topic").value)
        self.map_topic = str(self.get_parameter("map_topic").value)
        self.plan_topic = str(self.get_parameter("plan_topic").value)

        self.sub_map = self.create_subscription(OccupancyGrid, self.map_topic, self.on_map, 1)
        self.sub_odom = self.create_subscription(Odometry, self.odom_topic, self.on_odom, 10)
        self.sub_goal = self.create_subscription(PoseStamped, self.goal_topic, self.on_goal, 10)

        self.pub_plan = self.create_publisher(Path, self.plan_topic, 10)

        self.map_msg: Optional[OccupancyGrid] = None
        self.occ: Optional[List[int]] = None
        self.inflated: Optional[List[int]] = None
        self.odom_msg: Optional[Odometry] = None
        self.goal_msg: Optional[PoseStamped] = None

        self.timer = self.create_timer(self.replan_period_s, self.try_plan)
        self.get_logger().info("A* planner waiting for /map, tugbot odom, and /goal")

    def on_map(self, msg: OccupancyGrid):
        self.map_msg = msg
        self.occ = list(msg.data)
        self.inflated = self.inflate_obstacles(self.occ, msg.info.width, msg.info.height, self.inflation_cells)
        self.get_logger().info(f"Got /map {msg.info.width}x{msg.info.height}, res={msg.info.resolution}")

    def on_odom(self, msg: Odometry):
        self.odom_msg = msg

    def on_goal(self, msg: PoseStamped):
        self.goal_msg = msg
        self.get_logger().info(f"New goal: x={msg.pose.position.x:.2f}, y={msg.pose.position.y:.2f}, frame={msg.header.frame_id}")

    def try_plan(self):
        if self.map_msg is None or self.inflated is None or self.odom_msg is None or self.goal_msg is None:
            return

        start_w = (self.odom_msg.pose.pose.position.x, self.odom_msg.pose.pose.position.y)
        goal_w = (self.goal_msg.pose.position.x, self.goal_msg.pose.position.y)

        start = self.world_to_cell(start_w[0], start_w[1])
        goal = self.world_to_cell(goal_w[0], goal_w[1])

        if start is None or goal is None:
            self.get_logger().warn("Start or goal out of map bounds")
            return

        w = self.map_msg.info.width
        h = self.map_msg.info.height

        if self.is_blocked(start, w) or self.is_blocked(goal, w):
            self.get_logger().warn("Start or goal is occupied after inflation")
            return

        path_cells = self.astar(start, goal, w, h)
        if path_cells is None:
            self.get_logger().warn("No path found")
            return

        plan_msg = Path()
        plan_msg.header.frame_id = self.map_msg.header.frame_id
        plan_msg.header.stamp = self.get_clock().now().to_msg()

        for c in path_cells:
            x, y = self.cell_to_world(c.x, c.y)
            ps = PoseStamped()
            ps.header.frame_id = plan_msg.header.frame_id
            ps.header.stamp = plan_msg.header.stamp
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.position.z = 0.0
            ps.pose.orientation.w = 1.0
            plan_msg.poses.append(ps)

        self.pub_plan.publish(plan_msg)

    def world_to_cell(self, x: float, y: float) -> Optional[Cell]:
        assert self.map_msg is not None
        res = self.map_msg.info.resolution
        ox = self.map_msg.info.origin.position.x
        oy = self.map_msg.info.origin.position.y
        gx = int(math.floor((x - ox) / res))
        gy = int(math.floor((y - oy) / res))
        if gx < 0 or gy < 0 or gx >= self.map_msg.info.width or gy >= self.map_msg.info.height:
            return None
        return Cell(gx, gy)

    def cell_to_world(self, gx: int, gy: int) -> Tuple[float, float]:
        assert self.map_msg is not None
        res = self.map_msg.info.resolution
        ox = self.map_msg.info.origin.position.x
        oy = self.map_msg.info.origin.position.y
        x = ox + (gx + 0.5) * res
        y = oy + (gy + 0.5) * res
        return x, y

    def is_blocked(self, c: Cell, w: int) -> bool:
        assert self.inflated is not None
        idx = c.y * w + c.x
        return self.inflated[idx] >= self.occ_threshold

    def inflate_obstacles(self, occ: List[int], w: int, h: int, r: int) -> List[int]:
        if r <= 0:
            return occ[:]
        inflated = occ[:]
        blocked = [1 if v >= self.occ_threshold else 0 for v in occ]
        for y in range(h):
            for x in range(w):
                if blocked[y * w + x] == 0:
                    continue
                for dy in range(-r, r + 1):
                    for dx in range(-r, r + 1):
                        nx = x + dx
                        ny = y + dy
                        if 0 <= nx < w and 0 <= ny < h:
                            inflated[ny * w + nx] = 100
        return inflated

    def astar(self, start: Cell, goal: Cell, w: int, h: int) -> Optional[List[Cell]]:
        neighbors = [
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))
        ]

        def h_cost(a: Cell, b: Cell) -> float:
            return math.hypot(a.x - b.x, a.y - b.y)

        open_heap: List[Tuple[float, int, Cell]] = []
        heapq.heappush(open_heap, (h_cost(start, goal), 0, start))

        came_from: Dict[Cell, Cell] = {}
        gscore: Dict[Cell, float] = {start: 0.0}
        counter = 0

        while open_heap:
            _, _, current = heapq.heappop(open_heap)
            if current == goal:
                return self.reconstruct_path(came_from, current)

            for dx, dy, step in neighbors:
                nxt = Cell(current.x + dx, current.y + dy)
                if nxt.x < 0 or nxt.y < 0 or nxt.x >= w or nxt.y >= h:
                    continue
                if self.is_blocked(nxt, w):
                    continue

                tentative = gscore[current] + step
                if tentative < gscore.get(nxt, float("inf")):
                    came_from[nxt] = current
                    gscore[nxt] = tentative
                    counter += 1
                    f = tentative + h_cost(nxt, goal)
                    heapq.heappush(open_heap, (f, counter, nxt))

        return None

    def reconstruct_path(self, came_from: Dict[Cell, Cell], current: Cell) -> List[Cell]:
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
        return path


def main():
    rclpy.init()
    node = AStarPlannerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
