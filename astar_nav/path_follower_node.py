#!/usr/bin/env python3
import math
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import Twist


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class PathFollower(Node):
    def __init__(self):
        super().__init__("path_follower_node")

        self.declare_parameter("lookahead_m", 0.6)
        self.declare_parameter("v_max", 0.20)
        self.declare_parameter("w_max", 0.9)
        self.declare_parameter("k_w", 1.8)
        self.declare_parameter("goal_tol_m", 0.25)
        self.declare_parameter("odom_topic", "/model/tugbot/odometry")
        self.declare_parameter("cmd_topic", "/model/tugbot/cmd_vel")
        self.declare_parameter("plan_topic", "/plan")

        self.lookahead = float(self.get_parameter("lookahead_m").value)
        self.v_max = float(self.get_parameter("v_max").value)
        self.w_max = float(self.get_parameter("w_max").value)
        self.k_w = float(self.get_parameter("k_w").value)
        self.goal_tol = float(self.get_parameter("goal_tol_m").value)
        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.cmd_topic = str(self.get_parameter("cmd_topic").value)
        self.plan_topic = str(self.get_parameter("plan_topic").value)

        self.sub_plan = self.create_subscription(Path, self.plan_topic, self.on_plan, 10)
        self.sub_odom = self.create_subscription(Odometry, self.odom_topic, self.on_odom, 10)
        self.pub_cmd = self.create_publisher(Twist, self.cmd_topic, 10)

        self.path: List[Tuple[float, float]] = []
        self.odom: Optional[Odometry] = None

        self.timer = self.create_timer(0.05, self.control_step)
        self.get_logger().info("Follower waiting for /plan and tugbot odom")

    def on_plan(self, msg: Path):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.get_logger().info(f"Got plan with {len(self.path)} points")

    def on_odom(self, msg: Odometry):
        self.odom = msg

    def control_step(self):
        if self.odom is None or len(self.path) < 2:
            return

        x = self.odom.pose.pose.position.x
        y = self.odom.pose.pose.position.y
        q = self.odom.pose.pose.orientation
        yaw = yaw_from_quat(q.x, q.y, q.z, q.w)

        gx, gy = self.path[-1]
        dist_to_goal = math.hypot(gx - x, gy - y)
        if dist_to_goal < self.goal_tol:
            self.pub_cmd.publish(Twist())
            return

        target = None
        for px, py in self.path:
            if math.hypot(px - x, py - y) >= self.lookahead:
                target = (px, py)
                break
        if target is None:
            target = self.path[-1]

        tx, ty = target
        angle_to_target = math.atan2(ty - y, tx - x)
        heading_err = wrap_angle(angle_to_target - yaw)

        cmd = Twist()
        cmd.angular.z = max(-self.w_max, min(self.w_max, self.k_w * heading_err))

        turn_scale = max(0.0, 1.0 - abs(heading_err) / 1.2)
        cmd.linear.x = max(0.05, min(self.v_max, self.v_max * turn_scale))

        self.pub_cmd.publish(cmd)


def main():
    rclpy.init()
    node = PathFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
