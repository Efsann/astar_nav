#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose, Quaternion


class SimpleMapServer(Node):
    def __init__(self):
        super().__init__("map_server_simple")

        self.declare_parameter("resolution", 0.10)   # meters per cell
        self.declare_parameter("width", 100)         # cells
        self.declare_parameter("height", 100)        # cells
        self.declare_parameter("origin_x", -5.0)     # meters
        self.declare_parameter("origin_y", -5.0)     # meters
        self.declare_parameter("frame_id", "odom")   # keep odom for fast demo

        self.resolution = float(self.get_parameter("resolution").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.origin_x = float(self.get_parameter("origin_x").value)
        self.origin_y = float(self.get_parameter("origin_y").value)
        self.frame_id = str(self.get_parameter("frame_id").value)

        self.pub = self.create_publisher(OccupancyGrid, "/map", 1)

        self.msg = OccupancyGrid()
        self.msg.header.frame_id = self.frame_id
        self.msg.info.resolution = self.resolution
        self.msg.info.width = self.width
        self.msg.info.height = self.height
        self.msg.info.origin = Pose()
        self.msg.info.origin.position.x = self.origin_x
        self.msg.info.origin.position.y = self.origin_y
        self.msg.info.origin.position.z = 0.0
        self.msg.info.origin.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

        grid = [0] * (self.width * self.height)

        def set_rect(x0, y0, x1, y1, occ=100):
            x0c = max(0, min(self.width - 1, x0))
            x1c = max(0, min(self.width - 1, x1))
            y0c = max(0, min(self.height - 1, y0))
            y1c = max(0, min(self.height - 1, y1))
            for y in range(min(y0c, y1c), max(y0c, y1c) + 1):
                for x in range(min(x0c, x1c), max(x0c, x1c) + 1):
                    grid[y * self.width + x] = occ

        # Walls
        set_rect(0, 0, self.width - 1, 0, 100)
        set_rect(0, self.height - 1, self.width - 1, self.height - 1, 100)
        set_rect(0, 0, 0, self.height - 1, 100)
        set_rect(self.width - 1, 0, self.width - 1, self.height - 1, 100)

        # A few obstacles (you can delete these if they do not match your world)
        set_rect(20, 20, 35, 25, 100)
        set_rect(55, 18, 60, 40, 100)
        set_rect(30, 55, 50, 60, 100)
        set_rect(70, 65, 85, 70, 100)

        self.msg.data = grid

        self.timer = self.create_timer(0.5, self.publish_map)
        self.get_logger().info("Publishing /map (static OccupancyGrid) in frame: " + self.frame_id)

    def publish_map(self):
        self.msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.msg)


def main():
    rclpy.init()
    node = SimpleMapServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
