from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package="astar_nav",
            executable="map_server_simple",
            name="map_server_simple",
            output="screen",
            parameters=[{
                "width": 300,
                "height": 200,
                "origin_x": -5.0,
                "origin_y": -10.0,
                "frame_id": "odom",
            }],
        ),
        Node(
            package="astar_nav",
            executable="astar_planner_node",
            name="astar_planner_node",
            output="screen",
            parameters=[{
                "odom_topic": "/model/tugbot/odometry",
                "goal_topic": "/goal",
                "map_topic": "/map",
                "plan_topic": "/plan",
                "inflation_cells": 2,
                "replan_period_s": 1.0,
            }],
        ),
        Node(
            package="astar_nav",
            executable="path_follower_node",
            name="path_follower_node",
            output="screen",
            parameters=[{
                "odom_topic": "/model/tugbot/odometry",
                "cmd_topic": "/model/tugbot/cmd_vel",
                "plan_topic": "/plan",
                "lookahead_m": 0.6,
                "v_max": 0.20,
                "w_max": 0.9,
            }],
        ),
    ])
