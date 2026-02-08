# astar_nav (ROS 2 Humble + Gazebo Sim Harmonic)

A minimal navigation demo for **tugbot** in Gazebo Sim Harmonic using:

- a **static OccupancyGrid** map published on `/map`
- an **A\*** planner that publishes a `nav_msgs/Path` on `/plan`
- a simple **path follower** that publishes `geometry_msgs/Twist` to `/model/tugbot/cmd_vel`

This is intentionally **not Nav2** and **not SLAM**. The goal is a small, reproducible project that demonstrates core robotics skills: grid map representation, A* planning, and velocity control via ROS topics.

---

## Demo

[Full Video](astar-tugbot.webm)
![Demo](astar-tugbot.gif)

---

## What is inside this package

### Nodes

- `map_server_simple`
  - Publishes: `/map` (`nav_msgs/msg/OccupancyGrid`)
  - Static grid map with configurable size, origin, and resolution

- `astar_planner_node`
  - Subscribes: `/map`, `/goal`, `/model/tugbot/odometry`
  - Publishes: `/plan` (`nav_msgs/msg/Path`)
  - A* on an 8-connected grid with obstacle inflation

- `path_follower_node`
  - Subscribes: `/plan`, `/model/tugbot/odometry`
  - Publishes: `/model/tugbot/cmd_vel` (`geometry_msgs/msg/Twist`)
  - Simple lookahead waypoint follower

### Launch

- `demo.launch.py`
  - Starts all three nodes with parameters suitable for tugbot

### Helper script

- `~/ws_astar/send_goal.sh`
  - Publishes a `PoseStamped` goal to `/goal` in frame `odom`

---

## Topic architecture

### Inputs

- `/model/tugbot/odometry` (`nav_msgs/msg/Odometry`)
  - Source: `ros_gz_bridge` (bridged from Gazebo topic `/model/tugbot/odometry`)

- `/goal` (`geometry_msgs/msg/PoseStamped`)
  - Source: helper script or `ros2 topic pub`

- `/map` (`nav_msgs/msg/OccupancyGrid`)
  - Source: `map_server_simple`

### Outputs

- `/plan` (`nav_msgs/msg/Path`)
  - Published by: `astar_planner_node`

- `/model/tugbot/cmd_vel` (`geometry_msgs/msg/Twist`)
  - Published by: `path_follower_node` (bridged to Gazebo topic `/model/tugbot/cmd_vel`)

---

## Requirements

- Ubuntu + **ROS 2 Humble**
- **Gazebo Sim Harmonic**
- ROS-Gazebo integration packages, for example:
  - `ros-humble-ros-gz-bridge`
  - `ros-humble-ros-gz-sim`

---

## Run steps

### 1.1) Start Gazebo and load the tugbot world

```bash
source /opt/ros/humble/setup.bash
ros2 launch ros_gz_sim gz_sim.launch.py
```

In the Gazebo GUI:

- Load or select the world that contains **tugbot**
- Confirm tugbot topics exist:

```bash
gz topic -l | grep -E "model/tugbot/(cmd_vel|odometry)"
```

You should see:

- `/model/tugbot/cmd_vel`
- `/model/tugbot/odometry`

### 1.2) Enable Tugbot:
```bash
gz topic -t /model/tugbot/enable -m gz.msgs.Boolean -p "data: true"
```

---

### 2) Start the ROS <-> Gazebo bridge

Bridge tugbot odometry and velocity commands:

```bash
source /opt/ros/humble/setup.bash

ros2 run ros_gz_bridge parameter_bridge \
/model/tugbot/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist \
/model/tugbot/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry
```

Verify odometry reaches ROS:

```bash
ros2 topic echo /model/tugbot/odometry --once
```

Verify the robot can be driven from ROS:

```bash
ros2 topic pub /model/tugbot/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.0}}" -r 10
```

Stop the robot:

```bash
ros2 topic pub /model/tugbot/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}" -r 10
```

---

### 3) Build the package

```bash
source /opt/ros/humble/setup.bash
cd ~/ws_astar
colcon build --symlink-install
source install/setup.bash
```

---

### 4) Run the A* stack

This starts map publisher, planner, and follower:

```bash
source ~/ws_astar/install/setup.bash
ros2 launch astar_nav demo.launch.py
```

---

### 5) Send a goal

Goals are published in the `odom` frame for simplicity.

Using the helper script:

```bash
~/ws_astar/send_goal.sh 12.0 0.0
~/ws_astar/send_goal.sh 13.0 1.0
```

Or publish directly:

```bash
ros2 topic pub -1 /goal geometry_msgs/msg/PoseStamped "header:
  frame_id: 'odom'
pose:
  position: {x: 12.0, y: 0.0, z: 0.0}
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}"
```

---

## Parameters

### Map (`map_server_simple`)
- `resolution` (meters per cell)
- `width`, `height` (cells)
- `origin_x`, `origin_y` (meters)
- `frame_id` (use `odom` for this demo)

### Planner (`astar_planner_node`)
- `occ_threshold`
- `inflation_cells`
- `replan_period_s`
- `odom_topic`, `goal_topic`, `map_topic`, `plan_topic`

### Follower (`path_follower_node`)
- `lookahead_m`
- `v_max`
- `w_max`
- `k_w`
- `goal_tol_m`
- `odom_topic`, `cmd_topic`, `plan_topic`
