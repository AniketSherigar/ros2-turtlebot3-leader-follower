# ROS 2 TurtleBot3 Autonomous Leader-Follower

![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white) ![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white) ![Platform](https://img.shields.io/badge/Robot-TurtleBot3%20Burger-orange) ![Simulation](https://img.shields.io/badge/Sim-Gazebo%20%7C%20RViz2-0EA5E9) ![License](https://img.shields.io/badge/License-MIT-10B981)

Autonomous multi-robot leader-follower navigation package (`lab3pkg`) built for **ROS 2 Humble** and the **TurtleBot3 Burger** as part of the *ROS for Robotic Systems Engineering* lab at **Hochschule Darmstadt**.

The package implements two complementary tracking strategies:
1. **LiDAR-Only Leader Follower (`follower_node`)** — Segments 360° LDS-02 laser scans in $O(N)$ time using the **Jump Distance Algorithm (JDA)** with wrap-around cluster merging, width-based robot filtering, alignment-scaled proportional arcing control, collision backoff, and lost-target recovery.
2. **Odometry Breadcrumb Follower (`breadcrumb_follower_node`)** — Tracks a leader robot's exact trajectory through a **FIFO waypoint queue** derived from `/odom`, preventing corner-cutting around obstacles while maintaining a dynamic queue-length safety buffer.

---

## ROS 2 Node & Topic Architecture

```mermaid
flowchart LR
    subgraph LiDAR["Mode 1: LiDAR JDA Follower (Hardware / Single-Bot)"]
        S1["/scan\nsensor_msgs/LaserScan\n(BEST_EFFORT, depth=1)"] --> N1["follower_node\n(JDA Clustering + Arc P-Control)"]
        N1 --> C1["/cmd_vel\ngeometry_msgs/Twist"]
    end

    subgraph Breadcrumb["Mode 2: Multi-Robot Breadcrumb Follower (Gazebo)"]
        O1["/TB3_1/odom\nnav_msgs/Odometry\n(BEST_EFFORT, depth=10)"] --> N2["breadcrumb_follower_node\n(FIFO Waypoint Queue + 10 Hz P-Control)"]
        O4["/TB3_4/odom\nnav_msgs/Odometry\n(BEST_EFFORT, depth=10)"] --> N2
        N2 --> C4["/TB3_4/cmd_vel\ngeometry_msgs/Twist"]
    end
```

---

## Algorithms & Implementation Details

### 1. LiDAR JDA Follower (`lab3pkg/follower.py`)
* **Jump Distance Segmentation ($O(N)$):** Converts finite `LaserScan` ranges to Cartesian $(x, y)$ coordinates and splits clusters whenever adjacent beam distances exceed `0.20 m`, including **360° wrap-around merging** between the last and first clusters.
* **Leader Identification:** Filters clusters by physical TurtleBot3 Burger dimensions (`0.05 m – 0.30 m` width, `2 – 60` points) and selects the nearest valid cluster centroid.
* **Smooth Arcing Control & Safety:** Uses proportional linear/angular velocity control (`Kp_lin = 0.8`, `Kp_ang = 1.2`) scaled by heading alignment so the robot curves smoothly instead of pivoting in place. Triggers an automatic reverse backoff (`-0.10 m/s`) if the leader enters `< 0.25 m`.
* **Lost-Target Recovery:** Remembers the last seen bearing (`last_seen_angle`) and rotates toward that side for up to 30 scans before halting cleanly.

### 2. FIFO Odometry Breadcrumb Follower (`lab3pkg/breadcrumb_follower.py`)
* **Waypoint Generation:** Subscribes to `/TB3_1/odom` and appends a new `(x, y)` waypoint to a `collections.deque` whenever the leader travels `>= 0.15 m` from the previous crumb.
* **Path Tracking & Safety Buffer:** Runs a `10 Hz` control loop targeting the oldest waypoint (`crumbs[0]`), pops reached crumbs within `0.15 m`, and stops automatically whenever `len(crumbs) <= 3` to preserve a safe following gap.
* **Turn Prioritization:** Extracts follower yaw from quaternion orientation and pauses forward velocity when heading error exceeds `0.5 rad` (~28.6°) to prevent wide overshoot on tight turns.

---

## Key Tunable Parameters

| Node | Parameter | Value | Purpose |
| :--- | :--- | :--- | :--- |
| `follower_node` | `desired_distance` / `safety_distance` | `0.30 m` / `0.25 m` | Target following gap and hard backoff threshold |
| `follower_node` | `jump_threshold` | `0.20 m` | JDA beam-to-beam cluster split threshold |
| `follower_node` | `leader_min_width` – `leader_max_width` | `0.05 m` – `0.30 m` | Cluster width filter for TurtleBot3 Burger chassis |
| `follower_node` | `max_linear` / `max_angular` | `0.20 m/s` / `1.0 rad/s` | Safe TurtleBot3 Burger actuator bounds |
| `breadcrumb_follower_node` | `drop_distance` / `accept_radius` | `0.15 m` / `0.15 m` | Breadcrumb spacing and waypoint arrival radius |
| `breadcrumb_follower_node` | `min_queue` | `3` crumbs | Minimum buffered waypoints before halting |
| `breadcrumb_follower_node` | `max_linear` / `max_angular` | `0.18 m/s` / `1.5 rad/s` | Velocity clamps for multi-robot tracking |

---

## Build & Run (ROS 2 Humble)

### Prerequisites
* Ubuntu 22.04 with **ROS 2 Humble**
* `turtlebot3`, `turtlebot3_gazebo`, `turtlebot3_teleop`

### 1. Build the Package
```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone [https://github.com/AniketSherigar/ros2-turtlebot3-leader-follower.git](https://github.com/AniketSherigar/ros2-turtlebot3-leader-follower.git)
cd ~/ros2_ws
colcon build --packages-select lab3pkg
source install/setup.bash
```

### 2. Run LiDAR JDA Follower
```bash
# On real TurtleBot3 Burger (default /scan and /cmd_vel)
ros2 run lab3pkg follower

# In multi-robot Gazebo simulation (remap to follower namespace, e.g., TB3_4)
ros2 run lab3pkg follower --ros-args -r /scan:=/TB3_4/scan -r /cmd_vel:=/TB3_4/cmd_vel
```

### 3. Run Odometry Breadcrumb Follower (Multi-Robot Gazebo)
```bash
# Terminal 1: Drive leader robot (/TB3_1) via teleop
export TURTLEBOT3_MODEL=burger
ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r __ns:=/TB3_1

# Terminal 2: Start breadcrumb follower tracking /TB3_1 -> /TB3_4
ros2 run lab3pkg breadcrumb_follower
```

---

## Package Structure

```text
lab3pkg/
├── lab3pkg/
│   ├── __init__.py
│   ├── follower.py              # LiDAR JDA clustering & arcing leader-follower
│   └── breadcrumb_follower.py   # FIFO odometry breadcrumb trajectory follower
├── resource/lab3pkg
├── test/                        # ament_flake8, ament_pep257, ament_copyright
├── package.xml
├── setup.cfg
└── setup.py
```
