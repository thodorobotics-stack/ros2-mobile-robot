# ROS 2 Mobile Robot (Humble + Gazebo Classic 11)

> [Tiếng Việt](README.md) | **English**

A differential-drive mobile robot simulation and navigation project on **ROS 2 Humble (Ubuntu WSL2)**, covering URDF/Xacro modeling, 2D SLAM, global path planning (A\*, RRT\*), path tracking (Pure Pursuit + reactive `/scan` obstacle avoidance), and Reinforcement Learning navigation (Tabular Q-Learning).

## Workspace Structure (`src/`)

- `robot_description`: Robot URDF/Xacro (`robot.urdf.xacro`), TF tree (`base_footprint -> base_link -> wheels / caster / lidar / imu`), 2D LiDAR (`/scan`), IMU (`/imu`), `libgazebo_ros_diff_drive.so` (`/cmd_vel`, `/odom`), and RViz2 config.
- `robot_bringup`: Gazebo (`gazebo.launch.py`), RViz2 (`rviz.launch.py`), and obstacle world (`obstacles.world`).
- `robot_slam`: `slam_toolbox` (`online_async`) configuration & launch, plus saved 2D map (`maps/my_map.yaml`).
- `robot_planner`:
  - `global_planner_node`: **A\*** and **RRT\*** planners reading `/map` or `map_yaml`, publishing `/plan`.
  - `path_follower_node`: **Pure Pursuit** controller with reactive `/scan` obstacle avoidance.
- `robot_rl`: **Reinforcement Learning** navigation (pure-NumPy Tabular Q-Learning, `81x5`), supporting `mode:=train` and `mode:=eval` (`models/q_table.npy`).

## Installation & Build

```bash
sudo apt update && sudo apt install -y ros-humble-slam-toolbox ros-humble-nav2-map-server
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

## Quick Start

### 1. Gazebo + SLAM + RViz2
```bash
# Terminal 1: Gazebo
ros2 launch robot_bringup gazebo.launch.py

# Terminal 2: SLAM
ros2 launch robot_slam slam.launch.py

# Terminal 3 (optional): Teleop & save map
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/robot_slam/maps/my_map
```

### 2. A\* / RRT\* Planning & Autonomous Following (Pure Pursuit)
```bash
# Terminal 1: Gazebo
ros2 launch robot_bringup gazebo.launch.py

# Terminal 2: SLAM (or omit if using map_yaml)
ros2 launch robot_slam slam.launch.py use_rviz:=false

# Terminal 3: Planner (astar or rrt_star) + Path Follower + RViz2
ros2 launch robot_planner planner.launch.py planner_type:=astar use_sim_time:=true
```
In RViz2, select **2D Goal Pose** (`G`) and click-drag a target pose on the map.

### 3. Reinforcement Learning Navigation (Q-Learning)
```bash
ros2 launch robot_rl rl_nav.launch.py mode:=train use_sim_time:=true
# After training:
ros2 launch robot_rl rl_nav.launch.py mode:=eval use_sim_time:=true
```

## Simulation & Evaluation

### Gazebo Classic 11 & RViz2
| Gazebo (World + LiDAR Rays) | RViz2 (RobotModel + TF + LaserScan) |
| :---: | :---: |
| ![Gazebo Simulation](plots/gazebo_sim.jpg) | ![RViz2 Visualization](plots/rviz_sim.png) |

### Global Planner Benchmark (A\* vs RRT\*)
![A* vs RRT* Benchmark](plots/planner_benchmark.png)

### Reinforcement Learning Evaluation (Q-table)
![Q-table Evaluation](plots/rl_qtable_eval.png)

See the full technical report in [REPORT_EN.md](REPORT_EN.md).
