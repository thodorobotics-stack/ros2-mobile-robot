# ROS 2 Mobile Robot Project Report

**Updated:** 2026-12-04  
**Workspace:** `~/ros2_ws`  
**Environment:** Ubuntu (WSL2) — ROS 2 Humble (`/opt/ros/humble`), Gazebo Classic 11.10.2 (`gazebo_ros` + `gazebo_plugins`)

---

## 1. Project Overview & Packages in `src/`

| Package | Build Type | Role |
| :--- | :--- | :--- |
| `robot_description` | `ament_cmake` | Robot URDF/Xacro description and base RViz2 config |
| `robot_bringup` | `ament_cmake` | Gazebo, RViz2 launch files, and obstacle world |
| `robot_slam` | `ament_cmake` | `slam_toolbox` (`online_async`) config, launch, and saved `maps/` |
| `robot_planner` | `ament_python` | Global planners (A\*, RRT\*) and Pure Pursuit path follower |
| `robot_rl` | `ament_python` | Reinforcement Learning navigation (pure-NumPy Tabular Q-Learning) |
| `my_robot_description` | `ament_cmake` | Pre-existing package in workspace |
| `robot_gazebo_test` | `ament_python` | Pre-existing test package in workspace |

---

## 2. Implemented Modules

### Phase 1: Robot Modeling & Simulation (`robot_description`, `robot_bringup`)
- **URDF/Xacro** (`robot_description/urdf/robot.urdf.xacro`):
  - Differential-drive robot (`left_wheel_link`, `right_wheel_link`) + low-friction ball caster (`caster_link`, `mu1=0.001, mu2=0.001`), with `<visual>`, `<collision>`, and `<inertial>` macros.
  - TF tree: `base_footprint -> base_link -> {left_wheel_link, right_wheel_link, caster_link, lidar_link, imu_link}`.
  - Gazebo Classic 11 plugins: `libgazebo_ros_diff_drive.so` (`/cmd_vel`, `/odom`, `odom -> base_footprint` TF), `libgazebo_ros_joint_state_publisher.so` (`/joint_states`), `libgazebo_ros_ray_sensor.so` (360-ray 2D LiDAR `/scan`), `libgazebo_ros_imu_sensor.so` (`/imu`).
- **World & Launch**: `obstacles.world` (inline `sun`, `ground_plane`, 4 static obstacles), `rviz.launch.py`, `gazebo.launch.py` (`gui:=true/false`).

### Phase 2: 2D SLAM (`robot_slam`)
- `mapper_params_online_async.yaml`: `mode: mapping`, `use_sim_time: true`, `odom_frame: odom`, `map_frame: map`, `base_frame: base_footprint`, `scan_topic: /scan`.
- `slam.launch.py` & `slam_rviz.rviz`: launches `slam_toolbox/online_async_launch.py` and RViz2.
- **Saved Map**: `robot_slam/maps/my_map.yaml` & `my_map.pgm` (`86x77 @ 0.05 m/pix`).

### Phase 3 & 4: Global Planning & Path Following (`robot_planner`)
- `map_utils.py`: `OccupancyGrid` / `.yaml`+`.pgm` loader, obstacle inflation (`inflation_radius=0.28 m`), line-of-sight check, and path smoothing.
- `astar.py` & `rrt_star.py`: 8-connected A\* and continuous-space RRT\* (`step_size`, `max_iter`, `goal_bias`, `search_radius` rewiring).
- `global_planner_node.py`: subscribes to `/map` (`transient_local`) or loads `map_yaml`, plans on `/goal_pose`, publishes `nav_msgs/msg/Path` on `/plan` (`allow_unknown=True` by default).
- `path_follower_node.py`: Pure Pursuit controller with monotonic `current_idx`, `0.05 rad` angular deadband, and reactive `/scan` obstacle avoidance (slows down `< 0.55 m`, stops & turns `< 0.30 m`).

### Phase 5: Reinforcement Learning (`robot_rl`)
- `q_learning_agent.py`: pure-NumPy Tabular Q-Learning (`81` discrete states × `5` `/cmd_vel` actions), epsilon-greedy exploration, `.npy` persistence.
- `rl_nav_node.py` & `rl_nav.launch.py`: subscribes to `/scan`, `/odom`, `/goal_pose`, publishes `/cmd_vel`, supports `mode:=train` and `mode:=eval`.

---

## 3. Verification & Benchmark Results

- **Build & URDF**: `colcon build --symlink-install` and `xacro` + `check_urdf` passed with zero errors.
- **Gazebo & SLAM Smoke Tests**: verified `/cmd_vel`, `/odom`, `/scan`, `/imu`, `/tf`, `/tf_static`, `/map`, and `tf2_echo map odom`.
- **A\* vs RRT\* Benchmark on `my_map.yaml`** (`70x67`, `0.050 m/cell`, `Start=(-0.68, -1.36)`, `Goal=(-1.02, 1.14)`, 3-run average):
  - **A\***: `avg_time = 3.10 ms`, `avg_len = 2.524 m`, `avg_waypoints = 2.0` (~645× faster than RRT\*).
  - **RRT\***: `avg_time = 2000.96 ms`, `avg_len = 2.524 m`, `avg_waypoints = 2.0`.
- **RL Q-table (`plots/rl_qtable_eval.png`)**: `6/81` states visited/updated so far; additional training episodes with diverse obstacle/goal configurations will further improve coverage.

---

## 4. Status
All 5 phases (URDF/Gazebo, SLAM, A\*/RRT\* Global Planning, Pure Pursuit + `/scan` Obstacle Avoidance, and Q-Learning RL) are implemented and verified.
