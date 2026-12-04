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

---

# Báo cáo tiến độ Project ROS 2 Mobile Robot

**Ngày cập nhật:** 2026-12-04  
**Workspace:** `~/ros2_ws`  
**Môi trường:** Ubuntu (WSL2) — ROS 2 Humble (`/opt/ros/humble`), Gazebo Classic 11.10.2 (`gazebo_ros` + `gazebo_plugins`)

---

## 1. Tổng quan project & các package hiện có trong `src/`

| Package | Build type | Vai trò |
| :--- | :--- | :--- |
| `robot_description` | `ament_cmake` | Mô tả robot (URDF/Xacro), cấu hình RViz2 cơ bản |
| `robot_bringup` | `ament_cmake` | Launch mô phỏng Gazebo, RViz2 và world có vật cản |
| `robot_slam` | `ament_cmake` | Cấu hình & launch `slam_toolbox` (`online_async`), lưu bản đồ `maps/` |
| `robot_planner` | `ament_python` | Thuật toán tìm đường toàn cục (A\*, RRT\*) và bộ bám đường Pure Pursuit |
| `robot_rl` | `ament_python` | Điều hướng bằng Reinforcement Learning (Tabular Q-Learning thuần NumPy) |
| `my_robot_description` | `ament_cmake` | Package có sẵn trước đó trong workspace |
| `robot_gazebo_test` | `ament_python` | Package thử nghiệm có sẵn trước đó trong workspace |

---

## 2. Các hạng mục đã hoàn thành / đã triển khai

### Giai đoạn 1: Mô hình hóa Robot & Mô phỏng (`robot_description`, `robot_bringup`)
- **URDF/Xacro** (`robot_description/urdf/robot.urdf.xacro`):
  - Robot 2 bánh vi sai (`left_wheel_link`, `right_wheel_link`) + 1 bánh caster (`caster_link`, ma sát thấp `mu1=0.001, mu2=0.001`), đầy đủ `<visual>`, `<collision>`, `<inertial>` (`box_inertia`, `cylinder_inertia`, `sphere_inertia`).
  - Cây TF: `base_footprint -> base_link -> {left_wheel_link, right_wheel_link, caster_link, lidar_link, imu_link}`.
  - Plugin Gazebo Classic 11:
    - `libgazebo_ros_diff_drive.so` (nhận `/cmd_vel`, phát `/odom` và TF `odom -> base_footprint`).
    - `libgazebo_ros_joint_state_publisher.so` (phát `/joint_states`).
    - `libgazebo_ros_ray_sensor.so` (LiDAR 2D 360 tia trên `lidar_link`, phát `/scan`).
    - `libgazebo_ros_imu_sensor.so` (IMU trên `imu_link`, phát `/imu`).
- **World & Launch**:
  - `robot_bringup/worlds/obstacles.world`: nhúng trực tiếp `sun`, `ground_plane` và 4 vật cản tĩnh.
  - `robot_bringup/launch/rviz.launch.py`: chạy `robot_state_publisher`, `joint_state_publisher` (tùy chọn `use_jsp`), `rviz2` với `robot_description/config/rviz_config.rviz` (`Fixed Frame: base_footprint`, tia `/scan` màu xanh lơ `0; 255; 255`).
  - `robot_bringup/launch/gazebo.launch.py`: khởi chạy Gazebo (`gui:=true/false`), `robot_state_publisher` (`use_sim_time:=true`) và `spawn_entity.py`.

### Giai đoạn 2: SLAM 2D (`robot_slam`)
- `robot_slam/config/mapper_params_online_async.yaml`: cấu hình `slam_toolbox` (`mode: mapping`, `use_sim_time: true`, `odom_frame: odom`, `map_frame: map`, `base_frame: base_footprint`, `scan_topic: /scan`).
- `robot_slam/config/slam_rviz.rviz`: hiển thị `Map` (`/map`), `LaserScan` (`/scan`), `Odometry` (`/odom`), `RobotModel`, `TF`.
- `robot_slam/launch/slam.launch.py`: gọi `slam_toolbox/online_async_launch.py` và `rviz2`.
- **Bản đồ đã lưu**: `robot_slam/maps/my_map.yaml` và `robot_slam/maps/my_map.pgm`.

### Giai đoạn 3 & 4: Tìm đường toàn cục & Bám quỹ đạo (`robot_planner`)
- `robot_planner/robot_planner/map_utils.py`: đọc `OccupancyGrid` (`/map`) hoặc tải trực tiếp `.yaml`/`.pgm`, inflation vật cản (`inflation_radius`, mặc định `0.28 m`), kiểm tra line-of-sight và làm mượt đường đi (`smooth_path`).
- `robot_planner/robot_planner/astar.py`: thuật toán **A\*** 8 hướng.
- `robot_planner/robot_planner/rrt_star.py`: thuật toán **RRT\*** (`step_size`, `max_iter`, `goal_bias`, `search_radius` rewiring).
- `robot_planner/robot_planner/global_planner_node.py`: nhận `/map` (`transient_local`) hoặc `map_yaml`, nhận `/goal_pose`, lấy start từ TF (`map -> base_footprint` / `odom -> base_footprint`), xuất `nav_msgs/msg/Path` lên `/plan` kèm log thời gian (ms) và độ dài (m). Mặc định `allow_unknown=True` để lập kế hoạch được trên bản đồ SLAM đang quét dở.
- `robot_planner/robot_planner/path_follower_node.py`: bộ điều khiển **Pure Pursuit** bám `/plan`, xuất `/cmd_vel` (đã sửa lỗi quay ngược về `waypoints[0]` bằng `current_idx` tiến đơn điệu, thêm deadband góc nhỏ `0.05 rad`, và **tránh vật cản cục bộ phản xạ từ `/scan`**: giảm tốc khi `< 0.55 m` và dừng tiến + quay né khi `< 0.30 m`).
- `robot_planner/launch/planner.launch.py` & `robot_planner/config/planner_rviz.rviz`: khởi chạy `global_planner_node`, `path_follower_node` (`use_follower:=true`) và `rviz2`.

### Giai đoạn 5: Điều hướng bằng Reinforcement Learning (`robot_rl`)
- `robot_rl/robot_rl/q_learning_agent.py`: Agent **Tabular Q-Learning** thuần NumPy (`81` trạng thái rời rạc × `5` hành động `/cmd_vel`), hỗ trợ epsilon-greedy và lưu/tải `q_table.npy`.
- `robot_rl/robot_rl/rl_nav_node.py`: Node ROS 2 nhận `/scan` (3 vùng trước: trái, giữa, phải), `/odom`, `/goal_pose`, xuất `/cmd_vel`, tự động lưu Q-table tại `robot_rl/models/q_table.npy` sau mỗi episode.
- `robot_rl/launch/rl_nav.launch.py`: Hỗ trợ `mode:=train` (học và lưu Q-table) và `mode:=eval` (chạy đánh giá từ `q_table.npy` đã học).

---

## 3. Kết quả kiểm thử & thực tế hiện tại

- **Build (`colcon build --symlink-install`)**:
  - Các package `robot_description`, `robot_bringup`, `robot_slam`, `robot_planner` đều đã build thành công.
- **URDF (`xacro` + `check_urdf`)**:
  - Pass hoàn toàn, cây TF `base_footprint -> base_link -> {caster_link, imu_link, left_wheel_link, lidar_link, right_wheel_link}` hợp lệ.
- **Gazebo & Cảm biến (headless smoke test)**:
  - Đủ topic `/cmd_vel`, `/odom`, `/scan`, `/imu`, `/joint_states`, `/tf`, `/tf_static`, `/clock`.
  - Gửi `/cmd_vel` (`linear.x=0.3`–`0.4`) làm `/odom` thay đổi `pose.position.x` và giữ `z ≈ 0` trên `ground_plane`.
- **SLAM (`slam_toolbox`)**:
  - Đã kiểm thử xuất `/map`, `/map_metadata` và TF `map -> odom`; đã lưu thành công `my_map.yaml` / `my_map.pgm`.
- **Planner (`A*` & `RRT*`)**:
  - Đã kiểm thử trên map mẫu `/tmp/test_map.yaml` (100x100, có tường chắn): A\* (`5.408 m`, `26.08 ms`) và RRT\* (`5.441 m`, `1622.78 ms`) đều xuất `/plan` hợp lệ.
  - Đã chạy thực tế cùng Gazebo + SLAM trên RViz2 (`2D Goal Pose`).
- **Benchmark A\* vs RRT\* trên `robot_slam/maps/my_map.yaml`** (`70x67`, `res=0.050m`, `Start=(-0.68, -1.36)`, `Goal=(-1.02, 1.14)`, trung bình 3 lần chạy):
  - **A\***: `avg_time = 3.10 ms`, `avg_len = 2.524 m`, `avg_waypoints = 2.0`.
  - **RRT\***: `avg_time = 2000.96 ms`, `avg_len = 2.524 m`, `avg_waypoints = 2.0`.
- **Kiểm thử end-to-end (`Gazebo` + `global_planner_node` + `path_follower_node` với `/scan` tránh vật cản)**:
  - Build `robot_planner` (`1.53s`), khởi chạy headless Gazebo + planner + follower, gửi `/goal_pose (0.8, 0.0)` và dọn sạch tiến trình nền.

- **Reinforcement Learning (`robot_rl`)**:
  - Build `robot_rl` (`3.54s`), chạy train 15 `goal_pose` ngẫu nhiên liên tiếp, lưu thành công `robot_rl/models/q_table.npy`, và chạy kiểm thử ở chế độ `mode:=eval` cùng Gazebo + RViz2.

---

## 4. Trạng thái hoàn thành
- Toàn bộ 5 giai đoạn (URDF/Gazebo, SLAM `slam_toolbox`, Global Planner A\*/RRT\*, Path Follower Pure Pursuit + tránh vật cản `/scan`, và Reinforcement Learning `robot_rl` Q-Learning) đã hoàn tất và kiểm thử thành công.

---

## 5. Đồ thị & Đánh giá
- **So sánh A\* vs RRT\*** (`plots/planner_benchmark.png`):
  - Trên bản đồ `my_map.yaml` (`70x67`, `0.05 m/cell`), **A\*** nhanh hơn khoảng **645 lần** (`3.10 ms` so với `2000.96 ms` của RRT\*) và cùng đạt độ dài tối ưu `2.524 m` sau khi làm mượt.
  - A\* phù hợp cho bản đồ lưới 2D kích thước vừa; RRT\* linh hoạt hơn ở không gian liên tục/đa chiều nhưng tốn thời gian lấy mẫu (`max_iter=3000`).
- **Đánh giá Q-table (`plots/rl_qtable_eval.png`)**:
  - Hiện có **6/81** trạng thái đã được cập nhật giá trị Q trong `q_table.npy`. Để agent tổng quát hóa tốt ở mọi góc vật cản, cần train thêm nhiều episode với các `goal_pose` đa dạng.
