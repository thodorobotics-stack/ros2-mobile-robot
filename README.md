# ROS 2 Mobile Robot (Humble + Gazebo Classic 11)

Dự án mô phỏng và điều hướng robot di động 2 bánh vi sai trên **ROS 2 Humble (Ubuntu WSL2)**, tích hợp đầy đủ từ mô hình hóa URDF/Xacro, SLAM 2D, tìm đường toàn cục (A\*, RRT\*), bám quỹ đạo (Pure Pursuit + tránh vật cản `/scan`), đến điều hướng bằng Reinforcement Learning (Tabular Q-Learning).

## Cấu trúc Workspace (`src/`)

- `robot_description`: Mô tả robot (`robot.urdf.xacro`), cây TF (`base_footprint -> base_link -> wheels / caster / lidar / imu`), cảm biến 2D LiDAR (`/scan`), IMU (`/imu`), `libgazebo_ros_diff_drive.so` (`/cmd_vel`, `/odom`) và cấu hình RViz2.
- `robot_bringup`: Launch Gazebo (`gazebo.launch.py`), RViz2 (`rviz.launch.py`) và world có vật cản (`obstacles.world`).
- `robot_slam`: Tích hợp `slam_toolbox` (`online_async`), lưu bản đồ 2D tại `maps/my_map.yaml`.
- `robot_planner`:
  - `global_planner_node`: Thuật toán **A\*** và **RRT\*** đọc `/map` hoặc `map_yaml`, xuất quỹ đạo `/plan`.
  - `path_follower_node`: Bộ bám đường **Pure Pursuit** kèm tránh vật cản phản xạ từ `/scan`.
- `robot_rl`: Điều hướng bằng **Reinforcement Learning** (Tabular Q-Learning thuần NumPy, `81x5`), hỗ trợ `mode:=train` và `mode:=eval` (`models/q_table.npy`).

## Cài đặt & Build

```bash
sudo apt update && sudo apt install -y ros-humble-slam-toolbox ros-humble-nav2-map-server
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

## Hướng dẫn chạy nhanh

### 1. Mô phỏng Gazebo + SLAM + RViz2
```bash
# Terminal 1: Gazebo
ros2 launch robot_bringup gazebo.launch.py

# Terminal 2: SLAM
ros2 launch robot_slam slam.launch.py

# Terminal 3 (tùy chọn): Lái tay & lưu bản đồ
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/robot_slam/maps/my_map
```

### 2. Tìm đường A\* / RRT\* & Tự hành (Pure Pursuit)
```bash
# Terminal 1: Gazebo
ros2 launch robot_bringup gazebo.launch.py

# Terminal 2: SLAM (hoặc bỏ qua nếu truyền map_yaml)
ros2 launch robot_slam slam.launch.py use_rviz:=false

# Terminal 3: Planner (astar hoặc rrt_star) + Path Follower + RViz2
ros2 launch robot_planner planner.launch.py planner_type:=astar use_sim_time:=true
```
Trên RViz2, chọn **2D Goal Pose** (`G`) và kéo thả điểm đích trên bản đồ.

### 3. Điều hướng Reinforcement Learning (Q-Learning)
```bash
ros2 launch robot_rl rl_nav.launch.py mode:=train use_sim_time:=true
# Sau khi train:
ros2 launch robot_rl rl_nav.launch.py mode:=eval use_sim_time:=true
```

## Hình ảnh mô phỏng & Đánh giá

### Mô phỏng Gazebo Classic 11 & RViz2
| Gazebo (World + LiDAR Rays) | RViz2 (RobotModel + TF + LaserScan) |
| :---: | :---: |
| ![Gazebo Simulation](plots/gazebo_sim.jpg) | ![RViz2 Visualization](plots/rviz_sim.png) |

### So sánh thuật toán tìm đường (A\* vs RRT\*)
![So sánh A* vs RRT*](plots/planner_benchmark.png)

### Đánh giá Reinforcement Learning (Q-table)
![Đánh giá Q-table](plots/rl_qtable_eval.png)

Xem báo cáo chi tiết tại [REPORT.md](REPORT.md).
