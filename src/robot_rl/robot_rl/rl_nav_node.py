import math
import os
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

from robot_rl.q_learning_agent import QLearningAgent

ACTIONS = [
    (0.25, 0.0),   # 0: Forward
    (0.18, 0.6),   # 1: Forward-Left
    (0.18, -0.6),  # 2: Forward-Right
    (0.0, 0.9),    # 3: Rotate Left
    (0.0, -0.9),   # 4: Rotate Right
]


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _normalize_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class RLNavNode(Node):
    """ROS 2 Q-Learning navigation node using /scan, /odom, /goal_pose -> /cmd_vel."""

    def __init__(self) -> None:
        super().__init__('rl_nav_node')

        self.declare_parameter('mode', 'train')
        self.declare_parameter(
            'q_table_path',
            os.path.expanduser('~/ros2_ws/src/robot_rl/models/q_table.npy'),
        )
        self.declare_parameter('control_rate', 10.0)
        self.declare_parameter('goal_tolerance', 0.25)
        self.declare_parameter('collision_dist', 0.22)

        self.mode = self.get_parameter('mode').get_parameter_value().string_value
        self.q_table_path = self.get_parameter('q_table_path').get_parameter_value().string_value

        self.agent = QLearningAgent(num_states=81, num_actions=len(ACTIONS))
        if self.agent.load(self.q_table_path):
            self.get_logger().info(f'Loaded Q-table from {self.q_table_path}')
        else:
            self.get_logger().info('Initialized fresh Q-table (81x5).')

        self.pose: Optional[Tuple[float, float, float]] = None
        self.goal: Optional[Tuple[float, float]] = None
        self.sectors: Tuple[float, float, float] = (10.0, 10.0, 10.0)
        self.prev_state: Optional[int] = None
        self.prev_action: Optional[int] = None
        self.prev_goal_dist: Optional[float] = None
        self.step_count = 0
        self.episode_reward = 0.0

        scan_qos = QoSProfile(
            depth=5,
            durability=DurabilityPolicy.VOLATILE,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self._scan_cb, scan_qos)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self._goal_cb, 10)

        rate = self.get_parameter('control_rate').get_parameter_value().double_value
        self.timer = self.create_timer(1.0 / max(1.0, rate), self._step)
        self.get_logger().info(f'RLNavNode started in mode={self.mode}. Waiting for /goal_pose...')

    def _scan_cb(self, msg: LaserScan) -> None:
        left, front, right = 10.0, 10.0, 10.0
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            ang = msg.angle_min + i * msg.angle_increment
            if 0.35 <= ang <= 1.05:
                left = min(left, r)
            elif -0.35 < ang < 0.35:
                front = min(front, r)
            elif -1.05 <= ang <= -0.35:
                right = min(right, r)
        self.sectors = (left, front, right)

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = (p.x, p.y, _yaw_from_quat(q.x, q.y, q.z, q.w))

    def _goal_cb(self, msg: PoseStamped) -> None:
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.prev_state = None
        self.prev_action = None
        self.prev_goal_dist = None
        self.step_count = 0
        self.episode_reward = 0.0
        self.get_logger().info(f'New RL goal: ({self.goal[0]:.2f}, {self.goal[1]:.2f})')

    def _discretize_dist(self, d: float) -> int:
        if d < 0.45:
            return 0
        if d < 1.0:
            return 1
        return 2

    def _encode_state(self, rx: float, ry: float, ryaw: float, gx: float, gy: float) -> int:
        s_l = self._discretize_dist(self.sectors[0])
        s_f = self._discretize_dist(self.sectors[1])
        s_r = self._discretize_dist(self.sectors[2])
        heading = _normalize_angle(math.atan2(gy - ry, gx - rx) - ryaw)
        if heading > 0.35:
            s_g = 0  # goal left
        elif heading < -0.35:
            s_g = 2  # goal right
        else:
            s_g = 1  # goal front
        return ((s_l * 3 + s_f) * 3 + s_r) * 3 + s_g

    def _stop(self) -> None:
        self.cmd_pub.publish(Twist())

    def _step(self) -> None:
        if self.pose is None or self.goal is None:
            return

        rx, ry, ryaw = self.pose
        gx, gy = self.goal
        goal_dist = math.hypot(gx - rx, gy - ry)
        min_scan = min(self.sectors)

        state = self._encode_state(rx, ry, ryaw, gx, gy)
        goal_tol = self.get_parameter('goal_tolerance').get_parameter_value().double_value
        coll_dist = self.get_parameter('collision_dist').get_parameter_value().double_value

        reached = goal_dist <= goal_tol
        collided = min_scan <= coll_dist
        done = reached or collided

        if self.mode == 'train' and self.prev_state is not None and self.prev_action is not None:
            reward = -0.1
            if self.prev_goal_dist is not None:
                reward += 5.0 * (self.prev_goal_dist - goal_dist)
            if reached:
                reward += 100.0
            elif collided:
                reward -= 50.0
            self.episode_reward += reward
            self.agent.update(self.prev_state, self.prev_action, reward, state, done)

        if done:
            self._stop()
            if self.mode == 'train':
                self.agent.decay_epsilon()
                self.agent.save(self.q_table_path)
            status = 'GOAL REACHED' if reached else 'COLLISION'
            self.get_logger().info(
                f'{status} in {self.step_count} steps | total_reward={self.episode_reward:.2f}'
            )
            self.goal = None
            return

        action = self.agent.select_action(state, explore=(self.mode == 'train'))
        v, w = ACTIONS[action]
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)

        self.prev_state = state
        self.prev_action = action
        self.prev_goal_dist = goal_dist
        self.step_count += 1


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RLNavNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node._stop()
            node.destroy_node()
            rclpy.shutdown()
