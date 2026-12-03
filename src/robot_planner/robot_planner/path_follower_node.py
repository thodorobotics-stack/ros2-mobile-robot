import math
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class PathFollowerNode(Node):
    """Pure Pursuit controller that tracks /plan and publishes /cmd_vel."""

    def __init__(self) -> None:
        super().__init__('path_follower_node')

        self.declare_parameter('lookahead_distance', 0.35)
        self.declare_parameter('linear_speed', 0.25)
        self.declare_parameter('max_angular_speed', 1.2)
        self.declare_parameter('goal_tolerance', 0.15)
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('obstacle_stop_dist', 0.30)
        self.declare_parameter('obstacle_slow_dist', 0.55)

        self.waypoints: List[Tuple[float, float]] = []
        self.current_idx: int = 0
        self.path_frame: str = 'map'
        self.min_front_dist: float = float('inf')
        self.front_left_dist: float = float('inf')
        self.front_right_dist: float = float('inf')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        scan_qos = QoSProfile(
            depth=5,
            durability=DurabilityPolicy.VOLATILE,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.plan_sub = self.create_subscription(Path, '/plan', self._plan_cb, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self._scan_cb, scan_qos)

        rate = self.get_parameter('control_rate').get_parameter_value().double_value
        self.timer = self.create_timer(1.0 / max(1.0, rate), self._control_loop)
        self.get_logger().info('PathFollowerNode (Pure Pursuit) ready.')

    def _scan_cb(self, msg: LaserScan) -> None:
        left_min = float('inf')
        right_min = float('inf')
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            if 0.0 <= angle <= 0.55:
                left_min = min(left_min, r)
            elif -0.55 <= angle < 0.0:
                right_min = min(right_min, r)
        self.front_left_dist = left_min
        self.front_right_dist = right_min
        self.min_front_dist = min(left_min, right_min)

    def _plan_cb(self, msg: Path) -> None:
        if not msg.poses:
            self.waypoints = []
            self._stop_robot()
            return
        self.path_frame = msg.header.frame_id or 'map'
        self.waypoints = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.current_idx = 0
        self.get_logger().info(f'Received path with {len(self.waypoints)} waypoints.')

    def _get_robot_pose(self) -> Optional[Tuple[float, float, float]]:
        for frame in (self.path_frame, 'map', 'odom'):
            try:
                tf = self.tf_buffer.lookup_transform(frame, 'base_footprint', rclpy.time.Time())
                t = tf.transform.translation
                q = tf.transform.rotation
                return t.x, t.y, _yaw_from_quat(q.x, q.y, q.z, q.w)
            except TransformException:
                continue
        return None

    def _stop_robot(self) -> None:
        self.cmd_pub.publish(Twist())

    def _control_loop(self) -> None:
        if not self.waypoints:
            return

        pose = self._get_robot_pose()
        if pose is None:
            return
        rx, ry, ryaw = pose

        gx, gy = self.waypoints[-1]
        goal_dist = math.hypot(gx - rx, gy - ry)
        goal_tol = self.get_parameter('goal_tolerance').get_parameter_value().double_value

        if goal_dist <= goal_tol:
            self._stop_robot()
            self.waypoints = []
            self.get_logger().info('Goal reached!')
            return

        lookahead = self.get_parameter('lookahead_distance').get_parameter_value().double_value
        while self.current_idx < len(self.waypoints) - 1:
            wx, wy = self.waypoints[self.current_idx]
            if math.hypot(wx - rx, wy - ry) < lookahead:
                self.current_idx += 1
            else:
                break
        target = self.waypoints[self.current_idx]

        tx, ty = target
        alpha = _normalize_angle(math.atan2(ty - ry, tx - rx) - ryaw)

        v_max = self.get_parameter('linear_speed').get_parameter_value().double_value
        w_max = self.get_parameter('max_angular_speed').get_parameter_value().double_value
        stop_dist = self.get_parameter('obstacle_stop_dist').get_parameter_value().double_value
        slow_dist = self.get_parameter('obstacle_slow_dist').get_parameter_value().double_value

        cmd = Twist()
        if self.min_front_dist < stop_dist:
            cmd.linear.x = 0.0
            cmd.angular.z = -0.5 if self.front_left_dist < self.front_right_dist else 0.5
        elif abs(alpha) > 1.2:
            cmd.linear.x = 0.0
            cmd.angular.z = max(-0.8, min(0.8, 1.0 * alpha))
        else:
            speed_scale = 1.0
            if self.min_front_dist < slow_dist:
                speed_scale = max(0.3, (self.min_front_dist - stop_dist) / max(0.05, slow_dist - stop_dist))
            cmd.linear.x = v_max * max(0.25, 1.0 - abs(alpha) / 1.2) * speed_scale
            if abs(alpha) < 0.05:
                cmd.angular.z = 0.0
            else:
                cmd.angular.z = max(-w_max, min(w_max, 1.2 * alpha))

        self.cmd_pub.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PathFollowerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node._stop_robot()
            node.destroy_node()
            rclpy.shutdown()
