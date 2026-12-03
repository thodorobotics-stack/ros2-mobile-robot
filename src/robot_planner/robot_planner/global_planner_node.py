import time
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformException, TransformListener

from robot_planner.astar import plan_astar
from robot_planner.map_utils import OccupancyMap, path_length
from robot_planner.rrt_star import plan_rrt_star


class GlobalPlannerNode(Node):
    """ROS 2 global planner supporting A* and RRT* on /map or map_yaml."""

    def __init__(self) -> None:
        super().__init__('global_planner_node')

        self.declare_parameter('planner_type', 'astar')
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('inflation_radius', 0.28)
        self.declare_parameter('allow_unknown', True)
        self.declare_parameter('step_size', 0.25)
        self.declare_parameter('max_iter', 3000)
        self.declare_parameter('goal_bias', 0.15)
        self.declare_parameter('rrt_radius', 0.6)
        self.declare_parameter('smooth_path', True)
        self.declare_parameter('use_tf_start', True)
        self.declare_parameter('start_pose', [0.0, 0.0, 0.0])

        self.occ_map: Optional[OccupancyMap] = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', map_qos)
        self.plan_pub = self.create_publisher(Path, '/plan', 10)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self._goal_cb, 10)

        map_yaml = self.get_parameter('map_yaml').get_parameter_value().string_value
        if map_yaml:
            inflation = self.get_parameter('inflation_radius').get_parameter_value().double_value
            allow_unknown = self.get_parameter('allow_unknown').get_parameter_value().bool_value
            self.occ_map, map_msg = OccupancyMap.from_yaml(map_yaml, inflation, allow_unknown)
            map_msg.header.stamp = self.get_clock().now().to_msg()
            self.map_pub.publish(map_msg)
            self.get_logger().info(
                f'Loaded map from {map_yaml} ({self.occ_map.width}x{self.occ_map.height}, '
                f'res={self.occ_map.resolution:.3f}m)'
            )
        else:
            self.map_sub = self.create_subscription(OccupancyGrid, '/map', self._map_cb, map_qos)
            self.get_logger().info('Waiting for OccupancyGrid on /map...')

    def _map_cb(self, msg: OccupancyGrid) -> None:
        inflation = self.get_parameter('inflation_radius').get_parameter_value().double_value
        allow_unknown = self.get_parameter('allow_unknown').get_parameter_value().bool_value
        self.occ_map = OccupancyMap.from_occupancy_grid(msg, inflation, allow_unknown)
        self.get_logger().info(
            f'Received /map ({self.occ_map.width}x{self.occ_map.height}, '
            f'res={self.occ_map.resolution:.3f}m)'
        )

    def _get_start_pose(self) -> Tuple[float, float]:
        if self.get_parameter('use_tf_start').get_parameter_value().bool_value:
            for target_frame in ('map', 'odom'):
                try:
                    tf = self.tf_buffer.lookup_transform(
                        target_frame, 'base_footprint', rclpy.time.Time()
                    )
                    return tf.transform.translation.x, tf.transform.translation.y
                except TransformException:
                    continue
        fallback = self.get_parameter('start_pose').get_parameter_value().double_array_value
        return float(fallback[0]), float(fallback[1])

    def _goal_cb(self, msg: PoseStamped) -> None:
        if self.occ_map is None:
            self.get_logger().warn('Cannot plan: no map loaded yet.')
            return

        start = self._get_start_pose()
        goal = (msg.pose.position.x, msg.pose.position.y)
        planner_type = self.get_parameter('planner_type').get_parameter_value().string_value.lower()
        smooth = self.get_parameter('smooth_path').get_parameter_value().bool_value

        t0 = time.perf_counter()
        if planner_type == 'astar':
            waypoints = plan_astar(self.occ_map, start, goal, smooth=smooth)
        elif planner_type == 'rrt_star':
            waypoints = plan_rrt_star(
                self.occ_map,
                start,
                goal,
                step_size=self.get_parameter('step_size').get_parameter_value().double_value,
                max_iter=self.get_parameter('max_iter').get_parameter_value().integer_value,
                goal_bias=self.get_parameter('goal_bias').get_parameter_value().double_value,
                search_radius=self.get_parameter('rrt_radius').get_parameter_value().double_value,
                smooth=smooth,
            )
        else:
            self.get_logger().error(f'Unknown planner_type: {planner_type}')
            return
        elapsed_ms = (time.perf_counter() - t0) * 1000.0

        if not waypoints:
            self.get_logger().warn(
                f'[{planner_type}] Failed to find path from {start} to {goal} ({elapsed_ms:.2f} ms)'
            )
            return

        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'
        for wx, wy in waypoints:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = wx
            pose.pose.position.y = wy
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)

        self.plan_pub.publish(path_msg)
        length_m = path_length(waypoints)
        self.get_logger().info(
            f'[{planner_type}] Path found: {len(waypoints)} waypoints, '
            f'length={length_m:.3f} m, time={elapsed_ms:.2f} ms'
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GlobalPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
