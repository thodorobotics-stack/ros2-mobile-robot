import math
import random
from dataclasses import dataclass
from typing import List, Optional, Tuple

from robot_planner.map_utils import OccupancyMap


@dataclass
class _Node:
    x: float
    y: float
    parent: int
    cost: float


def plan_rrt_star(
    occ_map: OccupancyMap,
    start_world: Tuple[float, float],
    goal_world: Tuple[float, float],
    step_size: float = 0.25,
    max_iter: int = 3000,
    goal_bias: float = 0.15,
    search_radius: float = 0.6,
    smooth: bool = True,
) -> Optional[List[Tuple[float, float]]]:
    """RRT* planner in 2D continuous world coordinates."""
    sx, sy = start_world
    gx, gy = goal_world
    if not occ_map.is_free(*occ_map.world_to_grid(sx, sy)):
        return None
    if not occ_map.is_free(*occ_map.world_to_grid(gx, gy)):
        return None

    min_x = occ_map.origin_x
    min_y = occ_map.origin_y
    max_x = occ_map.origin_x + occ_map.width * occ_map.resolution
    max_y = occ_map.origin_y + occ_map.height * occ_map.resolution

    nodes: List[_Node] = [_Node(sx, sy, -1, 0.0)]
    best_goal_idx: Optional[int] = None
    best_goal_cost = float('inf')

    for _ in range(max_iter):
        if random.random() < goal_bias:
            rx, ry = gx, gy
        else:
            rx = random.uniform(min_x, max_x)
            ry = random.uniform(min_y, max_y)

        nearest_idx = min(
            range(len(nodes)),
            key=lambda i: (nodes[i].x - rx) ** 2 + (nodes[i].y - ry) ** 2,
        )
        nearest = nodes[nearest_idx]
        dist = math.hypot(rx - nearest.x, ry - nearest.y)
        if dist < 1e-6:
            continue

        scale = min(step_size, dist) / dist
        nx = nearest.x + (rx - nearest.x) * scale
        ny = nearest.y + (ry - nearest.y) * scale

        if not occ_map.line_of_sight_world((nearest.x, nearest.y), (nx, ny)):
            continue

        near_indices = [
            i
            for i, n in enumerate(nodes)
            if math.hypot(n.x - nx, n.y - ny) <= search_radius
        ]

        best_parent = nearest_idx
        best_cost = nearest.cost + math.hypot(nx - nearest.x, ny - nearest.y)
        for i in near_indices:
            cand_cost = nodes[i].cost + math.hypot(nx - nodes[i].x, ny - nodes[i].y)
            if cand_cost < best_cost and occ_map.line_of_sight_world((nodes[i].x, nodes[i].y), (nx, ny)):
                best_parent = i
                best_cost = cand_cost

        new_idx = len(nodes)
        nodes.append(_Node(nx, ny, best_parent, best_cost))

        for i in near_indices:
            rewired_cost = best_cost + math.hypot(nodes[i].x - nx, nodes[i].y - ny)
            if rewired_cost < nodes[i].cost and occ_map.line_of_sight_world((nx, ny), (nodes[i].x, nodes[i].y)):
                nodes[i].parent = new_idx
                nodes[i].cost = rewired_cost

        dist_to_goal = math.hypot(gx - nx, gy - ny)
        if dist_to_goal <= step_size and occ_map.line_of_sight_world((nx, ny), (gx, gy)):
            total_cost = best_cost + dist_to_goal
            if total_cost < best_goal_cost:
                best_goal_cost = total_cost
                best_goal_idx = new_idx

    if best_goal_idx is None:
        return None

    path: List[Tuple[float, float]] = [(gx, gy)]
    cur = best_goal_idx
    while cur != -1:
        path.append((nodes[cur].x, nodes[cur].y))
        cur = nodes[cur].parent
    path.reverse()
    return occ_map.smooth_path(path) if smooth else path
