import heapq
import math
from typing import Dict, List, Optional, Tuple

from robot_planner.map_utils import OccupancyMap

_NEIGHBORS_8 = [
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, math.sqrt(2.0)),
    (1, -1, math.sqrt(2.0)),
    (-1, 1, math.sqrt(2.0)),
    (-1, -1, math.sqrt(2.0)),
]


def plan_astar(
    occ_map: OccupancyMap,
    start_world: Tuple[float, float],
    goal_world: Tuple[float, float],
    smooth: bool = True,
) -> Optional[List[Tuple[float, float]]]:
    """8-connected A* planner on an OccupancyMap."""
    start = occ_map.world_to_grid(*start_world)
    goal = occ_map.world_to_grid(*goal_world)

    if not occ_map.is_free(*start) or not occ_map.is_free(*goal):
        return None

    open_heap: List[Tuple[float, int, Tuple[int, int]]] = []
    counter = 0
    g_score: Dict[Tuple[int, int], float] = {start: 0.0}
    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
    closed = set()

    h0 = math.hypot(goal[0] - start[0], goal[1] - start[1])
    heapq.heappush(open_heap, (h0, counter, start))

    while open_heap:
        _, _, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        if current == goal:
            grid_path = [current]
            while current in came_from:
                current = came_from[current]
                grid_path.append(current)
            grid_path.reverse()
            world_path = [occ_map.grid_to_world(gx, gy) for gx, gy in grid_path]
            world_path[0] = start_world
            world_path[-1] = goal_world
            return occ_map.smooth_path(world_path) if smooth else world_path

        closed.add(current)
        cx, cy = current
        cur_g = g_score[current]

        for dx, dy, step_cost in _NEIGHBORS_8:
            nx, ny = cx + dx, cy + dy
            if (nx, ny) in closed or not occ_map.is_free(nx, ny):
                continue
            tentative_g = cur_g + step_cost
            if tentative_g < g_score.get((nx, ny), float('inf')):
                came_from[(nx, ny)] = current
                g_score[(nx, ny)] = tentative_g
                h = math.hypot(goal[0] - nx, goal[1] - ny)
                counter += 1
                heapq.heappush(open_heap, (tentative_g + h, counter, (nx, ny)))

    return None
