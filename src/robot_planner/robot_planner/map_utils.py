import math
import os
from typing import List, Optional, Tuple

import numpy as np
import yaml
from nav_msgs.msg import OccupancyGrid


def _read_pgm(pgm_path: str) -> np.ndarray:
    """Read a P5 (binary) or P2 (ASCII) PGM image into a uint8 2D array."""
    with open(pgm_path, 'rb') as f:
        magic = f.readline().strip()
        if magic not in (b'P5', b'P2'):
            raise ValueError(f'Unsupported PGM format: {magic!r}')

        def _next_token() -> bytes:
            while True:
                line = f.readline()
                if not line:
                    raise ValueError('Unexpected EOF in PGM header')
                line = line.strip()
                if line and not line.startswith(b'#'):
                    return line

        dims = _next_token().split()
        while len(dims) < 2:
            dims.extend(_next_token().split())
        width, height = int(dims[0]), int(dims[1])
        maxval = int(_next_token())

        if magic == b'P5':
            raw = f.read(width * height)
            data = np.frombuffer(raw, dtype=np.uint8).reshape((height, width))
        else:
            tokens = f.read().decode('ascii').split()
            data = np.array([int(t) for t in tokens[: width * height]], dtype=np.uint8).reshape(
                (height, width)
            )
        if maxval != 255 and maxval > 0:
            data = (data.astype(np.float32) * (255.0 / maxval)).astype(np.uint8)
        return data


class OccupancyMap:
    """2D occupancy grid with obstacle inflation, coordinate conversion, and ray checks."""

    def __init__(
        self,
        grid: np.ndarray,
        resolution: float,
        origin_x: float,
        origin_y: float,
        inflation_radius: float = 0.28,
        allow_unknown: bool = False,
    ) -> None:
        self.raw_grid = grid  # shape (height, width), values in [-1, 100]
        self.height, self.width = grid.shape
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.allow_unknown = bool(allow_unknown)

        occupied = self.raw_grid >= 50
        if not self.allow_unknown:
            occupied = occupied | (self.raw_grid < 0)

        self.inflated_occupied = self._inflate(occupied, inflation_radius)

    def _inflate(self, occupied: np.ndarray, inflation_radius: float) -> np.ndarray:
        cells = int(math.ceil(max(0.0, inflation_radius) / self.resolution))
        if cells <= 0:
            return occupied.copy()

        inflated = occupied.copy()
        occ_y, occ_x = np.where(occupied)
        if occ_y.size == 0:
            return inflated

        offsets = [
            (dy, dx)
            for dy in range(-cells, cells + 1)
            for dx in range(-cells, cells + 1)
            if dx * dx + dy * dy <= cells * cells
        ]
        for dy, dx in offsets:
            ny = occ_y + dy
            nx = occ_x + dx
            valid = (ny >= 0) & (ny < self.height) & (nx >= 0) & (nx < self.width)
            inflated[ny[valid], nx[valid]] = True
        return inflated

    @classmethod
    def from_occupancy_grid(
        cls,
        msg: OccupancyGrid,
        inflation_radius: float = 0.28,
        allow_unknown: bool = False,
    ) -> 'OccupancyMap':
        arr = np.array(msg.data, dtype=np.int16).reshape((msg.info.height, msg.info.width))
        return cls(
            grid=arr,
            resolution=msg.info.resolution,
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y,
            inflation_radius=inflation_radius,
            allow_unknown=allow_unknown,
        )

    @classmethod
    def from_yaml(
        cls,
        yaml_path: str,
        inflation_radius: float = 0.28,
        allow_unknown: bool = False,
    ) -> Tuple['OccupancyMap', OccupancyGrid]:
        with open(yaml_path, 'r', encoding='utf-8') as f:
            meta = yaml.safe_load(f)

        img_file = meta['image']
        if not os.path.isabs(img_file):
            img_file = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img_file)

        img = _read_pgm(img_file)
        img = np.flipud(img)  # PGM top-down -> ROS OccupancyGrid bottom-up

        negate = int(meta.get('negate', 0))
        occ_thresh = float(meta.get('occupied_thresh', 0.65))
        free_thresh = float(meta.get('free_thresh', 0.196))

        p = img.astype(np.float32) / 255.0
        if negate == 0:
            occ_prob = 1.0 - p
        else:
            occ_prob = p

        grid = np.full(img.shape, -1, dtype=np.int16)
        grid[occ_prob > occ_thresh] = 100
        grid[occ_prob < free_thresh] = 0

        resolution = float(meta['resolution'])
        origin = meta.get('origin', [0.0, 0.0, 0.0])
        origin_x, origin_y = float(origin[0]), float(origin[1])

        occ_map = cls(
            grid=grid,
            resolution=resolution,
            origin_x=origin_x,
            origin_y=origin_y,
            inflation_radius=inflation_radius,
            allow_unknown=allow_unknown,
        )

        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.info.resolution = resolution
        msg.info.width = occ_map.width
        msg.info.height = occ_map.height
        msg.info.origin.position.x = origin_x
        msg.info.origin.position.y = origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = grid.flatten().astype(np.int8).tolist()
        return occ_map, msg

    def in_bounds(self, gx: int, gy: int) -> bool:
        return 0 <= gx < self.width and 0 <= gy < self.height

    def is_free(self, gx: int, gy: int) -> bool:
        if not self.in_bounds(gx, gy):
            return False
        return not bool(self.inflated_occupied[gy, gx])

    def world_to_grid(self, wx: float, wy: float) -> Tuple[int, int]:
        gx = int(math.floor((wx - self.origin_x) / self.resolution))
        gy = int(math.floor((wy - self.origin_y) / self.resolution))
        return gx, gy

    def grid_to_world(self, gx: int, gy: int) -> Tuple[float, float]:
        wx = self.origin_x + (gx + 0.5) * self.resolution
        wy = self.origin_y + (gy + 0.5) * self.resolution
        return wx, wy

    def line_of_sight_world(self, p1: Tuple[float, float], p2: Tuple[float, float]) -> bool:
        dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        steps = max(1, int(math.ceil(dist / (self.resolution * 0.5))))
        for i in range(steps + 1):
            t = i / steps
            wx = p1[0] + t * (p2[0] - p1[0])
            wy = p1[1] + t * (p2[1] - p1[1])
            gx, gy = self.world_to_grid(wx, wy)
            if not self.is_free(gx, gy):
                return False
        return True

    def smooth_path(self, path: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        """Shortcut consecutive waypoints that have unobstructed line of sight."""
        if len(path) <= 2:
            return path
        smoothed = [path[0]]
        idx = 0
        while idx < len(path) - 1:
            next_idx = len(path) - 1
            while next_idx > idx + 1:
                if self.line_of_sight_world(path[idx], path[next_idx]):
                    break
                next_idx -= 1
            smoothed.append(path[next_idx])
            idx = next_idx
        return smoothed


def path_length(path: List[Tuple[float, float]]) -> float:
    return sum(
        math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1])
        for i in range(len(path) - 1)
    )
