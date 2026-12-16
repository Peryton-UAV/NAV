"""2D path planning on the SLAM occupancy map, with no-go zones (ROS-free).

All coordinates are in the SLAM map frame (ENU, metres). Altitude is handled separately
by the navigator: the planner works in x/y at the requested height.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field

import numpy as np

Point = tuple[float, float]


def point_in_polygon(x: float, y: float, poly: list[Point]) -> bool:
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xc = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < xc:
                inside = not inside
    return inside


def _segments_intersect(p1, p2, q1, q2) -> bool:
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d1, d2 = orient(q1, q2, p1), orient(q1, q2, p2)
    d3, d4 = orient(p1, p2, q1), orient(p1, p2, q2)
    return (d1 * d2 < 0) and (d3 * d4 < 0)


def segment_hits_polygon(a: Point, b: Point, poly: list[Point]) -> bool:
    if point_in_polygon(*a, poly) or point_in_polygon(*b, poly):
        return True
    n = len(poly)
    return any(_segments_intersect(a, b, poly[i], poly[(i + 1) % n]) for i in range(n))


@dataclass
class NoGoZone:
    name: str
    points: list[Point]
    z_min: float = -1e9
    z_max: float = 1e9

    def applies_at(self, z: float) -> bool:
        return self.z_min <= z <= self.z_max


@dataclass
class OccupancyMap:
    """nav_msgs/OccupancyGrid in plain Python. data: row-major int8, -1 unknown, 0..100 occupied %."""
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    data: np.ndarray = field(repr=False)

    @classmethod
    def from_list(cls, width, height, resolution, origin_x, origin_y, data):
        return cls(width, height, resolution, origin_x, origin_y,
                   np.asarray(data, dtype=np.int8).reshape(height, width))

    def to_cell(self, x: float, y: float) -> tuple[int, int]:
        return int((x - self.origin_x) / self.resolution), int((y - self.origin_y) / self.resolution)

    def to_world(self, cx: int, cy: int) -> Point:
        return (self.origin_x + (cx + 0.5) * self.resolution, self.origin_y + (cy + 0.5) * self.resolution)

    def inside(self, cx: int, cy: int) -> bool:
        return 0 <= cx < self.width and 0 <= cy < self.height


@dataclass
class PlanResult:
    ok: bool
    path: list[Point]
    message: str


class GridPlanner:
    def __init__(self, robot_radius_m: float = 0.5, occupied_threshold: int = 50,
                 unknown_is_free: bool = False):
        self.robot_radius = robot_radius_m
        self.occ_threshold = occupied_threshold
        self.unknown_is_free = unknown_is_free

    # ---- cost map --------------------------------------------------------
    def blocked_mask(self, m: OccupancyMap, zones: list[NoGoZone], z: float) -> np.ndarray:
        blocked = m.data >= self.occ_threshold
        if not self.unknown_is_free:
            blocked |= m.data < 0
        r = int(math.ceil(self.robot_radius / m.resolution))
        if r > 0:
            blocked = _dilate(blocked, r)
        active = [zz for zz in zones if zz.applies_at(z)]
        if active:
            ys, xs = np.mgrid[0:m.height, 0:m.width]
            wx = m.origin_x + (xs + 0.5) * m.resolution
            wy = m.origin_y + (ys + 0.5) * m.resolution
            for zone in active:
                blocked |= _polygon_mask(wx, wy, zone.points, pad=self.robot_radius)
        return blocked

    # ---- planning --------------------------------------------------------
    def plan(self, m: OccupancyMap | None, start: Point, goal: Point, zones: list[NoGoZone],
             z: float) -> PlanResult:
        active = [zz for zz in zones if zz.applies_at(z)]
        for zone in active:
            if point_in_polygon(*goal, zone.points):
                return PlanResult(False, [], f"Goal is inside no-go zone '{zone.name}'")
        if m is None:
            for zone in active:
                if segment_hits_polygon(start, goal, zone.points):
                    return PlanResult(False, [], f"No map yet and the straight line crosses '{zone.name}'")
            return PlanResult(True, [start, goal], "No map yet: straight line")

        blocked = self.blocked_mask(m, zones, z)
        s, g = m.to_cell(*start), m.to_cell(*goal)
        if not m.inside(*g):
            return PlanResult(False, [], "Goal is outside the map")
        if blocked[g[1], g[0]]:
            return PlanResult(False, [], "Goal is in or too close to an obstacle")
        if not m.inside(*s):
            return PlanResult(False, [], "Drone is outside the map")
        blocked[s[1], s[0]] = False                 # never trap ourselves at the start
        cells = _astar(blocked, s, g)
        if cells is None:
            return PlanResult(False, [], "No obstacle-free path to the goal")
        cells = _shortcut(blocked, cells)
        pts = [m.to_world(cx, cy) for cx, cy in cells]
        pts[0], pts[-1] = start, goal
        length = sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))
        return PlanResult(True, pts, f"Path {length:.1f} m, {len(pts) - 1} legs")


def _dilate(mask: np.ndarray, r: int) -> np.ndarray:
    out = mask.copy()
    h, w = mask.shape
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy > r * r or (dx == 0 and dy == 0):
                continue
            ys, yd = (slice(0, h - dy), slice(dy, h)) if dy >= 0 else (slice(-dy, h), slice(0, h + dy))
            xs, xd = (slice(0, w - dx), slice(dx, w)) if dx >= 0 else (slice(-dx, w), slice(0, w + dx))
            out[yd, xd] |= mask[ys, xs]
    return out


def _polygon_mask(wx, wy, poly, pad=0.0) -> np.ndarray:
    inside = np.zeros(wx.shape, dtype=bool)
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        cond = (y1 > wy) != (y2 > wy)
        with np.errstate(divide="ignore", invalid="ignore"):
            xc = x1 + (wy - y1) * (x2 - x1) / (y2 - y1)
        inside ^= cond & (wx < xc)
    if pad > 0:
        for i in range(n):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % n]
            dx, dy = x2 - x1, y2 - y1
            L2 = dx * dx + dy * dy or 1e-12
            t = np.clip(((wx - x1) * dx + (wy - y1) * dy) / L2, 0, 1)
            d2 = (wx - (x1 + t * dx)) ** 2 + (wy - (y1 + t * dy)) ** 2
            inside |= d2 <= pad * pad
    return inside


_NEIGH = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
          (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]


def _astar(blocked: np.ndarray, s, g):
    h, w = blocked.shape
    open_ = [(0.0, s)]
    came = {s: None}
    cost = {s: 0.0}
    while open_:
        _, cur = heapq.heappop(open_)
        if cur == g:
            path = []
            while cur is not None:
                path.append(cur)
                cur = came[cur]
            return path[::-1]
        cx, cy = cur
        for dx, dy, c in _NEIGH:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < w and 0 <= ny < h) or blocked[ny, nx]:
                continue
            if dx and dy and (blocked[cy, nx] or blocked[ny, cx]):
                continue                                    # no corner cutting
            nc = cost[cur] + c
            if nc < cost.get((nx, ny), float("inf")):
                cost[(nx, ny)] = nc
                came[(nx, ny)] = cur
                heapq.heappush(open_, (nc + math.hypot(g[0] - nx, g[1] - ny), (nx, ny)))
    return None


def _line_free(blocked, a, b) -> bool:
    x0, y0 = a
    x1, y1 = b
    n = max(abs(x1 - x0), abs(y1 - y0)) * 2 + 1
    for i in range(n + 1):
        t = i / n
        x = int(round(x0 + (x1 - x0) * t))
        y = int(round(y0 + (y1 - y0) * t))
        if blocked[y, x]:
            return False
    return True


def _shortcut(blocked, cells):
    out = [cells[0]]
    i = 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not _line_free(blocked, cells[i], cells[j]):
            j -= 1
        out.append(cells[j])
        i = j
    return out


# ---- following and trail --------------------------------------------------

@dataclass
class PathFollower:
    """Moves a 'carrot' setpoint along a 3D path at a capped speed."""
    path: list[tuple[float, float, float]]
    speed_mps: float = 1.0
    accept_radius_m: float = 0.3
    _carrot: np.ndarray | None = None
    _seg: int = 0

    def step(self, position, dt: float) -> tuple[tuple[float, float, float], bool]:
        pos = np.asarray(position, dtype=float)
        if self._carrot is None:
            self._carrot = np.asarray(self.path[0], dtype=float)
        lead_limit = 2.0 * max(self.speed_mps, 0.1)          # don't run away from a slow drone
        budget = self.speed_mps * dt if np.linalg.norm(self._carrot - pos) < lead_limit else 0.0
        while budget > 0 and self._seg < len(self.path) - 1:
            target = np.asarray(self.path[self._seg + 1], dtype=float)
            d = np.linalg.norm(target - self._carrot)
            if d <= budget:
                self._carrot, budget = target, budget - d
                self._seg += 1
            else:
                self._carrot = self._carrot + (target - self._carrot) * (budget / d)
                budget = 0
        done = self._seg >= len(self.path) - 1 and np.linalg.norm(pos - self._carrot) < self.accept_radius_m
        return tuple(self._carrot.tolist()), bool(done)


@dataclass
class TrailRecorder:
    """Breadcrumbs of where the drone has actually flown (known-safe space)."""
    spacing_m: float = 0.5
    max_points: int = 5000
    points: list[tuple[float, float, float]] = field(default_factory=list)

    def add(self, p) -> bool:
        p = tuple(float(v) for v in p)
        if not self.points or math.dist(p, self.points[-1]) >= self.spacing_m:
            self.points.append(p)
            if len(self.points) > self.max_points:
                self.points = self.points[::2]
            return True
        return False

    def return_path(self, current) -> list[tuple[float, float, float]]:
        """Path back to the start along the explored trail, skipping loops."""
        if not self.points:
            return []
        pts = [tuple(current)] + self.points[::-1]
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            # jump to the latest trail point that is within 1.5 spacings of the current one (cuts loops)
            j = max((k for k in range(i + 1, len(pts))
                     if math.dist(pts[i], pts[k]) <= self.spacing_m * 1.5), default=i + 1)
            out.append(pts[j])
            i = j
        return out
