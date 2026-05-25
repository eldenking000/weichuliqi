"""Embedded navigation core.

This module keeps the algorithm side only:
1) localize/update map from lidar
2) plan path/frontier
3) compute next setpoint
4) export fixed-size buffers for C-style integration
"""

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, Iterable, List, Optional, Tuple

import numpy as np

# ============================================================
# Basic types and fixed capacities (C-port oriented)
# ============================================================
Cell = Tuple[int, int]
Wall = Tuple[float, float, float, float]

MAX_LIDAR_RAYS = 720
MAX_POINT_CLOUD_POINTS = MAX_LIDAR_RAYS
MAX_PATH_POINTS = 4096
MAX_FRONTIER_CELLS = 4096

EMBEDDED_DEBUG_TRACE = False

def _trace(message: str, *args: Any) -> None:
    if not EMBEDDED_DEBUG_TRACE:
        return
    print(message % args if args else message)

@dataclass(slots=True)
class Pose2D:
    x: float
    y: float
    theta: float

@dataclass(slots=True)
class Scan2D:
    angles: List[float]
    ranges: List[float]

    def validate(self, max_rays: int=MAX_LIDAR_RAYS) -> None:
        if len(self.angles) != len(self.ranges):
            raise ValueError('scan angles/ranges length mismatch')
        if len(self.angles) > max_rays:
            raise ValueError(f'scan ray count exceeds max_rays={max_rays}')

@dataclass(slots=True)
class PipelineStepResult:
    pose: Pose2D
    setpoint: Pose2D
    curr_pts: np.ndarray
    tf_pts: Optional[np.ndarray]
    icp_pose: Optional[Pose2D]
    rmse: Optional[float]
    n_pts: int

@dataclass(slots=True)
class PathBuffer:
    xs: List[float]
    ys: List[float]
    count: int
    capacity: int
    truncated: bool

@dataclass(slots=True)
class FrontierBuffer:
    cells: List[Cell]
    count: int
    capacity: int
    truncated: bool

@dataclass(slots=True)
class ScanBuffer:
    angles: List[float]
    ranges: List[float]
    count: int
    capacity: int

@dataclass(slots=True)
class PointCloudBuffer:
    xs: List[float]
    ys: List[float]
    count: int
    capacity: int
    truncated: bool

@dataclass(slots=True)
class PipelineStepResultC:
    pose: Pose2D
    setpoint: Pose2D
    curr_pts: PointCloudBuffer
    tf_pts: PointCloudBuffer
    icp_pose: Pose2D
    icp_pose_valid: bool
    rmse_m: float
    rmse_valid: bool
    n_pts: int


@dataclass(slots=True)
class PipelineCoreStep:
    """Internal one-tick data bundle, similar to a C struct payload."""

    pose: Dict[str, float]
    setpoint: Dict[str, float]
    curr_pts: np.ndarray
    tf_pts: Optional[np.ndarray]
    icp_pose: Optional[Dict[str, float]]
    rmse: Optional[float]
    n_pts: int


# ============================================================
# Small data-shape helpers (dict <-> struct style)
# ============================================================
def make_pose(x: float, y: float, theta: float) -> Dict[str, float]:
    return {"x": float(x), "y": float(y), "theta": float(theta)}

def make_goal(cell: Iterable[int]) -> Dict[str, Cell]:
    cx, cy = cell
    return {"cell": (int(cx), int(cy))}

def _normalize_pose2d(pose_like: Any) -> Pose2D:
    if isinstance(pose_like, Pose2D):
        return Pose2D(float(pose_like.x), float(pose_like.y), float(pose_like.theta))
    if isinstance(pose_like, dict):
        return Pose2D(
            float(pose_like["x"]),
            float(pose_like["y"]),
            float(pose_like["theta"]),
        )
    raise TypeError("pose input must be Pose2D or dict")

def pose_struct_to_dict(pose: Pose2D) -> Dict[str, float]:
    return make_pose(pose.x, pose.y, pose.theta)

def pose_dict_to_struct(pose: Dict[str, float]) -> Pose2D:
    return Pose2D(float(pose["x"]), float(pose["y"]), float(pose["theta"]))


def _normalize_scan2d(scan_like: Any, max_rays: int = MAX_LIDAR_RAYS) -> Scan2D:
    if isinstance(scan_like, Scan2D):
        scan = Scan2D(
            angles=[float(a) for a in scan_like.angles],
            ranges=[float(r) for r in scan_like.ranges],
        )
    elif isinstance(scan_like, dict):
        scan = Scan2D(
            angles=[float(a) for a in scan_like.get("angles", [])],
            ranges=[float(r) for r in scan_like.get("ranges", [])],
        )
    else:
        raise TypeError("scan input must be Scan2D or dict")
    scan.validate(max_rays=max_rays)
    return scan


def scan_struct_to_buffer(scan: Scan2D, capacity: int = MAX_LIDAR_RAYS) -> ScanBuffer:
    cap = max(0, int(capacity))
    scan = _normalize_scan2d(scan, max_rays=cap)
    angles = [0.0] * cap
    ranges = [0.0] * cap
    for i, (angle, rng) in enumerate(zip(scan.angles, scan.ranges)):
        angles[i] = float(angle)
        ranges[i] = float(rng)
    return ScanBuffer(angles=angles, ranges=ranges, count=len(scan.angles), capacity=cap)

def scan_buffer_to_struct(scan_buf: ScanBuffer) -> Scan2D:
    count = max(0, min(int(scan_buf.count), int(scan_buf.capacity)))
    if len(scan_buf.angles) < count or len(scan_buf.ranges) < count:
        raise ValueError("scan buffer arrays shorter than count")
    return _normalize_scan2d(
        {"angles": scan_buf.angles[:count], "ranges": scan_buf.ranges[:count]},
        max_rays=scan_buf.capacity,
    )


# ============================================================
# Fixed-capacity export helpers (C-array friendly)
# ============================================================
def _fill_fixed_capacity(
    total: int,
    capacity: int,
    fill_value: Any,
    value_at: Callable[[int], Any],
) -> Tuple[List[Any], int, int, bool]:
    cap = max(0, int(capacity))
    out = [fill_value] * cap
    count = min(max(0, int(total)), cap)
    for idx in range(count):
        out[idx] = value_at(idx)
    return (out, count, cap, total > cap)


def _points_to_buffer(
    points: Optional[np.ndarray],
    capacity: int = MAX_POINT_CLOUD_POINTS,
) -> PointCloudBuffer:
    arr = (
        np.asarray(points, dtype=float)
        if points is not None
        else np.empty((0, 2), dtype=float)
    )

    if arr.size == 0:
        pairs, count, cap, truncated = _fill_fixed_capacity(
            total=0,
            capacity=capacity,
            fill_value=(0.0, 0.0),
            value_at=lambda _: (0.0, 0.0),
        )
        xs = [p[0] for p in pairs]
        ys = [p[1] for p in pairs]
        return PointCloudBuffer(
            xs=xs,
            ys=ys,
            count=count,
            capacity=cap,
            truncated=truncated,
        )

    if arr.ndim != 2 or arr.shape[1] != 2:
        raise ValueError("point cloud must be an Nx2 array")

    pairs, count, cap, truncated = _fill_fixed_capacity(
        total=arr.shape[0],
        capacity=capacity,
        fill_value=(0.0, 0.0),
        value_at=lambda idx: (float(arr[idx, 0]), float(arr[idx, 1])),
    )
    xs = [p[0] for p in pairs]
    ys = [p[1] for p in pairs]
    return PointCloudBuffer(xs=xs, ys=ys, count=count, capacity=cap, truncated=truncated)


# ============================================================
# Geometry helpers shared by mapping/planning/control
# ============================================================
def logodds_to_prob(grid: np.ndarray) -> np.ndarray:
    return 1.0 / (1.0 + np.exp(-grid))

def cell_center(cell: Cell, cell_size: float) -> Tuple[float, float]:
    return (cell[0] * cell_size + cell_size / 2, cell[1] * cell_size + cell_size / 2)

def wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi

def ang_diff(angle_a: float, angle_b: float) -> float:
    return (angle_a - angle_b + math.pi) % (2 * math.pi) - math.pi

def pose_to_cell(world: Dict, pose: Dict[str, float]) -> Cell:
    cell_size = world["cell_size_m"]
    return (int(pose["x"] / cell_size), int(pose["y"] / cell_size))

def sample_perimeter(walls: List[Wall], step: float) -> Tuple[List[float], List[float]]:
    obstacles_x: List[float] = []
    obstacles_y: List[float] = []
    for minx, maxx, miny, maxy in walls:
        x = minx
        while x <= maxx:
            obstacles_x.extend([x, x])
            obstacles_y.extend([miny, maxy])
            x += step
        y = miny
        while y <= maxy:
            obstacles_x.extend([minx, maxx])
            obstacles_y.extend([y, y])
            y += step
    return (obstacles_x, obstacles_y)

def ogm_idx(ogm: Dict, x: float, y: float) -> Tuple[int, int]:
    return (int((x - ogm["minx"]) / ogm["res"]), int((y - ogm["miny"]) / ogm["res"]))


# ============================================================
# Persistent runtime state for one navigation session
# ============================================================
@dataclass
class SimulationState:
    world: Dict[str, Any]
    entrance: Cell
    goal: Dict[str, Cell]
    path: List[Tuple[float, float]]
    sensor: Dict[str, Any]
    ogm: Dict[str, Any]
    pose: Dict[str, float]
    settings: Dict[str, Dict[str, Any]]
    icp_prev_pts: Optional[np.ndarray]
    icp_prev_pose: Optional[Dict[str, float]]
    step: int
    astar_pts: Tuple[List[float], List[float]]
    ctrl: Dict[str, float]
    planner: Optional[Dict[str, Any]]
    robot_iface: Optional[Any] = None
    frontier_goal: Optional[Cell] = None
    frontier_candidates: List[Cell] = field(default_factory=list)
    frontier_distances: Dict[Cell, int] = field(default_factory=dict)


# ============================================================
# Occupancy Grid Mapping (OGM)
# ============================================================
def create_ogm(cfg: Dict[str, float], minx: float, miny: float, maxx: float, maxy: float) -> Dict:
    res = cfg['xyreso_m']
    height = int((maxy - miny) / res + cfg['size_eps'])
    width = int((maxx - minx) / res + cfg['size_eps'])
    grid = np.zeros((height, width), dtype=float)
    return {'cfg': cfg, 'grid': grid, 'minx': minx, 'miny': miny, 'res': res}

def update_ogm(ogm: Dict, scan_data: Dict[str, List[float]], pose: Dict[str, float]) -> None:
    grid = ogm['grid']
    height, width = grid.shape
    cfg = ogm['cfg']
    max_range = max(scan_data['ranges']) if scan_data['ranges'] else 0.0
    for rel_angle, dist in zip(scan_data['angles'], scan_data['ranges']):
        rng = min(dist, max_range)
        endx = pose['x'] + rng * math.cos(pose['theta'] + rel_angle)
        endy = pose['y'] + rng * math.sin(pose['theta'] + rel_angle)
        ix0, iy0 = ogm_idx(ogm, pose['x'], pose['y'])
        ix1, iy1 = ogm_idx(ogm, endx, endy)
        if not (0 <= ix0 < width and 0 <= iy0 < height):
            continue
        dx = abs(ix1 - ix0)
        dy = -abs(iy1 - iy0)
        sx = 1 if ix0 < ix1 else -1
        sy = 1 if iy0 < iy1 else -1
        err = dx + dy
        x, y = (ix0, iy0)
        cells: List[Tuple[int, int]] = []
        while True:
            cells.append((x, y))
            if x == ix1 and y == iy1:
                break
            e2 = 2 * err
            if e2 >= dy:
                err += dy
                x += sx
            if e2 <= dx:
                err += dx
                y += sy
        if not cells:
            continue
        hit = dist < max_range - cfg['hit_margin_m']
        traversed = cells[:-1] if hit else cells
        for cx, cy in traversed:
            if 0 <= cx < width and 0 <= cy < height:
                grid[cy, cx] = np.clip(grid[cy, cx] + cfg['l_free'], cfg['l_min'], cfg['l_max'])
        if hit:
            end_cell_x, end_cell_y = cells[-1]
            if 0 <= end_cell_x < width and 0 <= end_cell_y < height:
                grid[end_cell_y, end_cell_x] = np.clip(grid[end_cell_y, end_cell_x] + cfg['l_occ'], cfg['l_min'], cfg['l_max'])


# ============================================================
# Path planning (A*)
# ============================================================
class AStarPlanner:

    def __init__(self, ox, oy, resolution, rr):
        self.resolution = resolution
        self.rr = rr
        self.min_x, self.min_y = (0, 0)
        self.max_x, self.max_y = (0, 0)
        self.obstacle_map = None
        self.x_width, self.y_width = (0, 0)
        self.motion = self.get_motion_model()
        self.calc_obstacle_map(ox, oy)

    class Node:

        def __init__(self, x, y, cost, parent_index):
            self.x = x
            self.y = y
            self.cost = cost
            self.parent_index = parent_index

    def planning(self, sx, sy, gx, gy):
        start_node = self.Node(self.calc_xy_index(sx, self.min_x), self.calc_xy_index(sy, self.min_y), 0.0, -1)
        goal_node = self.Node(self.calc_xy_index(gx, self.min_x), self.calc_xy_index(gy, self.min_y), 0.0, -1)
        open_set, closed_set = (dict(), dict())
        open_set[self.calc_grid_index(start_node)] = start_node
        while True:
            if len(open_set) == 0:
                _trace('Open set is empty..')
                break
            c_id = min(open_set, key=lambda o: open_set[o].cost + self.calc_heuristic(goal_node, open_set[o]))
            current = open_set[c_id]
            if current.x == goal_node.x and current.y == goal_node.y:
                _trace('Find goal')
                goal_node.parent_index = current.parent_index
                goal_node.cost = current.cost
                break
            del open_set[c_id]
            closed_set[c_id] = current
            for i, _ in enumerate(self.motion):
                node = self.Node(current.x + self.motion[i][0], current.y + self.motion[i][1], current.cost + self.motion[i][2], c_id)
                n_id = self.calc_grid_index(node)
                if not self.verify_node(node):
                    continue
                if n_id in closed_set:
                    continue
                if n_id not in open_set:
                    open_set[n_id] = node
                elif open_set[n_id].cost > node.cost:
                    open_set[n_id] = node
        rx, ry = self.calc_final_path(goal_node, closed_set)
        return (rx, ry)

    def calc_final_path(self, goal_node, closed_set):
        rx, ry = ([self.calc_grid_position(goal_node.x, self.min_x)], [self.calc_grid_position(goal_node.y, self.min_y)])
        parent_index = goal_node.parent_index
        while parent_index != -1:
            n = closed_set[parent_index]
            rx.append(self.calc_grid_position(n.x, self.min_x))
            ry.append(self.calc_grid_position(n.y, self.min_y))
            parent_index = n.parent_index
        return (rx, ry)

    @staticmethod
    def calc_heuristic(n1, n2):
        w = 1.0
        return w * math.hypot(n1.x - n2.x, n1.y - n2.y)

    def calc_grid_position(self, index, min_position):
        return index * self.resolution + min_position

    def calc_xy_index(self, position, min_pos):
        return round((position - min_pos) / self.resolution)

    def calc_grid_index(self, node):
        return (node.y - self.min_y) * self.x_width + (node.x - self.min_x)

    def verify_node(self, node):
        px = self.calc_grid_position(node.x, self.min_x)
        py = self.calc_grid_position(node.y, self.min_y)
        if px < self.min_x:
            return False
        if py < self.min_y:
            return False
        if px >= self.max_x:
            return False
        if py >= self.max_y:
            return False
        if self.obstacle_map[node.x][node.y]:
            return False
        return True

    def calc_obstacle_map(self, ox, oy):
        self.min_x = round(min(ox))
        self.min_y = round(min(oy))
        self.max_x = round(max(ox))
        self.max_y = round(max(oy))
        _trace('min_x: %s', self.min_x)
        _trace('min_y: %s', self.min_y)
        _trace('max_x: %s', self.max_x)
        _trace('max_y: %s', self.max_y)
        self.x_width = round((self.max_x - self.min_x) / self.resolution)
        self.y_width = round((self.max_y - self.min_y) / self.resolution)
        _trace('x_width: %s', self.x_width)
        _trace('y_width: %s', self.y_width)
        self.obstacle_map = [[False for _ in range(self.y_width)] for _ in range(self.x_width)]
        for ix in range(self.x_width):
            x = self.calc_grid_position(ix, self.min_x)
            for iy in range(self.y_width):
                y = self.calc_grid_position(iy, self.min_y)
                for iox, ioy in zip(ox, oy):
                    d = math.hypot(iox - x, ioy - y)
                    if d <= self.rr:
                        self.obstacle_map[ix][iy] = True
                        break

    @staticmethod
    def get_motion_model():
        return [[1, 0, 1], [0, 1, 1], [-1, 0, 1], [0, -1, 1], [-1, -1, math.sqrt(2)], [-1, 1, math.sqrt(2)], [1, -1, math.sqrt(2)], [1, 1, math.sqrt(2)]]


# ============================================================
# ICP localization helpers
# ============================================================
EPS = 0.0001
MAX_ITER = 100

def icp_matching(previous_points, current_points):
    H = None
    d_error = np.inf
    prev_error = np.inf
    count = 0
    while d_error >= EPS:
        count += 1
        indexes, error = nearest_neighbor_association(previous_points, current_points)
        rt, tt = svd_motion_estimation(previous_points[:, indexes], current_points)
        current_points = rt @ current_points + tt[:, np.newaxis]
        d_error = prev_error - error
        if d_error < 0:
            break
        prev_error = error
        H = update_homogeneous_matrix(H, rt, tt)
        if d_error <= EPS:
            break
        if MAX_ITER <= count:
            break
    R = np.array(H[0:-1, 0:-1])
    T = np.array(H[0:-1, -1])
    return (R, T)

def update_homogeneous_matrix(Hin, R, T):
    r_size = R.shape[0]
    H = np.zeros((r_size + 1, r_size + 1))
    H[0:r_size, 0:r_size] = R
    H[0:r_size, r_size] = T
    H[r_size, r_size] = 1.0
    if Hin is None:
        return H
    return Hin @ H

def nearest_neighbor_association(previous_points, current_points):
    delta_points = previous_points - current_points
    d = np.linalg.norm(delta_points, axis=0)
    error = sum(d)
    d = np.linalg.norm(np.repeat(current_points, previous_points.shape[1], axis=1) - np.tile(previous_points, (1, current_points.shape[1])), axis=0)
    indexes = np.argmin(d.reshape(current_points.shape[1], previous_points.shape[1]), axis=1)
    return (indexes, error)

def svd_motion_estimation(previous_points, current_points):
    pm = np.mean(previous_points, axis=1)
    cm = np.mean(current_points, axis=1)
    p_shift = previous_points - pm[:, np.newaxis]
    c_shift = current_points - cm[:, np.newaxis]
    W = c_shift @ p_shift.T
    u, _, vh = np.linalg.svd(W)
    R = (u @ vh).T
    t = pm - R @ cm
    return (R, t)


# ============================================================
# Navigation policy helpers (known/unknown map)
# ============================================================
def _resample_path(path: List[Tuple[float, float]], ds: float, eq: float, eps: float) -> List[Tuple[float, float]]:
    if len(path) < 2:
        return path[:]
    cleaned: List[Tuple[float, float]] = [path[0]]
    for px, py in path[1:]:
        if abs(px - cleaned[-1][0]) > eq or abs(py - cleaned[-1][1]) > eq:
            cleaned.append((px, py))
    if len(cleaned) < 2:
        return cleaned
    arc = [0.0]
    for i in range(1, len(cleaned)):
        dx = cleaned[i][0] - cleaned[i - 1][0]
        dy = cleaned[i][1] - cleaned[i - 1][1]
        arc.append(arc[-1] + math.hypot(dx, dy))
    total = arc[-1]
    if total < eps:
        return cleaned
    out: List[Tuple[float, float]] = []
    s = 0.0
    i = 0
    while s <= total and i < len(cleaned) - 1:
        while arc[i + 1] < s and i + 1 < len(arc) - 1:
            i += 1
        seg = arc[i + 1] - arc[i]
        if seg <= eps:
            out.append(cleaned[i])
            s += ds
            continue
        t = (s - arc[i]) / seg
        x = cleaned[i][0] * (1 - t) + cleaned[i + 1][0] * t
        y = cleaned[i][1] * (1 - t) + cleaned[i + 1][1] * t
        out.append((x, y))
        s += ds
    out.append(cleaned[-1])
    return out

def create_planner(world: Dict, step: float, radius: float) -> Dict:
    return {'world': world, 'step': step, 'radius': radius, 'obstacles': ([], []), 'cspace': ([], [])}

def run_astar(plan: Dict, start: Cell, goal: Cell, cfg: Dict[str, float]) -> List[Tuple[float, float]]:
    override = plan.pop('obstacles_override', None)
    if override is not None:
        ox, oy = override
    else:
        ox, oy = sample_perimeter(plan['world']['walls'], cfg['sample_step_m'])
    plan['obstacles'] = (ox, oy)
    sx, sy = cell_center(start, plan['world']['cell_size_m'])
    gx, gy = cell_center(goal, plan['world']['cell_size_m'])
    try:
        astar = AStarPlanner(ox, oy, cfg['sample_step_m'], plan['radius'])
        rx, ry = astar.planning(sx, sy, gx, gy)
    except Exception as exc:
        raise RuntimeError(f'A* planning failed: {exc}') from exc
    if not rx or not ry:
        raise RuntimeError('A* returned empty path')
    try:
        xs: List[float] = []
        ys: List[float] = []
        for ix in range(astar.x_width):
            for iy in range(astar.y_width):
                if astar.obstacle_map[ix][iy]:
                    xs.append(astar.calc_grid_position(ix, astar.min_x))
                    ys.append(astar.calc_grid_position(iy, astar.min_y))
        plan['cspace'] = (xs, ys)
    except Exception:
        plan['cspace'] = ([], [])
    path = list(zip(list(rx)[::-1], list(ry)[::-1]))
    return _resample_path(path, cfg['resample_ds_m'], cfg['equal_eps'], cfg['seg_eps'])

def fallback_path(world: Dict, start: Cell, goal: Cell) -> List[Tuple[float, float]]:
    start_pt = cell_center(start, world['cell_size_m'])
    goal_pt = cell_center(goal, world['cell_size_m'])
    if math.isclose(start_pt[0], goal_pt[0], abs_tol=1e-09) and math.isclose(start_pt[1], goal_pt[1], abs_tol=1e-09):
        return [start_pt]
    return [start_pt, goal_pt]

def initialise_navigation_path(planner: Dict, entrance: Cell, goal_cell: Cell, settings: Dict[str, Dict[str, Any]], mode: str) -> List[Tuple[float, float]]:
    try:
        if mode == 'UNKNOWN':
            return fallback_path(planner['world'], entrance, goal_cell)
        return run_astar(planner, entrance, goal_cell, settings['planning'])
    except RuntimeError as exc:
        _trace('Initial planning failed: %s; using fallback path.', exc)
        return fallback_path(planner['world'], entrance, goal_cell)

def plan_unknown_world(state: SimulationState, start_cell: Cell, goal_cell: Cell) -> List[Tuple[float, float]]:
    # UNKNOWN mode planner:
    # A* runs on obstacles extracted from OGM + static world border.
    planner = create_planner(state.world, state.settings['planning']['sample_step_m'], state.settings['robot']['robot_radius_m'])
    ogm_obstacles = ogm_obstacles_from_map(state.ogm)
    step = state.settings['planning']['sample_step_m']
    border = state.world.get('border', state.settings['world'].get('border_thickness_m', 0.0))
    if border > 0.0:
        size = state.world['size_m']
        border_rects = [(0.0, border, 0.0, size), (size - border, size, 0.0, size), (0.0, size, 0.0, border), (0.0, size, size - border, size)]
        border_samples = sample_perimeter(border_rects, step)
    else:
        border_samples = ([], [])
    if ogm_obstacles[0] and ogm_obstacles[1]:
        ox = list(border_samples[0]) + ogm_obstacles[0]
        oy = list(border_samples[1]) + ogm_obstacles[1]
        planner['obstacles_override'] = (ox, oy)
    elif border_samples[0] and border_samples[1]:
        planner['obstacles_override'] = border_samples
    try:
        path = run_astar(planner, start_cell, goal_cell, state.settings['planning'])
        state.astar_pts = planner['cspace'] if planner['cspace'] else planner['obstacles']
        state.planner = planner
        return path
    except RuntimeError as exc:
        _trace('Unknown-world planning fell back (%s)', exc)
        state.astar_pts = ogm_obstacles
        state.planner = planner
        return []

def ogm_obstacles_from_map(ogm: Dict) -> Tuple[List[float], List[float]]:
    if not ogm:
        return ([], [])
    grid = ogm['grid']
    if grid.size == 0:
        return ([], [])
    cfg = ogm['cfg']
    prob = logodds_to_prob(grid)
    mask = prob >= cfg.get('prob_occ_min', 0.65)
    if not np.any(mask):
        return ([], [])
    res = ogm['res']
    minx = ogm['minx']
    miny = ogm['miny']
    ys, xs = np.nonzero(mask)
    obs_x = (xs * res + minx).tolist()
    obs_y = (ys * res + miny).tolist()
    return (obs_x, obs_y)


# ============================================================
# Local target selection
# ============================================================
def compute_setpoint(ctrl: Dict[str, float], path: List[Tuple[float, float]], pose: Dict[str, float]) -> Dict[str, float]:
    # Pure-pursuit-like rule:
    # 1) find nearest path index to current pose
    # 2) march forward by lookahead arc-length
    # 3) output that path point as setpoint
    if path:
        distances = [math.hypot(px - pose['x'], py - pose['y']) for px, py in path]
        idx = int(np.argmin(distances))
        travel = 0.0
        while travel < ctrl['lookahead_m'] and idx < len(path) - 1:
            travel += math.hypot(path[idx + 1][0] - path[idx][0], path[idx + 1][1] - path[idx][1])
            idx += 1
        goal_x, goal_y = path[idx]
        _trace('Next path point at index %d, distance %.2f m', idx, distances[idx])
    else:
        goal_x, goal_y = (pose['x'], pose['y'])
    return make_pose(goal_x, goal_y, pose['theta'])

def icp_points(pose: Dict[str, float], scan_data: Dict[str, List[float]], cfg: Dict[str, float]) -> np.ndarray:
    points = [(pose['x'] + dist * math.cos(pose['theta'] + angle), pose['y'] + dist * math.sin(pose['theta'] + angle)) for angle, dist in zip(scan_data['angles'], scan_data['ranges']) if 0.0 < dist < cfg['max_range_m'] - 1e-06 and math.isfinite(dist)]
    if points:
        return np.array(points, dtype=float)
    return np.zeros((0, 2), dtype=float)

def icp_match_step(prev_pts: Optional[np.ndarray], curr_pts: Optional[np.ndarray], prev_pose: Optional[Dict[str, float]]) -> Tuple[Optional[Dict[str, float]], Optional[float], int, Optional[np.ndarray]]:
    if prev_pts is None or prev_pose is None or curr_pts is None or (prev_pts.size == 0) or (curr_pts.size == 0):
        return (None, None, 0, None)
    try:
        result = icp_matching(prev_pts.T, curr_pts.T)
        if isinstance(result, tuple) and len(result) == 3 and all((isinstance(val, (int, float)) for val in result)):
            yaw, tx, ty = (float(result[0]), float(result[1]), float(result[2]))
        elif isinstance(result, tuple) and len(result) >= 2:
            R, t = (result[0], result[1])
            yaw = math.atan2(R[1, 0], R[0, 0])
            tx, ty = (float(t[0]), float(t[1]))
        else:
            return (None, None, 0, None)
        fused_x = prev_pose['x'] + tx
        fused_y = prev_pose['y'] + ty
        fused_theta = (prev_pose['theta'] + yaw) % (2 * math.pi)
        pose = make_pose(fused_x, fused_y, fused_theta)
        try:
            rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
            transformed = prev_pts @ rotation.T + np.array([tx, ty])
            if transformed.size and curr_pts.size:
                d2 = ((transformed[:, None, :] - curr_pts[None, :, :]) ** 2).sum(axis=2)
                rmse = float(np.sqrt(d2.min(axis=1).mean()))
                return (pose, rmse, prev_pts.shape[0], transformed)
        except Exception:
            pass
        return (pose, None, prev_pts.shape[0], None)
    except Exception as exc:
        _trace('ICP failed: %s', exc)
        return (None, None, 0, None)

def fuse_icp_pose(settings: Dict[str, Dict], pose: Dict[str, float], icp_pose: Optional[Dict[str, float]], rmse: Optional[float], n_pts: int) -> Optional[Dict[str, float]]:
    cfg = settings['icp_fusion']
    if icp_pose is None or rmse is None:
        return None
    if n_pts < cfg['min_points'] or rmse > cfg['max_rmse_m']:
        return None
    translation_delta = math.hypot(icp_pose['x'] - pose['x'], icp_pose['y'] - pose['y'])
    rotation_deg = abs(math.degrees(ang_diff(icp_pose['theta'], pose['theta'])))
    if translation_delta > cfg['max_trans_m'] or rotation_deg > cfg['max_rot_deg']:
        return None
    if translation_delta < cfg['snap_trans_m'] and rotation_deg < cfg['snap_rot_deg']:
        return icp_pose
    alpha = max(0.0, min(1.0, cfg['alpha']))
    blended_x = (1 - alpha) * pose['x'] + alpha * icp_pose['x']
    blended_y = (1 - alpha) * pose['y'] + alpha * icp_pose['y']
    blended_theta = (pose['theta'] + alpha * ang_diff(icp_pose['theta'], pose['theta'])) % (2 * math.pi)
    return make_pose(blended_x, blended_y, blended_theta)


# ============================================================
# Frontier exploration (UNKNOWN world mode)
# ============================================================
def detect_frontiers(state: SimulationState) -> Tuple[List[Cell], Dict[Cell, int]]:

    def classify(cell: Cell) -> str:
        wx, wy = cell_center(cell, cell_size)
        ix = int((wx - minx) / res)
        iy = int((wy - miny) / res)
        if not (0 <= ix < width and 0 <= iy < height):
            return 'occupied'
        p = prob[iy, ix]
        if p >= occ_thresh:
            return 'occupied'
        if p <= free_thresh:
            return 'free'
        return 'unknown'
    mode = state.settings.get('navigation', {}).get('mode', 'KNOWN').upper()
    if mode != 'UNKNOWN':
        return ([], {})
    ogm = state.ogm
    if not ogm or ogm['grid'].size == 0:
        return ([], {})
    grid = ogm['grid']
    cfg = ogm['cfg']
    prob = logodds_to_prob(grid)
    free_thresh = cfg.get('prob_free_max', 0.35)
    occ_thresh = cfg.get('prob_occ_min', 0.65)
    cell_size = state.world['cell_size_m']
    grid_size = state.world.get('grid_size', int(round(state.world['size_m'] / cell_size)))
    if grid_size <= 0:
        return ([], {})
    width = grid.shape[1]
    height = grid.shape[0]
    minx = ogm['minx']
    miny = ogm['miny']
    res = ogm['res']
    start_cell = pose_to_cell(state.world, state.pose)
    if classify(start_cell) == 'occupied':
        return ([], {})
    queue: 'deque[Cell]' = deque([start_cell])
    distances: Dict[Cell, int] = {start_cell: 0}
    while queue:
        cx, cy = queue.popleft()
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = (cx + dx, cy + dy)
            if not (0 <= nx < grid_size and 0 <= ny < grid_size):
                continue
            cell = (nx, ny)
            if cell in distances:
                continue
            if classify(cell) != 'free':
                continue
            distances[cell] = distances[cx, cy] + 1
            queue.append(cell)
    frontier_cells: List[Cell] = []
    for cell, _ in distances.items():
        cx, cy = cell
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nb = (cx + dx, cy + dy)
            if not (0 <= nb[0] < grid_size and 0 <= nb[1] < grid_size):
                continue
            if classify(nb) == 'unknown':
                frontier_cells.append(cell)
                break
    if not frontier_cells:
        return ([], {})
    frontier_cells.sort(key=lambda cell: (-distances[cell], cell))
    frontier_distances = {cell: distances[cell] for cell in frontier_cells}
    return (frontier_cells, frontier_distances)

def determine_frontier_path(state: SimulationState) -> None:
    if state.frontier_goal == state.goal['cell']:
        _trace('Found matched frontier to goal')
        return
    frontiers, distances = detect_frontiers(state)
    goal_cell = state.goal['cell']
    state.frontier_candidates = frontiers
    state.frontier_distances = distances

    def heading_alignment(cell: Cell) -> float:
        center = cell_center(cell, cell_size)
        dx = center[0] - state.pose['x']
        dy = center[1] - state.pose['y']
        length = math.hypot(dx, dy)
        if length <= 1e-09:
            return 1.0
        return (dx * heading_vec[0] + dy * heading_vec[1]) / length

    def heading_projection(cell: Cell) -> float:
        center = cell_center(cell, cell_size)
        dx = center[0] - state.pose['x']
        dy = center[1] - state.pose['y']
        return dx * heading_vec[0] + dy * heading_vec[1]

    def is_forward(cell: Cell) -> bool:
        center = cell_center(cell, cell_size)
        to_goal = (goal_center[0] - center[0], goal_center[1] - center[1])
        if math.hypot(*to_goal) + tol >= robot_goal_dist:
            return False
        to_robot = (state.pose['x'] - center[0], state.pose['y'] - center[1])
        if to_goal[0] * to_robot[0] + to_goal[1] * to_robot[1] > 0:
            return False
        return heading_alignment(cell) > 0.0
    if not frontiers:
        state.frontier_goal = None
        state.path = []
        return
    cell_size = state.world['cell_size_m']
    goal_center = cell_center(goal_cell, cell_size)
    tol = state.settings.get('app', {}).get('arrival_tolerance_m', 0.1)
    robot_goal_dist = math.hypot(goal_center[0] - state.pose['x'], goal_center[1] - state.pose['y'])
    heading = state.pose['theta']
    heading_vec = (math.cos(heading), math.sin(heading))
    forward = [cell for cell in frontiers if is_forward(cell)]
    pool = forward if forward else frontiers
    best_frontier_cell = max(pool, key=lambda cell: (heading_projection(cell), heading_alignment(cell), distances[cell], -math.hypot(cell_center(cell, cell_size)[0] - goal_center[0], cell_center(cell, cell_size)[1] - goal_center[1])))
    state.frontier_goal = best_frontier_cell
    start_cell = pose_to_cell(state.world, state.pose)
    state.path = plan_unknown_world(state, start_cell, state.frontier_goal)

def determine_navigation_path(state: SimulationState) -> None:
    if state.settings.get('navigation', {}).get('mode', 'KNOWN').upper() == 'UNKNOWN':
        determine_frontier_path(state)
        return
    if state.path:
        return
    state.path = run_astar(
        state.planner,
        state.entrance,
        state.goal['cell'],
        state.settings['planning'],
    )


# ============================================================
# Optional fixed-buffer exports for debug/telemetry
# ============================================================
def export_path_buffer(
    path: List[Tuple[float, float]],
    max_points: int = MAX_PATH_POINTS,
) -> PathBuffer:
    pairs, count, cap, truncated = _fill_fixed_capacity(
        total=len(path),
        capacity=max_points,
        fill_value=(0.0, 0.0),
        value_at=lambda idx: (float(path[idx][0]), float(path[idx][1])),
    )
    xs = [p[0] for p in pairs]
    ys = [p[1] for p in pairs]
    return PathBuffer(xs=xs, ys=ys, count=count, capacity=cap, truncated=truncated)


def export_frontier_buffer(
    frontiers: List[Cell],
    max_cells: int = MAX_FRONTIER_CELLS,
) -> FrontierBuffer:
    cells, count, cap, truncated = _fill_fixed_capacity(
        total=len(frontiers),
        capacity=max_cells,
        fill_value=(0, 0),
        value_at=lambda idx: (int(frontiers[idx][0]), int(frontiers[idx][1])),
    )
    return FrontierBuffer(cells=cells, count=count, capacity=cap, truncated=truncated)


def create_initial_state(
    settings: Dict[str, Dict[str, Any]],
    world: Dict[str, Any],
    entrance,
    goal_cell,
    nav_mode: str,
    sensor: Dict[str, Any],
    ogm: Dict[str, Any],
) -> SimulationState:
    planner = create_planner(
        world,
        settings['planning']['sample_step_m'],
        settings['robot']['robot_radius_m'],
    )
    path = initialise_navigation_path(planner, entrance, goal_cell, settings, nav_mode)
    start_x, start_y = cell_center(entrance, world['cell_size_m'])
    if len(path) >= 2:
        start_heading = math.atan2(path[1][1] - start_y, path[1][0] - start_x)
    else:
        start_heading = 0.0
    astar_pts = planner['cspace'] if planner['cspace'] else planner['obstacles']

    return SimulationState(
        world=world,
        entrance=entrance,
        goal=make_goal(goal_cell),
        path=path,
        sensor=sensor,
        ogm=ogm,
        pose=make_pose(start_x, start_y, start_heading),
        settings=settings,
        icp_prev_pts=None,
        icp_prev_pose=None,
        step=0,
        astar_pts=astar_pts,
        ctrl=settings['setpoing_cfg'].copy(),
        planner=planner,
    )


# ============================================================
# Main embedded pipeline tick
# ============================================================
# Step order (intended to match C implementation):
# 1) read pose+scan into state
# 2) build current ICP cloud
# 3) estimate ICP delta from previous cloud
# 4) optionally fuse ICP pose into motion pose
# 5) update occupancy grid map
# 6) refresh navigation path/frontier
# 7) generate next setpoint

def _pipeline_step_core(
    state: SimulationState,
    pose: Dict[str, float],
    scan_data: Dict[str, Any],
) -> PipelineCoreStep:
    state.pose = pose
    curr_pts = icp_points(pose, scan_data, state.settings['lidar'])
    prev_pts, prev_pose = (state.icp_prev_pts, state.icp_prev_pose)
    icp_pose, rmse, n_pts, tf_pts = icp_match_step(prev_pts, curr_pts, prev_pose)
    state.icp_prev_pts, state.icp_prev_pose = (curr_pts, pose)
    fused_pose = fuse_icp_pose(state.settings, pose, icp_pose, rmse, n_pts)
    if fused_pose is not None:
        pose = fused_pose
    state.pose = pose
    update_ogm(state.ogm, scan_data, pose)
    determine_navigation_path(state)
    setpoint = compute_setpoint(state.ctrl, state.path, pose)
    return PipelineCoreStep(
        pose=pose,
        setpoint=setpoint,
        curr_pts=curr_pts,
        tf_pts=tf_pts,
        icp_pose=icp_pose,
        rmse=rmse,
        n_pts=n_pts,
    )


# ============================================================
# Public embedded-facing one-step API
# ============================================================
def pipeline_step_c_buffers(
    state: SimulationState,
    pose: Pose2D,
    scan: ScanBuffer,
    max_points: int = MAX_POINT_CLOUD_POINTS,
) -> PipelineStepResultC:
    pose_norm = pose_struct_to_dict(_normalize_pose2d(pose))
    scan_norm = scan_buffer_to_struct(scan)
    step = _pipeline_step_core(
        state,
        pose_norm,
        {'angles': scan_norm.angles, 'ranges': scan_norm.ranges},
    )

    curr_buf = _points_to_buffer(step.curr_pts, capacity=max_points)
    tf_buf = _points_to_buffer(step.tf_pts, capacity=max_points)

    if step.icp_pose is None:
        icp_pose = Pose2D(0.0, 0.0, 0.0)
        icp_pose_valid = False
    else:
        icp_pose = Pose2D(
            float(step.icp_pose['x']),
            float(step.icp_pose['y']),
            float(step.icp_pose['theta']),
        )
        icp_pose_valid = True

    rmse_valid = step.rmse is not None
    rmse_m = float(step.rmse) if rmse_valid else 0.0

    return PipelineStepResultC(
        pose=Pose2D(float(step.pose['x']), float(step.pose['y']), float(step.pose['theta'])),
        setpoint=Pose2D(
            float(step.setpoint['x']),
            float(step.setpoint['y']),
            float(step.setpoint['theta']),
        ),
        curr_pts=curr_buf,
        tf_pts=tf_buf,
        icp_pose=icp_pose,
        icp_pose_valid=icp_pose_valid,
        rmse_m=rmse_m,
        rmse_valid=rmse_valid,
        n_pts=int(step.n_pts),
    )

def goal_reached(state: SimulationState, pose: Dict[str, float]) -> bool:
    goal_x, goal_y = cell_center(state.goal['cell'], state.world['cell_size_m'])
    return math.hypot(goal_x - pose['x'], goal_y - pose['y']) <= state.settings['app']['arrival_tolerance_m']
