import csv
import importlib
import logging
import math
import os
import random
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.figure import Figure
from matplotlib.patches import Circle, Rectangle

from embedded_algorithm import (
    Cell,
    MAX_LIDAR_RAYS,
    MAX_POINT_CLOUD_POINTS,
    PipelineStepResult,
    Pose2D,
    Scan2D,
    SimulationState,
    Wall,
    cell_center,
    create_initial_state,
    create_ogm,
    goal_reached,
    make_pose,
    _pipeline_step_core,
    pipeline_step_c_buffers,
    scan_struct_to_buffer,
    wrap,
)

SIM_MODE = True
THUMB_FIG: Optional[Figure] = None
_LAST_KEY: Optional[str] = None

log = logging.getLogger("maze_app")


DEFAULTS: Dict[str, Dict] = {
    "world": {
        "wall_half_thickness_m": 0.005,
        "border_thickness_m": 0.01,
    },
    "snake_maze": {
        "size_m": 1.80,
        "cell_size_m": 0.45,
        "num_walls": 4,
        "gap_cells": 1,
    },
    "random_maze": {
        "size_m": 1.80,
        "cell_size_m": 0.45,
        "random_wall_count": 9,
        "random_seed": None,
        "candidates_to_list": 3,
        "seed_scan_start": 0,
        "seed_scan_stride": 1,
        "max_attempts_per_page": 10000,
        "segment_len_cells_min": 1,
        "segment_len_cells_max": 2,
        "orientation_bias": 0.5,
    },
    "planning": {
        "sample_step_m": 0.03,
        "resample_ds_m": 0.05,
        "equal_eps": 1e-6,
        "seg_eps": 1e-9,
    },
    "lidar": {
        "num_rays": 360,
        "max_range_m": 3.0,
        "raycast_eps": 1e-6,
    },
    "ogm": {
        "xyreso_m": 0.03,
        "l_free": -0.4,
        "l_occ": 0.85,
        "l_min": -4.0,
        "l_max": 4.0,
        "hit_margin_m": 1e-3,
        "prob_free_max": 0.35,
        "prob_occ_min": 0.65,
        "size_eps": 1e-9,
        "gray_free": 0.9,
        "gray_occ": 0.0,
        "gray_unk": 1.0,
    },
    "icp_fusion": {
        "enabled": True,
        "alpha": 0.1,
        "max_trans_m": 0.20,
        "max_rot_deg": 20.0,
        "min_points": 50,
        "max_rmse_m": 0.05,
        "snap_trans_m": 0.02,
        "snap_rot_deg": 2.0,
    },
    "viz": {
        "main_figsize_in": (14, 10),
        "robot_arrow_len_m": 0.05,
        "robot_arrow_head_m": (0.03, 0.03),
        "ogm_arrow_len_m": 0.05,
        "ogm_arrow_head_m": (0.03, 0.03),
        "lidar_alpha": 0.2,
        "lidar_lw": 0.5,
        "thumb_size_in": (3, 3),
        "pause_s": 0.01,
    },
    "logging": {
        "level": logging.INFO,
        "format": "[%(levelname)s] %(message)s",
        "pose_csv": "pose.csv",
        "lidar_csv": "lidar.csv",
    },
    "app": {
        "arrival_tolerance_m": 0.1,
        "mode": "GOALSEEKING",
        "map_type": "RANDOM",
        "entrance_cell": (0, 0),
        "snake_goal_cell": (3, 3),
        "random_goal_cell": (3, 3),
    },
    "robot": {
        "robot_radius_m": 0.15,
        "turn_angle_rad": math.radians(36),
        "k_ang": 10,
        "v_max_mps": 1.0,
        "dt_s": 0.1,
        "dt_guard_s": 1e-3,
    },
    "setpoing_cfg": {
        "lookahead_m": 0.3,
    },
}


def install_key_to_viz(viz: Dict) -> None:
    """Attach keyboard listeners for the live plot window."""

    def _on_key(event):
        global _LAST_KEY
        _LAST_KEY = event.key

    viz["fig"].canvas.mpl_connect("key_press_event", _on_key)


def consume_last_key() -> Optional[str]:
    """Return and clear the last keyboard key captured by the plot callback."""

    global _LAST_KEY
    key = _LAST_KEY
    _LAST_KEY = None
    return key


def ray_rect_hits(
    px: float,
    py: float,
    dx: float,
    dy: float,
    rect: Wall,
    eps: float,
) -> List[float]:
    """Return parametric hit distances from a ray to an axis-aligned rectangle."""

    minx, maxx, miny, maxy = rect
    hits: List[float] = []

    if abs(dx) > eps:
        for boundary in (minx, maxx):
            t = (boundary - px) / dx
            if t > 0:
                y = py + t * dy
                if miny <= y <= maxy:
                    hits.append(t)

    if abs(dy) > eps:
        for boundary in (miny, maxy):
            t = (boundary - py) / dy
            if t > 0:
                x = px + t * dx
                if minx <= x <= maxx:
                    hits.append(t)

    return hits


def ogm_image(ogm: Dict) -> np.ndarray:
    """Convert log-odds into a greyscale image for plotting."""

    prob = 1 / (1 + np.exp(-ogm["grid"]))
    cfg = ogm["cfg"]
    img = np.full_like(prob, cfg["gray_unk"], dtype=float)
    img = np.where(prob <= cfg["prob_free_max"], cfg["gray_free"], img)
    return np.where(prob >= cfg["prob_occ_min"], cfg["gray_occ"], img)


def _update_cloud(
    viz: Dict,
    key: str,
    ax,
    pts: Optional[np.ndarray],
    style: Dict,
) -> None:
    """Update or create a scatter plot, if points are available."""

    if pts is None or not pts.size:
        return

    obj = viz[key]
    if obj is None:
        viz[key] = ax.scatter(pts[:, 0], pts[:, 1], **style)
    else:
        obj.set_offsets(pts)


def _style_axis(
    axis,
    size: float,
    cell: Optional[float] = None,
    clear: bool = False,
    title: Optional[str] = None,
    xlabel: Optional[str] = None,
    ylabel: Optional[str] = None,
) -> None:
    """Apply a consistent style to the visualisation axes."""

    if clear:
        axis.clear()
    axis.set_xlim(0, size)
    axis.set_ylim(0, size)
    axis.set_box_aspect(1)
    axis.set_aspect("equal", adjustable="box")
    if cell is not None:
        ticks = np.arange(0, size + 1e-9, cell)
        axis.set_xticks(ticks)
        axis.set_yticks(ticks)
    axis.grid(True)
    if title is not None:
        axis.set_title(title)
    if xlabel is not None:
        axis.set_xlabel(xlabel)
    if ylabel is not None:
        axis.set_ylabel(ylabel)


def _apply_dedup_legend(axis) -> None:
    """Render a legend with duplicate labels removed."""

    handles, labels = axis.get_legend_handles_labels()
    if labels:
        legend_entries = dict(zip(labels, handles))
        axis.legend(legend_entries.values(), legend_entries.keys())


def maze_base(wcfg: Dict[str, float], size: float, cell: float) -> Dict:
    """Create the basic maze structure shared by all generators."""

    return {
        "size_m": size,
        "cell_size_m": cell,
        "grid_size": int(round(size / cell)),
        "barriers": [],
        "walls": [],
        "w_half": wcfg["wall_half_thickness_m"],
        "border": wcfg["border_thickness_m"],
    }


def add_walls(maze: Dict) -> None:
    """Populate the thickened wall rectangles, including the border."""

    wall_half = maze["w_half"]
    walls = [
        (
            barrier["minx"],
            barrier["maxx"],
            barrier["y"] - wall_half,
            barrier["y"] + wall_half,
        )
        if barrier["orientation"] == "H"
        else (
            barrier["x"] - wall_half,
            barrier["x"] + wall_half,
            barrier["miny"],
            barrier["maxy"],
        )
        for barrier in maze["barriers"]
    ]

    size = maze["size_m"]
    border = maze["border"]
    walls += [
        (0, border, 0, size),
        (size - border, size, 0, size),
        (0, size, 0, border),
        (0, size, size - border, size),
    ]
    maze["walls"] = walls


def build_snake(wcfg: Dict[str, float], cfg: Dict[str, float]) -> Dict:
    """Create the deterministic snake maze."""

    maze = maze_base(wcfg, cfg["size_m"], cfg["cell_size_m"])
    gap = max(1, int(cfg["gap_cells"])) * cfg["cell_size_m"]

    for i in range(1, int(cfg["num_walls"]) + 1):
        y = i * cfg["cell_size_m"]
        if y >= cfg["size_m"]:
            break

        if i % 2:
            minx, maxx = 0.0, max(0.0, cfg["size_m"] - gap)
        else:
            minx, maxx = min(cfg["size_m"], gap), cfg["size_m"]

        maze["barriers"].append(
            {
                "orientation": "H",
                "y": float(y),
                "minx": float(minx),
                "maxx": float(maxx),
            }
        )

    add_walls(maze)
    return maze


def build_random(wcfg: Dict[str, float], cfg: Dict[str, float]) -> Dict:
    """Create a randomised maze using the supplied configuration."""

    maze = maze_base(wcfg, cfg["size_m"], cfg["cell_size_m"])
    if cfg.get("random_seed") is not None:
        random.seed(cfg["random_seed"])

    grid_size = maze["grid_size"]
    step = cfg["cell_size_m"]
    seg_min = max(1, int(cfg["segment_len_cells_min"]))
    seg_max = max(seg_min, int(cfg["segment_len_cells_max"]))

    for _ in range(int(cfg["random_wall_count"])):
        span = random.randint(seg_min, seg_max)
        if random.random() < cfg["orientation_bias"]:
            y = random.randint(1, grid_size - 1) * step
            minx = random.randint(0, grid_size - 1 - span) * step
            maze["barriers"].append(
                {
                    "orientation": "H",
                    "y": float(y),
                    "minx": float(minx),
                    "maxx": float(minx + span * step),
                }
            )
        else:
            x = random.randint(1, grid_size - 1) * step
            miny = random.randint(0, grid_size - 1 - span) * step
            maze["barriers"].append(
                {
                    "orientation": "V",
                    "x": float(x),
                    "miny": float(miny),
                    "maxy": float(miny + span * step),
                }
            )

    add_walls(maze)
    return maze


def _open_vertical(maze: Dict, r0: int, r1: int, col: int) -> bool:
    if abs(r1 - r0) != 1:
        return True

    y = (min(r0, r1) + 1) * maze["cell_size_m"]
    c0 = col * maze["cell_size_m"]
    c1 = (col + 1) * maze["cell_size_m"]

    for barrier in maze["barriers"]:
        blocked = (
            barrier["orientation"] == "H"
            and abs(barrier["y"] - y) < 1e-9
            and barrier["minx"] < c1
            and barrier["maxx"] > c0
        )
        if blocked:
            return False
    return True


def _open_horizontal(maze: Dict, c0: int, c1: int, row: int) -> bool:
    if abs(c1 - c0) != 1:
        return True

    x = (min(c0, c1) + 1) * maze["cell_size_m"]
    r0 = row * maze["cell_size_m"]
    r1 = (row + 1) * maze["cell_size_m"]

    for barrier in maze["barriers"]:
        blocked = (
            barrier["orientation"] == "V"
            and abs(barrier["x"] - x) < 1e-9
            and barrier["miny"] < r1
            and barrier["maxy"] > r0
        )
        if blocked:
            return False
    return True


def neighbors(maze: Dict, row: int, col: int):
    grid_size = maze["grid_size"]
    if col + 1 < grid_size and _open_horizontal(maze, col, col + 1, row):
        yield row, col + 1
    if col - 1 >= 0 and _open_horizontal(maze, col - 1, col, row):
        yield row, col - 1
    if row + 1 < grid_size and _open_vertical(maze, row, row + 1, col):
        yield row + 1, col
    if row - 1 >= 0 and _open_vertical(maze, row - 1, row, col):
        yield row - 1, col


def maze_path_exists(maze: Dict, start: Cell, goal: Cell) -> bool:
    start_row, start_col = start[1], start[0]
    goal_row, goal_col = goal[1], goal[0]
    stack = [(start_row, start_col)]
    seen = {(start_row, start_col)}

    while stack:
        row, col = stack.pop()
        if (row, col) == (goal_row, goal_col):
            return True

        for next_row, next_col in neighbors(maze, row, col):
            if (next_row, next_col) not in seen:
                seen.add((next_row, next_col))
                stack.append((next_row, next_col))

    return False


def create_lidar(cfg: Dict[str, float]) -> Dict:
    """Pre-compute trigonometric lookup tables for the simulated lidar."""

    angles = np.linspace(0, 2 * math.pi, int(cfg["num_rays"]), endpoint=False)
    return {
        "cfg": cfg,
        "angles": angles,
        "cos": np.cos(angles),
        "sin": np.sin(angles),
    }


def scan(sensor: Dict, pose: Dict[str, float], world: Dict) -> Dict[str, List[float]]:
    """Simulate a lidar scan from the provided robot pose."""

    cfg = sensor["cfg"]
    cos_theta = math.cos(pose["theta"])
    sin_theta = math.sin(pose["theta"])
    ranges: List[float] = []

    for i, _ in enumerate(sensor["angles"]):
        dx = cos_theta * sensor["cos"][i] - sin_theta * sensor["sin"][i]
        dy = sin_theta * sensor["cos"][i] + cos_theta * sensor["sin"][i]
        best = cfg["max_range_m"]

        for rect in world["walls"]:
            hits = ray_rect_hits(pose["x"], pose["y"], dx, dy, rect, cfg["raycast_eps"])
            if hits:
                best = min(best, min(hits))

        clamped = best if best < cfg["max_range_m"] else cfg["max_range_m"]
        ranges.append(clamped)

    return {"angles": list(sensor["angles"]), "ranges": ranges}


def create_viz(size: float, cell: float, cfg: Dict[str, float], radius: float) -> Dict:
    """Create matplotlib figures used for live visualisation."""

    from matplotlib.gridspec import GridSpec

    fig = plt.figure(figsize=cfg["main_figsize_in"], constrained_layout=True)
    grid = GridSpec(2, 2, figure=fig)
    axes = {
        "map": fig.add_subplot(grid[0, 0]),
        "ogm": fig.add_subplot(grid[0, 1]),
        "path": fig.add_subplot(grid[1, 0]),
        "icp": fig.add_subplot(grid[1, 1]),
    }

    for axis in axes.values():
        axis.set_xlim(0, size)
        axis.set_ylim(0, size)
        axis.set_box_aspect(1)
        axis.set_aspect("equal", adjustable="box")
        axis.grid(True)

    xticks = np.arange(0, size + 1e-9, cell)
    for axis in (axes["map"], axes["ogm"]):
        axis.set_xticks(xticks)
        axis.set_yticks(xticks)

    axes["path"].set_title("A* C-space Obstacles")
    axes["icp"].set_title("ICP Clouds")

    return {
        "fig": fig,
        "axes": axes,
        "size": size,
        "cell": cell,
        "cfg": cfg,
        "radius": radius,
        "icp_prev": None,
        "icp_curr": None,
        "icp_tf": None,
    }


def render(
    viz: Dict,
    world: Dict,
    ogm: Dict,
    pose: Dict[str, float],
    scan_data: Dict[str, List[float]],
    goal: Dict[str, Cell],
    step: int,
    path: List[Tuple[float, float]],
    entrance: Cell,
    prev_pts: Optional[np.ndarray],
    curr_pts: Optional[np.ndarray],
    tf_pts: Optional[np.ndarray],
    astar_pts: Optional[Tuple[List[float], List[float]]],
    frontier_goal: Optional[Cell] = None,
    frontier_candidates: Optional[List[Cell]] = None,
) -> None:
    """Update all live visualisations for the current simulation step."""

    cfg = viz["cfg"]
    axes = viz["axes"]
    size = viz["size"]
    cell = viz["cell"]

    map_ax = axes["map"]
    ogm_ax = axes["ogm"]
    path_ax = axes["path"]
    icp_ax = axes["icp"]

    frontier_points: List[Tuple[float, float]] = []
    if frontier_candidates:
        for cell_coord in dict.fromkeys(frontier_candidates):
            frontier_points.append(cell_center(cell_coord, cell))

    frontier_goal_pt: Optional[Tuple[float, float]] = None
    if frontier_goal:
        frontier_goal_pt = cell_center(frontier_goal, cell)

    for axis in (map_ax, ogm_ax):
        _style_axis(axis, size, cell=cell, clear=True)

    for rect in world["walls"]:
        wall_patch = Rectangle(
            (rect[0], rect[2]),
            rect[1] - rect[0],
            rect[3] - rect[2],
            facecolor="black",
        )
        map_ax.add_patch(wall_patch)

    for cell_coord, color, label in (
        (entrance, "green", "Entrance"),
        (goal["cell"], "red", "Goal"),
    ):
        highlight_patch = Rectangle(
            (cell_coord[0] * cell, cell_coord[1] * cell),
            cell,
            cell,
            facecolor=color,
            alpha=0.3,
            label=label,
        )
        map_ax.add_patch(highlight_patch)

    map_ax.plot(pose["x"], pose["y"], "bo", markersize=8)
    robot_arrow_dx = cfg["robot_arrow_len_m"] * math.cos(pose["theta"])
    robot_arrow_dy = cfg["robot_arrow_len_m"] * math.sin(pose["theta"])
    map_ax.arrow(
        pose["x"],
        pose["y"],
        robot_arrow_dx,
        robot_arrow_dy,
        head_width=cfg["robot_arrow_head_m"][0],
        head_length=cfg["robot_arrow_head_m"][1],
        fc="red",
        ec="red",
    )

    for angle, distance in zip(scan_data["angles"], scan_data["ranges"]):
        end_x = pose["x"] + distance * math.cos(pose["theta"] + angle)
        end_y = pose["y"] + distance * math.sin(pose["theta"] + angle)
        ray_x = [pose["x"], end_x]
        ray_y = [pose["y"], end_y]
        map_ax.plot(ray_x, ray_y, "r-", alpha=cfg["lidar_alpha"], linewidth=cfg["lidar_lw"])

    if path:
        map_ax.plot(*zip(*path), "g--", linewidth=2, alpha=0.8)

    if frontier_points:
        fx, fy = zip(*frontier_points)
        map_ax.scatter(fx, fy, c="#FF7F0E", marker="s", s=25, label="frontiers")

    if frontier_goal_pt:
        map_ax.scatter(
            [frontier_goal_pt[0]],
            [frontier_goal_pt[1]],
            c="#FFD700",
            marker="*",
            s=80,
            label="frontier goal",
        )

    _apply_dedup_legend(map_ax)

    map_ax.set_title(f"Ground Truth Maze — Step {step}")
    map_ax.set_xlabel("X (m)")
    map_ax.set_ylabel("Y (m)")

    ogm_img = ogm_image(ogm)
    ogm_ax.imshow(
        ogm_img,
        extent=(0, size, 0, size),
        origin="lower",
        vmin=0.0,
        vmax=1.0,
        cmap="gray",
    )
    ogm_ax.plot(pose["x"], pose["y"], "bo", markersize=6, label="robot")
    ogm_arrow_dx = cfg["ogm_arrow_len_m"] * math.cos(pose["theta"])
    ogm_arrow_dy = cfg["ogm_arrow_len_m"] * math.sin(pose["theta"])
    ogm_ax.arrow(
        pose["x"],
        pose["y"],
        ogm_arrow_dx,
        ogm_arrow_dy,
        head_width=cfg["ogm_arrow_head_m"][0],
        head_length=cfg["ogm_arrow_head_m"][1],
        fc="blue",
        ec="blue",
    )

    if path:
        ogm_ax.plot(*zip(*path), "g--", linewidth=2, alpha=0.8, label="planned path")

    if frontier_points:
        fx, fy = zip(*frontier_points)
        ogm_ax.scatter(fx, fy, c="#FF7F0E", marker="s", s=25, label="frontiers")

    if frontier_goal_pt:
        ogm_ax.scatter(
            [frontier_goal_pt[0]],
            [frontier_goal_pt[1]],
            c="#FFD700",
            marker="*",
            s=80,
            label="frontier goal",
        )
    ogm_ax.set_title("Occupancy Grid Map")
    ogm_ax.set_xlabel("X (m)")
    ogm_ax.set_ylabel("Y (m)")

    _apply_dedup_legend(ogm_ax)

    _style_axis(
        path_ax,
        size,
        clear=True,
        title="A* C-space Obstacles",
        xlabel="X (m)",
        ylabel="Y (m)",
    )

    if astar_pts and astar_pts[0]:
        path_ax.plot(
            astar_pts[0],
            astar_pts[1],
            "x",
            ms=4,
            alpha=0.8,
            color="#12B2B2",
            label="occupied cells",
        )

    if path and len(path) > 3:
        path_ax.plot(*zip(*path), ".-", alpha=0.9, label="Goal path")

    if frontier_points:
        fx, fy = zip(*frontier_points)
        path_ax.scatter(fx, fy, c="#FF7F0E", marker="s", s=20, label="frontiers")

    if frontier_goal_pt:
        path_ax.scatter(
            [frontier_goal_pt[0]],
            [frontier_goal_pt[1]],
            c="#FFD700",
            marker="*",
            s=60,
            label="frontier goal",
        )

    path_ax.plot(pose["x"], pose["y"], "ro", ms=4, label="robot")
    radius_ring = Circle(
        (pose["x"], pose["y"]),
        radius=viz["radius"],
        fill=False,
        linestyle="--",
        linewidth=1.2,
        color="#FF7F0E",
        label="robot_radius",
    )
    path_ax.add_patch(radius_ring)

    _apply_dedup_legend(path_ax)

    _style_axis(
        icp_ax,
        size,
        title="ICP Clouds (prev=gray, curr=blue, xform=green)",
        xlabel="X (m)",
        ylabel="Y (m)",
    )

    _update_cloud(viz, "icp_prev", icp_ax, prev_pts, {"s": 3, "c": "#888888", "label": "prev"})
    _update_cloud(viz, "icp_curr", icp_ax, curr_pts, {"s": 3, "label": "curr"})
    _update_cloud(viz, "icp_tf", icp_ax, tf_pts, {"s": 3, "c": "#2ca02c", "label": "xformed"})

    _apply_dedup_legend(icp_ax)

    plt.draw()
    plt.pause(cfg["pause_s"])
    viz["fig"].canvas.flush_events()


def propose_random(
    world_cfg: Dict[str, float],
    cfg: Dict[str, float],
    entrance: Cell,
    goal: Cell,
    viz_cfg: Dict[str, float],
) -> Tuple[List[int], int]:
    """Enumerate candidate random mazes and display thumbnails."""

    seeds: List[int] = []
    wall_sets: List[List[Wall]] = []
    start = cfg["seed_scan_start"]
    attempts = 0

    while len(seeds) < cfg["candidates_to_list"] and attempts < cfg["max_attempts_per_page"]:
        attempts += 1
        trial = cfg.copy()
        trial["random_seed"] = start
        try:
            maze = build_random(world_cfg, trial)
            if maze_path_exists(maze, entrance, goal):
                seeds.append(start)
                wall_sets.append(maze["walls"])
        except Exception as exc:
            log.debug("Seed %d generation failed: %s", start, exc)

        start += cfg["seed_scan_stride"]

    global THUMB_FIG
    if seeds:
        cols = len(seeds)
        width = viz_cfg["thumb_size_in"][0] * cols
        height = viz_cfg["thumb_size_in"][1]
        if THUMB_FIG is None or not plt.fignum_exists(THUMB_FIG.number):
            THUMB_FIG = plt.figure(num="Random maze candidates", figsize=(width, height))
        else:
            THUMB_FIG.clf()
            THUMB_FIG.set_size_inches(width, height, forward=True)

        axes = THUMB_FIG.subplots(1, cols, squeeze=False)[0]
        for axis, seed, wall_list in zip(axes, seeds, wall_sets):
            axis.set_xlim(0, cfg["size_m"])
            axis.set_ylim(0, cfg["size_m"])
            axis.set_xticks([])
            axis.set_yticks([])
            axis.set_aspect("equal")

            for rect in wall_list:
                wall_patch = Rectangle(
                    (rect[0], rect[2]),
                    rect[1] - rect[0],
                    rect[3] - rect[2],
                    facecolor="black",
                )
                axis.add_patch(wall_patch)

            step = cfg["cell_size_m"]
            for cell_coord, color in ((entrance, "green"), (goal, "red")):
                highlight_patch = Rectangle(
                    (cell_coord[0] * step, cell_coord[1] * step),
                    step,
                    step,
                    facecolor=color,
                    alpha=0.3,
                )
                axis.add_patch(highlight_patch)

            axis.set_title(f"seed {seed}")

        THUMB_FIG.suptitle("Random maze candidates (path_exists=True)")
        THUMB_FIG.tight_layout()
        plt.draw()
        plt.pause(0.01)
        print("Candidate seeds:", ", ".join(map(str, seeds)))
    else:
        print("No valid random mazes found on this page.")

    return seeds, start


def simulate_step(
    current: Dict[str, float],
    setpoint: Dict[str, float],
    dt: float,
    vmax: float,
    k_ang: float,
    guard: float,
) -> Dict[str, float]:
    """Advance the simulated robot pose toward the set-point."""

    heading = math.atan2(setpoint["y"] - current["y"], setpoint["x"] - current["x"])
    omega = k_ang * wrap(heading - current["theta"])
    distance = math.hypot(setpoint["x"] - current["x"], setpoint["y"] - current["y"])
    velocity = min(vmax, max(0.0, distance / max(guard, dt)))

    new_x = current["x"] + velocity * math.cos(current["theta"]) * dt
    new_y = current["y"] + velocity * math.sin(current["theta"]) * dt
    new_theta = (current["theta"] + omega * dt) % (2 * math.pi)
    return make_pose(new_x, new_y, new_theta)


class RobotInterface:
    """Runtime adapter for simulation or hardware-facing integration."""

    def get_pose(self, state: SimulationState) -> Dict[str, float]:
        raise NotImplementedError

    def get_scan(
        self,
        state: SimulationState,
        pose: Dict[str, float],
    ) -> Dict[str, List[float]]:
        raise NotImplementedError

    def apply_setpoint(
        self,
        state: SimulationState,
        pose: Dict[str, float],
        setpoint: Dict[str, float],
    ) -> Dict[str, float]:
        raise NotImplementedError


def _pose2d_from_any(pose_like: Any) -> Pose2D:
    if isinstance(pose_like, Pose2D):
        return Pose2D(float(pose_like.x), float(pose_like.y), float(pose_like.theta))
    if isinstance(pose_like, dict):
        return Pose2D(
            float(pose_like["x"]),
            float(pose_like["y"]),
            float(pose_like["theta"]),
        )
    raise TypeError("pose input must be Pose2D or dict")


def _scan2d_from_any(scan_like: Any, max_rays: int = MAX_LIDAR_RAYS) -> Scan2D:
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


def _pose2d_to_dict(pose: Pose2D) -> Dict[str, float]:
    return {"x": float(pose.x), "y": float(pose.y), "theta": float(pose.theta)}


def pipeline_step_embedded(
    state: SimulationState,
    pose: Pose2D,
    scan: Scan2D,
) -> PipelineStepResult:
    pose_dict = _pose2d_to_dict(_pose2d_from_any(pose))
    scan_norm = _scan2d_from_any(scan)
    step = _pipeline_step_core(
        state,
        pose_dict,
        {"angles": scan_norm.angles, "ranges": scan_norm.ranges},
    )
    tf_points = (
        np.asarray(step.tf_pts, dtype=float)
        if isinstance(step.tf_pts, np.ndarray)
        else step.tf_pts
    )
    return PipelineStepResult(
        pose=Pose2D(float(step.pose["x"]), float(step.pose["y"]), float(step.pose["theta"])),
        setpoint=Pose2D(
            float(step.setpoint["x"]),
            float(step.setpoint["y"]),
            float(step.setpoint["theta"]),
        ),
        curr_pts=np.asarray(step.curr_pts, dtype=float),
        tf_pts=tf_points,
        icp_pose=(
            Pose2D(
                float(step.icp_pose["x"]),
                float(step.icp_pose["y"]),
                float(step.icp_pose["theta"]),
            )
            if step.icp_pose is not None
            else None
        ),
        rmse=step.rmse,
        n_pts=int(step.n_pts),
    )


def pipeline_step(
    state: SimulationState,
    pose: Dict[str, float],
    scan_data: Dict[str, Any],
) -> Dict[str, Any]:
    pose_dict = pose if isinstance(pose, dict) else _pose2d_to_dict(_pose2d_from_any(pose))
    if isinstance(scan_data, dict):
        scan_dict = scan_data
    else:
        scan_struct = _scan2d_from_any(scan_data)
        scan_dict = {"angles": list(scan_struct.angles), "ranges": list(scan_struct.ranges)}
    step = _pipeline_step_core(
        state,
        pose_dict,
        scan_dict,
    )
    return {
        "pose": step.pose,
        "scan_data": scan_dict,
        "setpoint": step.setpoint,
        "curr_pts": step.curr_pts,
        "tf_pts": step.tf_pts,
        "icp_pose": step.icp_pose,
        "rmse": step.rmse,
        "n_pts": step.n_pts,
    }


def run_embedded(
    robot_iface: RobotInterface,
    settings: Dict[str, Dict[str, Any]],
    world: Dict[str, Any],
    entrance,
    goal_cell,
    nav_mode: str = "KNOWN",
    max_steps: Optional[int] = None,
) -> SimulationState:
    sensor = {"cfg": settings["lidar"]}
    ogm = create_ogm(settings["ogm"], 0.0, 0.0, world["size_m"], world["size_m"])
    state = create_initial_state(
        settings=settings,
        world=world,
        entrance=entrance,
        goal_cell=goal_cell,
        nav_mode=nav_mode,
        sensor=sensor,
        ogm=ogm,
    )
    state.robot_iface = robot_iface
    scan_capacity = int(settings.get("lidar", {}).get("num_rays", MAX_LIDAR_RAYS))
    scan_capacity = max(1, min(scan_capacity, MAX_LIDAR_RAYS))

    while True:
        pose_struct = _pose2d_from_any(robot_iface.get_pose(state))
        scan_struct = _scan2d_from_any(
            robot_iface.get_scan(state, _pose2d_to_dict(pose_struct)),
            max_rays=scan_capacity,
        )
        step_data = pipeline_step_c_buffers(
            state,
            pose_struct,
            scan=scan_struct_to_buffer(scan_struct, capacity=scan_capacity),
            max_points=MAX_POINT_CLOUD_POINTS,
        )
        new_pose = robot_iface.apply_setpoint(
            state,
            _pose2d_to_dict(step_data.pose),
            _pose2d_to_dict(step_data.setpoint),
        )
        state.pose = _pose2d_to_dict(_pose2d_from_any(new_pose))
        state.step += 1

        if goal_reached(state, _pose2d_to_dict(step_data.pose)):
            break
        if max_steps is not None and state.step >= max_steps:
            break
    return state


class SimulatedRobotInterface(RobotInterface):
    """Default adapter that mirrors the built-in simulator."""

    def get_pose(self, state: SimulationState) -> Dict[str, float]:
        return state.pose

    def get_scan(
        self,
        state: SimulationState,
        pose: Dict[str, float],
    ) -> Dict[str, List[float]]:
        return scan(state.sensor, pose, state.world)

    def apply_setpoint(
        self,
        state: SimulationState,
        pose: Dict[str, float],
        setpoint: Dict[str, float],
    ) -> Dict[str, float]:
        if SIM_MODE:
            robot_cfg = state.settings["robot"]
            return simulate_step(
                pose,
                setpoint,
                robot_cfg["dt_s"],
                robot_cfg["v_max_mps"],
                robot_cfg["k_ang"],
                robot_cfg["dt_guard_s"],
            )
        return pose


def load_robot_interface(settings: Dict[str, Dict[str, Any]]) -> RobotInterface:
    """Load an external robot interface module, or fall back to simulation."""

    module_name = settings.get("robot", {}).get("interface_module")
    module_name = module_name or os.environ.get("MAZE_ROBOT_INTERFACE")
    if module_name:
        try:
            module = importlib.import_module(module_name)
            factory = getattr(module, "create_robot_interface", None)
            if callable(factory):
                iface = factory(settings)
                if iface is not None:
                    missing = [
                        name
                        for name in ("get_pose", "get_scan", "apply_setpoint")
                        if not hasattr(iface, name)
                    ]
                    if not missing:
                        return iface
                    log.warning(
                        "Robot interface %s missing required methods %s; falling back to simulation.",
                        module_name,
                        missing,
                    )
            else:
                log.warning(
                    "Robot interface module %s does not define create_robot_interface; falling back to simulation.",
                    module_name,
                )
        except Exception as exc:
            log.warning("Robot interface import failed (%s); using simulated interface.", exc)
    return SimulatedRobotInterface()


def create_logger(num_rays: int, cfg: Dict[str, str]) -> Dict:
    """Prepare CSV log files for pose and lidar measurements."""

    pose_path = Path(cfg["pose_csv"])
    lidar_path = Path(cfg["lidar_csv"])
    diag_path = Path(cfg.get("diag_csv", "diagnostic.csv"))

    for path_obj in (pose_path, lidar_path, diag_path):
        if path_obj.parent:
            path_obj.parent.mkdir(parents=True, exist_ok=True)
        try:
            if path_obj.exists():
                path_obj.unlink()
        except Exception:
            path_obj.write_text("")

    with pose_path.open("w", newline="") as handle:
        csv.writer(handle).writerow(["step", "x_m", "y_m", "theta_deg", "mode"])

    header = ["step"] + [
        item
        for idx in range(num_rays)
        for item in (f"angle_deg_{idx}", f"dist_m_{idx}")
    ]
    with lidar_path.open("w", newline="") as handle:
        csv.writer(handle).writerow(header)

    with diag_path.open("w", newline="") as handle:
        csv.writer(handle).writerow(
            [
                "step",
                "nav_mode",
                "pose_x_m",
                "pose_y_m",
                "pose_theta_deg",
                "frontier_goal_x",
                "frontier_goal_y",
                "frontier_goal_dist",
                "frontier_goal_cell",
                "frontier_candidate_count",
                "frontier_candidates",
                "path_length",
                "path_first_x",
                "path_first_y",
                "icp_pose_x",
                "icp_pose_y",
                "icp_pose_theta_deg",
                "icp_rmse",
                "icp_num_points",
            ]
        )

    return {"pose": pose_path, "lidar": lidar_path, "diag": diag_path, "rays": num_rays}


def icp_diag(
    icp_pose: Optional[Dict[str, float]],
    rmse: Optional[float],
    n_pts: int,
) -> Dict[str, float]:
    diag = {
        "icp_x": float("nan"),
        "icp_y": float("nan"),
        "icp_theta_deg": float("nan"),
        "rmse": float("nan"),
        "n_pts": int(n_pts),
    }
    if icp_pose is not None:
        diag["icp_x"] = icp_pose["x"]
        diag["icp_y"] = icp_pose["y"]
        diag["icp_theta_deg"] = math.degrees(icp_pose["theta"])
    if rmse is not None:
        diag["rmse"] = rmse
    return diag


def ask_options(defaults: Dict[str, Dict]) -> Dict:
    """Prompt the user for the desired maze type."""

    app = defaults["app"].copy()

    while True:
        choice = input("Choose map: [R]ANDOM or [S]NAKE? ").strip().lower()
        if choice in {"", "r", "random"}:
            app["map_type"] = "RANDOM"
            return app
        if choice in {"s", "snake"}:
            app["map_type"] = "SNAKE"
            return app
        print("Please enter R or S.")


def choose_navigation_mode(settings: Dict[str, Dict[str, Any]]) -> str:
    """Ask the user whether the maze layout is known or unknown."""

    nav_cfg = settings.setdefault("navigation", {})
    while True:
        prompt = "Is the maze layout known? Y/N (default: Y): "
        choice = input(prompt).strip().lower()
        if choice in {"", "y", "yes"}:
            nav_cfg["mode"] = "KNOWN"
            return "KNOWN"
        if choice in {"n", "no"}:
            nav_cfg["mode"] = "UNKNOWN"
            return "UNKNOWN"
        print("Please enter Y or N.")


def build_world(settings: Dict[str, Dict], app: Dict) -> Tuple[Dict, Cell, Cell]:
    """Create the selected maze and return the entrance/goal cells."""

    entrance = tuple(app["entrance_cell"])
    if app["map_type"] == "SNAKE":
        world = build_snake(settings["world"], settings["snake_maze"])
        goal = (
            tuple(app["snake_goal_cell"])
            if app["snake_goal_cell"]
            else (world["grid_size"] - 1, world["grid_size"] - 1)
        )
        if not maze_path_exists(world, entrance, goal):
            raise RuntimeError("Snake maze has no valid path with current params.")
        return world, entrance, goal

    goal = tuple(app["random_goal_cell"])
    cfg = settings["random_maze"].copy()

    if cfg.get("random_seed") is None:
        while cfg["random_seed"] is None:
            seeds, next_seed = propose_random(settings["world"], cfg, entrance, goal, settings["viz"])
            selection = input(f"Enter a seed from {seeds} to proceed (ENTER for next page): ").strip()
            if selection == "":
                cfg["seed_scan_start"] = next_seed
                continue
            try:
                value = int(selection)
                if value in seeds:
                    cfg["random_seed"] = value
                else:
                    print("[WARN] Seed not in current list.")
            except Exception as exc:
                print(f"[WARN] {exc}")

    global THUMB_FIG
    try:
        if THUMB_FIG is not None:
            plt.close(THUMB_FIG)
            THUMB_FIG = None
    except Exception:
        pass

    world = build_random(settings["world"], cfg)
    if not maze_path_exists(world, entrance, goal):
        raise RuntimeError("Selected random maze has no valid path; choose another seed.")

    return world, entrance, goal
