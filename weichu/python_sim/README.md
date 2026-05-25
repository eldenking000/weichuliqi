# Maze Navigation Project (Python Split)

This project is currently organized into **3 Python files**:

## `main.py`
- **Core purpose:** Application entry point.
- Orchestrates the full simulation run loop:
  - user choices (map/navigation mode),
  - initialization,
  - per-step pipeline call,
  - rendering and CSV logging.

## `simulation.py`
- **Core purpose:** Simulation and desktop runtime glue.
- Contains:
  - maze generation,
  - lidar scan simulation,
  - visualization/keyboard handling,
  - logger setup,
  - simulated robot interface and runtime wrappers.

## `embedded_algorithm.py`
- **Core purpose:** Navigation algorithm core for embedded porting.
- Contains:
  - occupancy grid mapping (OGM),
  - A* path planning,
  - ICP matching/fusion,
  - frontier logic (unknown-map mode),
  - setpoint generation,
  - fixed-buffer pipeline API (`pipeline_step_c_buffers`) for C-style integration.

## Essential Functions For STM32 Porting

These are the key functions to port first from `embedded_algorithm.py`.

### 1) Main pipeline entry/core
- `create_initial_state(...)`
- `goal_reached(...)`

### 2) Mapping + localization + setpoint
- `create_ogm(...)`
- `update_ogm(...)`
- `icp_points(...)`
- `icp_match_step(...)`
- `fuse_icp_pose(...)`
- `compute_setpoint(...)`

### 3) Path planning (known world)
- `create_planner(...)`
- `run_astar(...)`
- `initialise_navigation_path(...)`
- `fallback_path(...)`
- `AStarPlanner` (class and methods)

### 4) Frontier exploration (unknown world mode only)
- `detect_frontiers(...)`
- `determine_frontier_path(...)`
- `determine_navigation_path(...)`
- `plan_unknown_world(...)`
- `ogm_obstacles_from_map(...)`

### 5) Shared math/geometry helpers used by core
- `cell_center(...)`
- `wrap(...)`
- `ang_diff(...)`
- `pose_to_cell(...)`
- `sample_perimeter(...)`
- `ogm_idx(...)`
- `_resample_path(...)`
- ICP internals:
  - `icp_matching(...)`
  - `update_homogeneous_matrix(...)`
  - `nearest_neighbor_association(...)`
  - `svd_motion_estimation(...)`

## Quick Run

```bash
python3 main.py
```
