import copy
import csv
import logging
import math

import matplotlib.pyplot as plt

from embedded_algorithm import (
    cell_center,
    create_initial_state,
    create_ogm,
    goal_reached,
)
from simulation import (
    DEFAULTS,
    ask_options,
    build_world,
    choose_navigation_mode,
    consume_last_key,
    create_lidar,
    create_logger,
    create_viz,
    icp_diag,
    install_key_to_viz,
    load_robot_interface,
    pipeline_step,
    render,
)


logging.basicConfig(
    level=DEFAULTS["logging"]["level"],
    format=DEFAULTS["logging"]["format"],
)
log = logging.getLogger("maze_app")


def append_csv_row(path, row) -> None:
    """Append one CSV row to an existing log file."""

    with path.open("a", newline="") as handle:
        csv.writer(handle).writerow(row)


def build_diag_row(state, new_pose, step_data):
    """Build the diagnostics CSV row while preserving field order/content."""

    nav_mode = state.settings.get("navigation", {}).get("mode", "KNOWN")
    if state.frontier_goal:
        fgx, fgy = cell_center(state.frontier_goal, state.world["cell_size_m"])
        fg_dist = math.hypot(fgx - new_pose["x"], fgy - new_pose["y"])
    else:
        fgx = fgy = fg_dist = float("nan")

    frontier_cells = (
        ";".join(f"{cell[0]}:{cell[1]}" for cell in state.frontier_candidates)
        if state.frontier_candidates
        else ""
    )
    path_length = len(state.path)
    if state.path:
        path_first_x, path_first_y = state.path[0]
    else:
        path_first_x = path_first_y = float("nan")

    diag = icp_diag(step_data["icp_pose"], step_data["rmse"], step_data["n_pts"])
    return [
        state.step,
        nav_mode,
        new_pose["x"],
        new_pose["y"],
        math.degrees(new_pose["theta"]),
        fgx,
        fgy,
        fg_dist,
        f"{state.frontier_goal[0]}:{state.frontier_goal[1]}" if state.frontier_goal else "",
        len(state.frontier_candidates),
        frontier_cells,
        path_length,
        path_first_x,
        path_first_y,
        diag["icp_x"],
        diag["icp_y"],
        diag["icp_theta_deg"],
        diag["rmse"],
        diag["n_pts"],
    ]


def build_lidar_row(step: int, scan_data):
    """Flatten a scan frame into the logger's alternating angle/range format."""

    return [step] + [
        value
        for angle, distance in zip(scan_data["angles"], scan_data["ranges"])
        for value in (math.degrees(angle), distance)
    ]


def format_icp_info(icp_pose):
    if icp_pose is None:
        return ""
    return (
        f" | icp_pose=({icp_pose['x']:.3f},{icp_pose['y']:.3f},"
        f"{math.degrees(icp_pose['theta']):.1f}°)"
    )


def main() -> None:
    settings = copy.deepcopy(DEFAULTS)
    app = ask_options(settings)
    nav_mode = choose_navigation_mode(settings)

    world, entrance, goal_cell = build_world(settings, app)
    sensor = create_lidar(settings["lidar"])
    ogm = create_ogm(settings["ogm"], 0.0, 0.0, world["size_m"], world["size_m"])
    viz = create_viz(
        world["size_m"],
        world["cell_size_m"],
        settings["viz"],
        settings["robot"]["robot_radius_m"],
    )
    logger_dict = create_logger(settings["lidar"]["num_rays"], settings["logging"])

    state = create_initial_state(
        settings=settings,
        world=world,
        entrance=entrance,
        goal_cell=goal_cell,
        nav_mode=nav_mode,
        sensor=sensor,
        ogm=ogm,
    )
    # Simulation-only runtime attachments kept outside embedded core state.
    state.viz = viz
    state.logger = logger_dict

    state.robot_iface = load_robot_interface(state.settings)
    install_key_to_viz(state.viz)

    while True:
        key = consume_last_key()
        if key == "q":
            print("Quit requested.")
            break

        robot = state.robot_iface
        if robot is None:
            robot = state.robot_iface = load_robot_interface(state.settings)

        pose = robot.get_pose(state)
        scan_data = robot.get_scan(state, pose)
        step_data = pipeline_step(state, pose, scan_data)

        new_pose = robot.apply_setpoint(state, step_data["pose"], step_data["setpoint"])
        state.pose = new_pose
        state.step += 1

        render(
            state.viz,
            state.world,
            state.ogm,
            step_data["pose"],
            step_data["scan_data"],
            state.goal,
            state.step,
            state.path,
            state.entrance,
            state.icp_prev_pts,
            step_data["curr_pts"],
            step_data["tf_pts"],
            state.astar_pts,
            state.frontier_goal,
            state.frontier_candidates,
        )

        append_csv_row(
            state.logger["pose"],
            [
                state.step,
                new_pose["x"],
                new_pose["y"],
                math.degrees(new_pose["theta"]),
                state.settings["app"]["mode"],
            ],
        )
        append_csv_row(state.logger["diag"], build_diag_row(state, new_pose, step_data))
        append_csv_row(
            state.logger["lidar"],
            build_lidar_row(state.step, step_data["scan_data"]),
        )

        icp_info = format_icp_info(step_data["icp_pose"])

        log.info(
            "Step %05d | Maze World = %s | pose=(%.2f,%.2f,%.1f°)%s | "
            "setpoint=(%.2f,%.2f,%.1f°)",
            state.step,
            state.settings.get("navigation", {}).get("mode", "KNOWN").upper(),
            new_pose["x"],
            new_pose["y"],
            math.degrees(new_pose["theta"]),
            icp_info,
            step_data["setpoint"]["x"],
            step_data["setpoint"]["y"],
            math.degrees(step_data["setpoint"]["theta"]),
        )

        if goal_reached(state, step_data["pose"]):
            print("Simulation complete: Robot reached the goal.")
            log.info("Reached goal; stopping.")
            plt.show(block=True)
            break

    print("Done.")
    plt.close("all")


if __name__ == "__main__":
    main()
