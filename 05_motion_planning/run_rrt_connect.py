import time

import pybullet as p

from scene import (
    create_scene,
    get_configurations,
    get_place_configuration,
    set_configuration
)

from collision import CollisionChecker
from rrt_connect import rrt_connect_plan

from path_utils import (
    calculate_path_length,
    smooth_path,
    visualize_tcp_path,
    animate_path
)


p.connect(p.GUI)

try:
    robot_id, table_id, obstacle_ids = create_scene()

    q_home, q_pick = get_configurations(robot_id)
    q_place = get_place_configuration(robot_id, q_home)

    checker = CollisionChecker(
        robot_id, table_id, obstacle_ids
    )

    tasks = [
        ("HOME -> PICK", q_home, q_pick),
        ("PICK -> PLACE", q_pick, q_place),
        ("PLACE -> HOME", q_place, q_home)
    ]

    paths = []

    for name, q_start, q_goal in tasks:
        print(f"\nPlanning: {name}")

        start_time = time.perf_counter()

        raw_path = rrt_connect_plan(
            q_start,
            q_goal,
            checker.lower_limits,
            checker.upper_limits,
            checker.configuration_free,
            checker.edge_free,
            seed=7
        )

        planning_time = time.perf_counter() - start_time

        if not checker.path_free(raw_path):
            print("Planning failed.")
            break

        path, shortcuts = smooth_path(
            raw_path,
            checker,
            max_iterations=100,
            seed=7
        )

        if not checker.path_free(path):
            print("Optimized path is invalid.")
            break

        raw_length = calculate_path_length(raw_path)
        smooth_length = calculate_path_length(path)

        print(f"Planning time: {planning_time:.4f} s")
        print(f"Raw length: {raw_length:.4f} rad")
        print(f"Optimized length: {smooth_length:.4f} rad")
        print(f"Accepted shortcuts: {shortcuts}")
        print("Path valid: True")

        paths.append((name, path))

    if len(paths) == len(tasks):

        # Visualize only the transfer path
        visualize_tcp_path(robot_id, paths[1][1])

        set_configuration(robot_id, q_home)
        time.sleep(2)

        for name, path in paths:
            print(f"\nExecuting: {name}")

            animate_path(robot_id, path, duration=7.0)

            time.sleep(1)

        print("\nMotion sequence completed.")

    else:
        set_configuration(robot_id, q_home)
        print("\nMotion sequence aborted.")

    input("Press Enter to exit...")

finally:
    p.disconnect()
