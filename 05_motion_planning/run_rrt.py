import time

import pybullet as p

from scene import (
    create_scene,
    get_configurations,
    get_place_configuration,
    set_configuration
)

from collision import CollisionChecker
from rrt import rrt_plan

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
        ("HOME -> PICK", q_home, q_pick, 7),
        ("PICK -> PLACE", q_pick, q_place, 9),
        ("PLACE -> HOME", q_place, q_home, 7)
    ]

    paths = []

    for name, q_start, q_goal, seed in tasks:
        print(f"\nPlanning: {name}")

        start_time = time.perf_counter()

        raw_path = rrt_plan(
            q_start,
            q_goal,
            checker.lower_limits,
            checker.upper_limits,
            checker.configuration_free,
            checker.edge_free,
            seed=seed
        )

        planning_time = time.perf_counter() - start_time

        if not checker.path_free(raw_path):
            print("RRT planning failed.")
            break

        # Optimize the raw RRT path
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
        print(f"Raw path length: {raw_length:.4f} rad")
        print(f"Optimized path length: {smooth_length:.4f} rad")
        print(f"Accepted shortcuts: {shortcuts}")
        print("Path valid: True")

        paths.append((name, path))

    # Execute only if every segment is valid
    if len(paths) == len(tasks):
        for name, path in paths:
            visualize_tcp_path(robot_id, path)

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
