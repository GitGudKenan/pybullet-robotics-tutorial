import csv
import time
import statistics
from pathlib import Path

import pybullet as p

from scene import (
    create_scene,
    get_configurations,
    get_place_configuration
)

from collision import CollisionChecker
from rrt import rrt_plan
from rrt_connect import rrt_connect_plan
from path_utils import calculate_path_length, smooth_path


NUMBER_OF_RUNS = 30

PLANNERS = {
    "RRT": rrt_plan,
    "RRT-Connect": rrt_connect_plan
}

RESULTS_DIR = Path(__file__).resolve().parent / "results"

RESULTS_DIR.mkdir(exist_ok=True)


def run_experiment(
    planner_name,
    planner,
    checker,
    q_start,
    q_goal,
    seed
):
    """Execute a single planning experiment."""

    start_time = time.perf_counter()

    raw_path = planner(
        q_start,
        q_goal,
        checker.lower_limits,
        checker.upper_limits,
        checker.configuration_free,
        checker.edge_free,
        seed=seed
    )

    planning_time = time.perf_counter() - start_time

    result = {
        "planner": planner_name,
        "seed": seed,
        "success": False,
        "planning_time": planning_time,
        "smoothing_time": None,
        "raw_waypoints": None,
        "smooth_waypoints": None,
        "raw_length": None,
        "smooth_length": None,
        "accepted_shortcuts": None
    }

    if not checker.path_free(raw_path):
        return result

    start_time = time.perf_counter()

    path, shortcuts = smooth_path(
        raw_path,
        checker,
        max_iterations=100,
        seed=7
    )

    smoothing_time = time.perf_counter() - start_time

    if not checker.path_free(path):
        return result

    result.update({
        "success": True,
        "smoothing_time": smoothing_time,
        "raw_waypoints": len(raw_path),
        "smooth_waypoints": len(path),
        "raw_length": calculate_path_length(raw_path),
        "smooth_length": calculate_path_length(path),
        "accepted_shortcuts": shortcuts
    })

    return result


def print_summary(results, planner_name):
    """Print statistical results for one planner."""

    runs = [
        r for r in results
        if r["planner"] == planner_name
    ]

    successful = [
        r for r in runs
        if r["success"]
    ]

    success_rate = 100 * len(successful) / len(runs)

    print(f"\n{'=' * 50}")
    print(planner_name)
    print("=" * 50)

    print(f"Total runs: {len(runs)}")
    print(f"Successful runs: {len(successful)}")
    print(f"Success rate: {success_rate:.2f}%")

    mean_time = statistics.mean(
        r["planning_time"] for r in runs
    )

    print(f"Mean planning time (all): {mean_time:.4f} s")

    if not successful:
        return

    metrics = [
        ("planning_time", "Successful planning time", "s"),
        ("smoothing_time", "Smoothing time", "s"),
        ("raw_length", "Raw path length", "rad"),
        ("smooth_length", "Optimized path length", "rad"),
        ("raw_waypoints", "Raw waypoints", ""),
        ("smooth_waypoints", "Optimized waypoints", "")
    ]

    for key, label, unit in metrics:
        values = [r[key] for r in successful]

        mean = statistics.mean(values)

        std = (
            statistics.stdev(values)
            if len(values) > 1
            else 0.0
        )

        print(f"{label}: {mean:.4f} +/- {std:.4f} {unit}")


def main():
    """Compare RRT and RRT-Connect."""

    p.connect(p.DIRECT)

    try:
        robot_id, table_id, obstacle_ids = create_scene()

        q_home, q_pick = get_configurations(robot_id)
        q_place = get_place_configuration(robot_id, q_home)

        checker = CollisionChecker(
            robot_id, table_id, obstacle_ids
        )

        if not checker.configuration_free(q_pick):
            raise RuntimeError("Invalid pick configuration.")

        if not checker.configuration_free(q_place):
            raise RuntimeError("Invalid place configuration.")

        if checker.edge_free(q_pick, q_place):
            raise RuntimeError("Direct path is not blocked.")

        results = []

        output_file = RESULTS_DIR / "planner_comparison.csv"

        with output_file.open("w", newline="") as file:
            writer = None

            for seed in range(1, NUMBER_OF_RUNS + 1):

                for name, planner in PLANNERS.items():

                    print(
                        f"{name} | Seed {seed:02d} | Running...",
                        flush=True
                    )

                    result = run_experiment(
                        name,
                        planner,
                        checker,
                        q_pick,
                        q_place,
                        seed
                    )

                    results.append(result)

                    if writer is None:
                        writer = csv.DictWriter(
                            file,
                            fieldnames=result.keys()
                        )

                        writer.writeheader()

                    writer.writerow(result)
                    file.flush()

                    status = (
                        "SUCCESS"
                        if result["success"]
                        else "FAIL"
                    )

                    print(
                        f"{status} | "
                        f"Time: {result['planning_time']:.4f} s"
                    )

        for name in PLANNERS:
            print_summary(results, name)

        print(f"\nResults saved to: {output_file}")

    finally:
        p.disconnect()


if __name__ == "__main__":
    main()
