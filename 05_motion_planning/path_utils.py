import math
import random
import time

import numpy as np
import pybullet as p

from scene import set_configuration


def calculate_path_length(path):
    """Calculate the total joint-space path length."""

    return sum(
        np.linalg.norm(q_goal - q_start)
        for q_start, q_goal in zip(path[:-1], path[1:])
    )


def smooth_path(
    raw_path,
    checker,
    max_iterations=100,
    seed=7
):
    """Shorten a path using randomized segment shortcuts."""

    waypoints = [np.array(q) for q in raw_path]
    rng = random.Random(seed)

    current_cost = calculate_path_length(waypoints)
    accepted_shortcuts = 0

    for _ in range(max_iterations):
        if len(waypoints) <= 2:
            break

        # Calculate segment lengths
        segment_lengths = [
            np.linalg.norm(q_goal - q_start)
            for q_start, q_goal in zip(
                waypoints[:-1], waypoints[1:]
            )
        ]

        if sum(segment_lengths) <= 1e-12:
            break

        # Sample segments with probability proportional to length
        indices = range(len(segment_lengths))

        i, j = sorted(
            rng.choices(
                indices,
                weights=segment_lengths,
                k=2
            )
        )

        if i == j:
            continue

        # Sample a point inside each selected segment
        point_1 = (
            waypoints[i]
            + rng.random()
            * (waypoints[i + 1] - waypoints[i])
        )

        point_2 = (
            waypoints[j]
            + rng.random()
            * (waypoints[j + 1] - waypoints[j])
        )

        # Check the proposed shortcut
        if not checker.edge_free(point_1, point_2):
            continue

        candidate = (
            waypoints[:i + 1]
            + [point_1, point_2]
            + waypoints[j + 1:]
        )

        candidate_cost = calculate_path_length(candidate)

        # Accept only shorter and fully valid paths
        if candidate_cost >= current_cost - 1e-12:
            continue

        if not checker.path_free(candidate):
            continue

        waypoints = candidate
        current_cost = candidate_cost
        accepted_shortcuts += 1

    return waypoints, accepted_shortcuts


def densify_path(path, max_joint_step=0.01):
    """Generate intermediate configurations along the path."""

    dense_path = [path[0]]

    for q_start, q_goal in zip(path[:-1], path[1:]):
        max_delta = np.max(np.abs(q_goal - q_start))
        steps = max(1, math.ceil(max_delta / max_joint_step))

        dense_path.extend(
            np.linspace(q_start, q_goal, steps + 1)[1:]
        )

    return dense_path


def visualize_tcp_path(robot_id, path, color=(1, 0.75, 0)):
    """Draw the Cartesian TCP path."""

    tcp_points = []

    for q in densify_path(path):
        set_configuration(robot_id, q)

        position = p.getLinkState(
            robot_id,
            11,
            computeForwardKinematics=True
        )[4]

        tcp_points.append(position)

    for start, end in zip(tcp_points[:-1], tcp_points[1:]):
        p.addUserDebugLine(
            start,
            end,
            color,
            lineWidth=5
        )

    set_configuration(robot_id, path[0])


def animate_path(robot_id, path, duration=7.0):
    """Visualize the planned joint-space motion."""

    dt = 1 / 240
    path_length = calculate_path_length(path)

    set_configuration(robot_id, path[0])

    if path_length <= 1e-12:
        return

    for q_start, q_goal in zip(path[:-1], path[1:]):
        edge_length = np.linalg.norm(q_goal - q_start)

        if edge_length <= 1e-12:
            continue

        edge_duration = duration * edge_length / path_length
        steps = max(1, math.ceil(edge_duration / dt))

        for s in np.linspace(0, 1, steps + 1)[1:]:
            h = 3 * s**2 - 2 * s**3
            q = q_start + h * (q_goal - q_start)

            time.sleep(dt)
            set_configuration(robot_id, q)
