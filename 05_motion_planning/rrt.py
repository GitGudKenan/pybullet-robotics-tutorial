import random
import time

import numpy as np


class TreeNode:
    def __init__(self, q, parent=None):
        self.q = np.array(q)
        self.parent = parent

    def retrace(self):
        """Reconstruct the path from the root to this node."""

        path = []
        node = self

        while node is not None:
            path.append(node.q)
            node = node.parent

        return path[::-1]


def configuration_distance(q1, q2):
    """Calculate the Euclidean distance in joint space."""

    return np.linalg.norm(q2 - q1)


def steer(q_from, q_to, step_size):
    """Move toward a target configuration."""

    distance = configuration_distance(q_from, q_to)

    if distance <= step_size:
        return q_to.copy()

    return q_from + step_size * (q_to - q_from) / distance


def rrt_plan(
    start,
    goal,
    lower_limits,
    upper_limits,
    is_configuration_free,
    is_edge_free,
    step_size=0.25,
    goal_probability=0.20,
    goal_connect_distance=0.70,
    max_iterations=5000,
    max_time=20.0,
    seed=7
):
    """Find a collision-free path using RRT."""

    rng = random.Random(seed)

    start = np.array(start)
    goal = np.array(goal)

    if not is_configuration_free(start):
        return None

    if not is_configuration_free(goal):
        return None

    start_time = time.perf_counter()

    # Check whether direct motion is possible
    if is_edge_free(start, goal):
        return [start, goal]

    nodes = [TreeNode(start)]

    for _ in range(max_iterations):
        if time.perf_counter() - start_time >= max_time:
            break

        # Goal-biased random sampling
        if rng.random() < goal_probability:
            q_sample = goal.copy()
        else:
            q_sample = np.array([
                rng.uniform(low, high)
                for low, high in zip(lower_limits, upper_limits)
            ])

        # Find the nearest node
        nearest = min(
            nodes,
            key=lambda node: configuration_distance(
                node.q, q_sample
            )
        )

        # Extend the tree
        q_new = steer(nearest.q, q_sample, step_size)

        if configuration_distance(nearest.q, q_new) < 1e-12:
            continue

        if not is_edge_free(nearest.q, q_new):
            continue

        new_node = TreeNode(q_new, parent=nearest)
        nodes.append(new_node)

        distance_to_goal = configuration_distance(q_new, goal)

        # Check whether the goal has already been reached
        if distance_to_goal < 1e-9:
            return new_node.retrace()

        # Attempt a final connection to the goal
        if distance_to_goal <= goal_connect_distance:
            if is_edge_free(q_new, goal):
                goal_node = TreeNode(goal, parent=new_node)
                return goal_node.retrace()

    return None
