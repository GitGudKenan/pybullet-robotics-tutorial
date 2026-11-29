import random
import time

import numpy as np

from rrt import TreeNode, configuration_distance, steer


def extend_once(tree, q_target, step_size, is_edge_free):
    """Extend a tree toward the target configuration."""

    nearest = min(
        tree,
        key=lambda node: configuration_distance(
            node.q, q_target
        )
    )

    if configuration_distance(nearest.q, q_target) < 1e-9:
        return "REACHED", nearest

    q_new = steer(nearest.q, q_target, step_size)

    if not is_edge_free(nearest.q, q_new):
        return "TRAPPED", nearest

    new_node = TreeNode(q_new, parent=nearest)
    tree.append(new_node)

    if configuration_distance(q_new, q_target) < 1e-9:
        return "REACHED", new_node

    return "ADVANCED", new_node


def connect_tree(tree, q_target, step_size, is_edge_free):
    """Repeatedly extend a tree toward the target."""

    while True:
        status, node = extend_once(
            tree, q_target, step_size, is_edge_free
        )

        if status != "ADVANCED":
            return status, node


def reconstruct_path(node_a, node_b, tree_a_is_start):
    """Reconstruct the path from both trees."""

    if tree_a_is_start:
        start_branch = node_a.retrace()
        goal_branch = node_b.retrace()
    else:
        start_branch = node_b.retrace()
        goal_branch = node_a.retrace()

    return start_branch + goal_branch[-2::-1]


def rrt_connect_plan(
    start,
    goal,
    lower_limits,
    upper_limits,
    is_configuration_free,
    is_edge_free,
    step_size=0.25,
    max_iterations=5000,
    max_time=20.0,
    seed=7
):
    """Find a collision-free path using RRT-Connect."""

    rng = random.Random(seed)

    start = np.array(start)
    goal = np.array(goal)

    if not is_configuration_free(start):
        return None

    if not is_configuration_free(goal):
        return None

    start_time = time.perf_counter()

    start_tree = [TreeNode(start)]
    goal_tree = [TreeNode(goal)]

    tree_a = start_tree
    tree_b = goal_tree

    tree_a_is_start = True

    for _ in range(max_iterations):
        if time.perf_counter() - start_time >= max_time:
            break

        # Sample a random configuration
        q_random = np.array([
            rng.uniform(low, high)
            for low, high in zip(lower_limits, upper_limits)
        ])

        # Extend the active tree
        status_a, node_a = extend_once(
            tree_a, q_random, step_size, is_edge_free
        )

        if status_a != "TRAPPED":

            # Connect the opposite tree
            status_b, node_b = connect_tree(
                tree_b, node_a.q, step_size, is_edge_free
            )

            if status_b == "REACHED":
                return reconstruct_path(
                    node_a, node_b, tree_a_is_start
                )

        # Swap the roles of the trees
        tree_a, tree_b = tree_b, tree_a
        tree_a_is_start = not tree_a_is_start

    return None
