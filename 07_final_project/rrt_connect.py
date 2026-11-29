"""Bidirectional RRT-Connect planning and randomized shortcut optimization."""

import random
import time
from dataclasses import dataclass

import pybullet as p

from collision import configuration_distance, interpolate_edge, path_length
from config import RRT_ITERATIONS, RRT_STEP, RRT_TIMEOUT, SHOW_RRT_SEARCH, SMOOTHING_ITERATIONS


@dataclass
class TreeNode:
    q: list
    parent: 'TreeNode | None' = None

    def retrace(self):
        path, node = [], self
        while node is not None:
            path.append(node.q)
            node = node.parent
        return path[::-1]


def steer(start, target):
    distance = configuration_distance(start, target)
    if distance <= RRT_STEP:
        return list(target)
    return [a + RRT_STEP / distance * (b - a) for a, b in zip(start, target)]


def smooth_path(raw_path, seed, edge_safe, path_safe):
    """Accept only collision-free shortcuts that reduce joint-space length."""
    path = [list(q) for q in raw_path]
    cost = path_length(path)
    rng = random.Random(seed)
    for _ in range(SMOOTHING_ITERATIONS):
        if len(path) <= 2:
            break
        lengths = [configuration_distance(a, b) for a, b in zip(path[:-1], path[1:])]
        if sum(lengths) <= 1e-12:
            break
        i = rng.choices(range(len(lengths)), weights=lengths, k=1)[0]
        j = rng.choices(range(len(lengths)), weights=lengths, k=1)[0]
        if i == j:
            continue
        i, j = sorted((i, j))
        alpha, beta = rng.random(), rng.random()
        point1 = [a + alpha * (b - a) for a, b in zip(path[i], path[i + 1])]
        point2 = [a + beta * (b - a) for a, b in zip(path[j], path[j + 1])]
        if not edge_safe(point1, point2):
            continue
        candidate = path[:i + 1] + [point1, point2] + path[j + 1:]
        new_cost = path_length(candidate)
        if new_cost < cost and path_safe(candidate):
            path, cost = candidate, new_cost
    return path


class Planner:
    def __init__(self, checker):
        self.checker = checker
        self.scene = checker.scene

    def draw_search_edge(self, parent, child, start_side, debug_ids):
        if not (self.scene.gui and SHOW_RRT_SEARCH):
            return
        self.scene.set_configuration(parent)
        start = self.scene.tcp_position()
        self.scene.set_configuration(child)
        end = self.scene.tcp_position()
        color = [1.0, 0.60, 0.08] if start_side else [0.15, 0.70, 1.0]
        debug_ids.append(p.addUserDebugLine(start, end, color, lineWidth=1.4, lifeTime=0))
        time.sleep(0.020)

    def connect(self, start, goal, seed, edge_safe):
        rng = random.Random(seed)
        start_tree, goal_tree = [TreeNode(list(start))], [TreeNode(list(goal))]
        tree_a, tree_b = start_tree, goal_tree
        a_is_start = True
        debug_ids = []
        start_time = time.perf_counter()

        def extend(tree, target):
            nearest = min(tree, key=lambda node: configuration_distance(node.q, target))
            q_new = steer(nearest.q, target)
            if not edge_safe(nearest.q, q_new):
                return "TRAPPED", nearest
            node = TreeNode(q_new, nearest)
            tree.append(node)
            self.draw_search_edge(nearest.q, q_new, tree is start_tree, debug_ids)
            return ("REACHED" if configuration_distance(q_new, target) < 1e-9 else "ADVANCED"), node

        def connect_tree(tree, target):
            while True:
                status, node = extend(tree, target)
                if status != "ADVANCED":
                    return status, node

        try:
            for _ in range(RRT_ITERATIONS):
                if time.perf_counter() - start_time >= RRT_TIMEOUT:
                    break
                sample = [rng.uniform(low, high) for low, high in
                          zip(self.scene.lower_limits, self.scene.upper_limits)]
                status_a, node_a = extend(tree_a, sample)
                if status_a != "TRAPPED":
                    status_b, node_b = connect_tree(tree_b, node_a.q)
                    if status_b == "REACHED":
                        first, second = (node_a, node_b) if a_is_start else (node_b, node_a)
                        if self.scene.gui and SHOW_RRT_SEARCH:
                            time.sleep(0.30)
                        return first.retrace() + second.retrace()[-2::-1]
                tree_a, tree_b = tree_b, tree_a
                a_is_start = not a_is_start
            return None
        finally:
            for item in debug_ids:
                p.removeUserDebugItem(item)

    def plan(self, name, start, goal, seed, **options):
        def edge_safe(a, b):
            return self.checker.edge_safe(a, b, **options)

        def path_safe(path):
            return self.checker.path_safe(path, **options)

        if not self.checker.configuration_safe(start, **options):
            raise RuntimeError(f"Invalid start configuration: {name}")
        if not self.checker.configuration_safe(goal, **options):
            raise RuntimeError(f"Invalid goal configuration: {name}")
        raw = [list(start), list(goal)] if edge_safe(start, goal) else self.connect(start, goal, seed, edge_safe)
        if raw is None:
            raise RuntimeError(f"RRT-Connect failed: {name}")
        path = smooth_path(raw, seed + 1000, edge_safe, path_safe)
        if not path_safe(path):
            raise RuntimeError(f"Invalid optimized path: {name}")
        return path

    def draw_path(self, path, color, restore=False):
        if not self.scene.gui:
            return
        original, _ = self.scene.arm_state()
        points = []
        for i, (a, b) in enumerate(zip(path[:-1], path[1:])):
            samples = interpolate_edge(a, b, max_joint_step=0.02)
            for q in samples[1:] if i else samples:
                self.scene.set_configuration(q)
                points.append(self.scene.tcp_position())
        for a, b in zip(points[:-1], points[1:]):
            p.addUserDebugLine(a, b, color, lineWidth=5, lifeTime=0)
            time.sleep(0.004)
        if restore:
            self.scene.set_configuration(original)
