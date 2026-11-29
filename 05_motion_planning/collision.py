import math

import numpy as np
import pybullet as p

from scene import set_configuration


SAFETY_CLEARANCE = 0.01
EDGE_MAX_JOINT_STEP = 0.01


def get_joint_limits(robot_id):
    """Return the lower and upper arm joint limits."""

    limits = [
        p.getJointInfo(robot_id, joint)[8:10]
        for joint in range(7)
    ]

    return np.array(limits).T


def configure_self_collision(robot_id):
    """Apply the Panda semantic self-collision filters."""

    link_indices = {
        p.getBodyInfo(robot_id)[0].decode("utf-8"): -1
    }

    adjacent_pairs = set()

    for joint in range(p.getNumJoints(robot_id)):
        info = p.getJointInfo(robot_id, joint)

        link_indices[info[12].decode("utf-8")] = joint

        adjacent_pairs.add(
            tuple(sorted((joint, info[16])))
        )

    # Original semantic collision pairs
    semantic_pairs = {
        "panda_link0": [
            "panda_link1", "panda_link2",
            "panda_link3", "panda_link4"
        ],
        "panda_link1": [
            "panda_link2", "panda_link3", "panda_link4"
        ],
        "panda_link2": [
            "panda_link3", "panda_link4", "panda_link6"
        ],
        "panda_link3": [
            "panda_link4", "panda_link5",
            "panda_link6", "panda_link7"
        ],
        "panda_link4": [
            "panda_link5", "panda_link6", "panda_link7"
        ],
        "panda_link5": [
            "panda_link6"
        ],
        "panda_link6": [
            "panda_link7"
        ],
        "panda_hand": [
            "panda_leftfinger", "panda_rightfinger",
            "panda_link3", "panda_link4",
            "panda_link6", "panda_link7"
        ],
        "panda_leftfinger": [
            "panda_rightfinger",
            "panda_link3", "panda_link4",
            "panda_link6", "panda_link7"
        ],
        "panda_rightfinger": [
            "panda_link3", "panda_link4",
            "panda_link6", "panda_link7"
        ]
    }

    disabled_pairs = adjacent_pairs.copy()

    for name_a, names_b in semantic_pairs.items():
        for name_b in names_b:
            if name_a in link_indices and name_b in link_indices:
                pair = tuple(sorted((
                    link_indices[name_a],
                    link_indices[name_b]
                )))

                disabled_pairs.add(pair)

    for link_a, link_b in disabled_pairs:
        p.setCollisionFilterPair(
            robot_id,
            robot_id,
            link_a,
            link_b,
            enableCollision=0
        )

    return disabled_pairs


class CollisionChecker:
    def __init__(self, robot_id, table_id, obstacle_ids):
        self.robot_id = robot_id
        self.table_id = table_id
        self.obstacle_ids = obstacle_ids

        self.lower_limits, self.upper_limits = (
            get_joint_limits(robot_id)
        )

        self.disabled_pairs = configure_self_collision(robot_id)

    def obstacle_clearance_is_safe(self):
        """Check clearance from every obstacle."""

        for obstacle_id in self.obstacle_ids:
            points = p.getClosestPoints(
                self.robot_id,
                obstacle_id,
                distance=SAFETY_CLEARANCE
            )

            if points:
                return False

        return True

    def table_clearance_is_safe(self):
        """Check table clearance, excluding the robot base."""

        points = p.getClosestPoints(
            self.robot_id,
            self.table_id,
            distance=SAFETY_CLEARANCE
        )

        return not any(
            point[3] != -1 for point in points
        )

    def self_collision_clearance_is_safe(self):
        """Check clearance between relevant robot links."""

        points = p.getClosestPoints(
            self.robot_id,
            self.robot_id,
            distance=SAFETY_CLEARANCE
        )

        for point in points:
            link_a, link_b = point[3], point[4]

            if link_a == link_b:
                continue

            pair = tuple(sorted((link_a, link_b)))

            if pair not in self.disabled_pairs:
                return False

        return True

    def configuration_free(self, q):
        """Validate a robot configuration."""

        q = np.asarray(q)

        if np.any(q < self.lower_limits):
            return False

        if np.any(q > self.upper_limits):
            return False

        set_configuration(self.robot_id, q)
        p.performCollisionDetection()

        return (
            self.obstacle_clearance_is_safe()
            and self.table_clearance_is_safe()
            and self.self_collision_clearance_is_safe()
        )

    def edge_free(self, q_start, q_goal):
        """Validate an edge in configuration space."""

        max_delta = np.max(np.abs(q_goal - q_start))

        steps = max(
            1,
            math.ceil(max_delta / EDGE_MAX_JOINT_STEP)
        )

        for q in np.linspace(q_start, q_goal, steps + 1):
            if not self.configuration_free(q):
                return False

        return True

    def path_free(self, path):
        """Validate the complete planned path."""

        if path is None or len(path) == 0:
            return False

        if not self.configuration_free(path[0]):
            return False

        return all(
            self.edge_free(q_start, q_goal)
            for q_start, q_goal in zip(path[:-1], path[1:])
        )
