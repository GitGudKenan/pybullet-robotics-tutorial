"""Joint-space collision checking, including the carried cube."""

import math

import pybullet as p

from config import EDGE_STEP, GRASP_OFFSET, SAFETY_CLEARANCE, TABLE_TOP


def configuration_distance(q1, q2):
    return math.sqrt(sum((q2[i] - q1[i]) ** 2 for i in range(7)))


def path_length(path):
    return sum(configuration_distance(a, b) for a, b in zip(path[:-1], path[1:]))


def interpolate_edge(q_start, q_goal, max_joint_step=EDGE_STEP):
    steps = max(1, math.ceil(max(abs(b - a) for a, b in zip(q_start, q_goal)) / max_joint_step))
    return [[a + (i / steps) * (b - a) for a, b in zip(q_start, q_goal)]
            for i in range(steps + 1)]


class CollisionChecker:
    def __init__(self, scene, cube, obstacles):
        self.scene = scene
        self.cube = cube
        self.obstacles = list(obstacles)
        self.clearance = SAFETY_CLEARANCE
        lower, upper = p.getAABB(cube)
        self.half_extents = [(upper[i] - lower[i]) / 2 for i in range(3)]
        shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=self.half_extents)
        # A planning-only proxy follows the TCP, never the physical cube.
        self.proxy = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=shape,
                                       basePosition=[0, 0, -10])
        self.relative_orientation = p.getQuaternionFromEuler([math.pi, 0, 0])

    def park_proxy(self):
        p.resetBasePositionAndOrientation(self.proxy, [0, 0, -10], [0, 0, 0, 1])

    def update_proxy(self):
        position, orientation = self.scene.tcp_pose()
        pose = p.multiplyTransforms(position, orientation, [0, 0, GRASP_OFFSET],
                                    self.relative_orientation)
        p.resetBasePositionAndOrientation(self.proxy, *pose)

    def inside_limits(self, q):
        return all(low <= value <= high for low, value, high in
                   zip(self.scene.lower_limits, q, self.scene.upper_limits))

    def relevant_self_contacts(self, distance):
        robot = self.scene.robot
        return [point for point in p.getClosestPoints(robot, robot, distance=distance)
                if point[3] != point[4]
                and tuple(sorted((point[3], point[4]))) not in self.scene.disabled_pairs]

    def configuration_safe(self, q, carrying_object=False, allow_support_contact=False,
                           robot_table_clearance=None):
        if not self.inside_limits(q):
            return False
        self.scene.set_configuration(q)
        if carrying_object:
            self.update_proxy()
        else:
            self.park_proxy()

        robot, table = self.scene.robot, self.scene.table
        if any(p.getClosestPoints(robot, obs, self.clearance) for obs in self.obstacles):
            return False
        clearance = self.clearance if robot_table_clearance is None else robot_table_clearance
        # The robot base is intentionally mounted on the worktable.
        if any(point[3] != -1 for point in p.getClosestPoints(robot, table, clearance)):
            return False
        if self.relevant_self_contacts(self.clearance):
            return False
        if carrying_object:
            if any(p.getClosestPoints(self.proxy, obs, self.clearance) for obs in self.obstacles):
                return False
            if p.getClosestPoints(self.proxy, table, self.clearance):
                z = p.getBasePositionAndOrientation(self.proxy)[0][2]
                if not allow_support_contact or z < TABLE_TOP + self.half_extents[2] - 0.003:
                    return False
        return True

    def edge_safe(self, start, goal, **options):
        return all(self.configuration_safe(q, **options) for q in interpolate_edge(start, goal))

    def path_safe(self, path, **options):
        if path is None or len(path) == 0:
            return False
        if len(path) == 1:
            return self.configuration_safe(path[0], **options)
        return all(self.edge_safe(a, b, **options) for a, b in zip(path[:-1], path[1:]))

    def transport_contact(self):
        """Detect forbidden physical contacts during the carrying phase."""
        robot, table = self.scene.robot, self.scene.table
        return (any(p.getContactPoints(robot, obs) or p.getContactPoints(self.cube, obs)
                    for obs in self.obstacles)
                or any(point[3] != -1 for point in p.getContactPoints(robot, table))
                or bool(self.relevant_self_contacts(0.0))
                or bool(p.getContactPoints(self.cube, table)))
