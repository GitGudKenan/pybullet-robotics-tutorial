"""Offline inverse kinematics with pose and collision validation."""

import math

import pybullet as p

from collision import configuration_distance
from config import APPROACH_HEIGHT, GRASP_OFFSET, HOME, TCP_LINK, TRANSPORT_HEIGHT

POSITION_TOLERANCE = 0.004
ORIENTATION_TOLERANCE = math.radians(6)


def downward_orientation(yaw):
    return p.getQuaternionFromEuler([math.pi, 0, yaw])


def orientation_error(q1, q2):
    dot = abs(sum(float(a) * float(b) for a, b in zip(q1, q2)))
    return 2 * math.acos(min(1.0, max(-1.0, dot)))


class InverseKinematics:
    def __init__(self, checker):
        self.checker = checker
        self.scene = checker.scene

    def clamp(self, q):
        return [min(max(float(value), low + 1e-6), high - 1e-6)
                for value, low, high in zip(q, self.scene.lower_limits, self.scene.upper_limits)]

    def rest_poses(self, reference):
        reference = self.clamp(reference)
        seeds = [reference, self.clamp(HOME)]
        for joint, delta in [(0, 0.45), (0, -0.45), (2, 0.45), (2, -0.45),
                             (4, 0.45), (4, -0.45), (6, 0.60), (6, -0.60)]:
            candidate = list(reference)
            candidate[joint] += delta
            seeds.append(self.clamp(candidate))
        unique = []
        for candidate in seeds:
            if not any(max(abs(a - b) for a, b in zip(candidate, other)) < 1e-4 for other in unique):
                unique.append(candidate)
        return unique

    def normalize_angles(self, q, reference):
        """Choose equivalent revolute angles within the URDF joint limits."""
        normalized = []
        for i, raw in enumerate(q):
            candidates = [float(raw) + 2 * math.pi * turns for turns in range(-2, 3)]
            candidates = [v for v in candidates if self.scene.lower_limits[i] - 1e-9 <= v
                          <= self.scene.upper_limits[i] + 1e-9]
            normalized.append(min(candidates, key=lambda v: abs(v - reference[i])) if candidates else raw)
        return normalized

    def solve(self, label, position, orientation, reference, **collision_options):
        valid = []
        unique = []
        for rest in self.rest_poses(reference):
            # Preserve the original Panda null-space IK call and local seed order.
            raw = p.calculateInverseKinematics(
                self.scene.robot, TCP_LINK, position, orientation,
                lowerLimits=self.scene.lower_limits, upperLimits=self.scene.upper_limits,
                jointRanges=self.scene.joint_ranges, restPoses=rest,
                maxNumIterations=800, residualThreshold=1e-7,
            )[:7]
            q = self.normalize_angles(raw, reference)
            if any(max(abs(a - b) for a, b in zip(q, other)) < 1e-4 for other in unique):
                continue
            unique.append(q)
            if not self.checker.inside_limits(q):
                continue
            self.scene.set_configuration(q)
            actual_position, actual_orientation = self.scene.tcp_pose()
            position_error = math.sqrt(sum((a - b)**2 for a, b in zip(actual_position, position)))
            angle_error = orientation_error(actual_orientation, orientation)
            if position_error > POSITION_TOLERANCE or angle_error > ORIENTATION_TOLERANCE:
                continue
            if self.checker.configuration_safe(q, **collision_options):
                score = configuration_distance(reference, q) + 25 * position_error + 0.25 * angle_error
                valid.append((score, q))
        if not valid:
            raise RuntimeError(f"No valid IK solution for {label}.")
        return min(valid, key=lambda candidate: candidate[0])[1]

    def task_configurations(self, task_index, pick, place):
        """Solve the six verified endpoint poses of one task."""
        z = pick[2]
        pick_orientation = downward_orientation(math.radians(30 if task_index == 1 else -90))
        place_orientation = downward_orientation(math.radians(60 if task_index == 1 else -30))
        stage = [place[0], place[1], z + 0.08]
        if task_index == 1:
            stage[0] += 0.6469171558408555 - 0.60
            stage[1] += 0.3172852679413678 - 0.30
        specifications = [
            ("pick_approach", [*pick[:2], z + APPROACH_HEIGHT], pick_orientation, False, False, self.checker.clearance),
            ("pick_grasp", [*pick[:2], z + GRASP_OFFSET], pick_orientation, False, False, 0.0),
            ("pick_transport", [*pick[:2], z + TRANSPORT_HEIGHT], pick_orientation, True, False, self.checker.clearance),
            ("place_transport", stage, place_orientation, True, False, self.checker.clearance),
            ("place_grasp", [*place[:2], z + GRASP_OFFSET], place_orientation, True, True, 0.0),
            ("place_approach", [*place[:2], z + APPROACH_HEIGHT], place_orientation, False, False, 0.0),
        ]
        configurations = {"home": list(HOME)}
        reference = configurations["home"]
        for name, position, orientation, carrying, support, clearance in specifications:
            reference = self.solve(name, position, orientation, reference, carrying_object=carrying,
                                   allow_support_contact=support, robot_table_clearance=clearance)
            configurations[name] = reference
        self.scene.reset_robot()
        self.checker.park_proxy()
        return configurations
