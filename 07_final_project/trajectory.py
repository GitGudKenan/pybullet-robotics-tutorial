"""Limit-aware, continuous piecewise-quintic trajectories."""

import math
from dataclasses import dataclass

import numpy as np

from collision import configuration_distance
from config import (EDGE_STEP, JOINT_ACCELERATION_LIMITS, JOINT_JERK_LIMITS,
                    JOINT_VELOCITY_LIMITS, TIME_STEP)


def minimum_quintic_duration(delta_q, safety_factor=1.05):
    """Return a joint-limit-aware duration for quintic time scaling.

    For h(s)=10s^3-15s^4+6s^5:
        max(h_dot)   = 1.875 / T
        max(|h_ddot|)= (10/sqrt(3)) / T^2
        max(|h_jerk|)= 60 / T^3

    The returned duration keeps the desired joint velocity, acceleration
    and jerk inside the Panda reference limits defined in the setup.
    """

    delta_q = np.abs(
        np.asarray(
            delta_q,
            dtype=float,
        )
    )

    velocity_time = np.max(
        1.875
        * delta_q
        / JOINT_VELOCITY_LIMITS
    )

    acceleration_time = np.max(
        np.sqrt(
            (10.0 / math.sqrt(3.0))
            * delta_q
            / JOINT_ACCELERATION_LIMITS
        )
    )

    jerk_time = np.max(
        np.cbrt(
            60.0
            * delta_q
            / JOINT_JERK_LIMITS
        )
    )

    return float(
        safety_factor
        * max(
            velocity_time,
            acceleration_time,
            jerk_time,
            2.0 * TIME_STEP,
        )
    )


def segment_timing(path_np, total_duration):
    """Compute collision-path segment timing without changing RRT waypoints."""
    segment_lengths = np.array([
        configuration_distance(path_np[i], path_np[i + 1])
        for i in range(len(path_np) - 1)
    ], dtype=float)

    total_length = float(np.sum(segment_lengths))
    if total_length <= 1e-12:
        return segment_lengths, np.zeros_like(segment_lengths), total_length

    minimum_segment_duration = 0.30
    segment_durations = []

    for segment_index, length in enumerate(segment_lengths):
        proportional_duration = total_duration * float(length) / total_length
        delta_q = path_np[segment_index + 1] - path_np[segment_index]
        limit_aware_duration = minimum_quintic_duration(delta_q)
        segment_durations.append(max(
            minimum_segment_duration,
            proportional_duration,
            limit_aware_duration,
        ))

    return (
        segment_lengths,
        np.asarray(segment_durations, dtype=float),
        total_length,
    )


def waypoint_velocities_for_blend(path_np, segment_durations, blend_factor):
    """Create conservative tangent velocities for C2-continuous waypoint motion.

    A tangent is used only when a joint moves in the same direction on both
    sides of an internal waypoint. Reversals keep zero waypoint velocity.
    This avoids the stop-start behavior of independent quintic segments while
    remaining conservative near sharp RRT corners.
    """
    waypoint_velocities = np.zeros_like(path_np, dtype=float)

    for waypoint_index in range(1, len(path_np) - 1):
        previous_duration = float(segment_durations[waypoint_index - 1])
        next_duration = float(segment_durations[waypoint_index])

        previous_slope = (
            path_np[waypoint_index] - path_np[waypoint_index - 1]
        ) / previous_duration
        next_slope = (
            path_np[waypoint_index + 1] - path_np[waypoint_index]
        ) / next_duration

        same_direction = previous_slope * next_slope > 0.0
        denominator = previous_slope + next_slope
        valid = same_direction & (np.abs(denominator) > 1e-12)

        tangent = np.zeros(7, dtype=float)
        tangent[valid] = (
            2.0
            * previous_slope[valid]
            * next_slope[valid]
            / denominator[valid]
        )

        tangent *= float(blend_factor)
        tangent = np.clip(
            tangent,
            -0.80 * JOINT_VELOCITY_LIMITS,
            0.80 * JOINT_VELOCITY_LIMITS,
        )
        waypoint_velocities[waypoint_index] = tangent

    return waypoint_velocities


def quintic_coefficients(q_start, q_goal, v_start, v_goal, duration):
    """Quintic polynomial with zero acceleration at both segment boundaries."""
    duration = float(duration)
    delta_q = q_goal - q_start

    c0 = np.asarray(q_start, dtype=float)
    c1 = np.asarray(v_start, dtype=float)
    c2 = np.zeros(7, dtype=float)

    c3 = (
        20.0 * delta_q
        - (8.0 * v_goal + 12.0 * v_start) * duration
    ) / (2.0 * duration**3)

    c4 = (
        -30.0 * delta_q
        + (14.0 * v_goal + 16.0 * v_start) * duration
    ) / (2.0 * duration**4)

    c5 = (
        12.0 * delta_q
        - (6.0 * v_goal + 6.0 * v_start) * duration
    ) / (2.0 * duration**5)

    return c0, c1, c2, c3, c4, c5


def evaluate_quintic(coefficients, t):
    c0, c1, c2, c3, c4, c5 = coefficients
    t2 = t * t
    t3 = t2 * t
    t4 = t3 * t
    t5 = t4 * t

    q = c0 + c1 * t + c2 * t2 + c3 * t3 + c4 * t4 + c5 * t5
    qd = c1 + 2.0 * c2 * t + 3.0 * c3 * t2 + 4.0 * c4 * t3 + 5.0 * c5 * t4
    qdd = 2.0 * c2 + 6.0 * c3 * t + 12.0 * c4 * t2 + 20.0 * c5 * t3
    qddd = 6.0 * c3 + 24.0 * c4 * t + 60.0 * c5 * t2
    return q, qd, qdd, qddd


def reference_limit_ratios(path_np, segment_durations, waypoint_velocities):
    max_qd = np.zeros(7, dtype=float)
    max_qdd = np.zeros(7, dtype=float)
    max_qddd = np.zeros(7, dtype=float)

    for segment_index, duration in enumerate(segment_durations):
        coefficients = quintic_coefficients(
            path_np[segment_index],
            path_np[segment_index + 1],
            waypoint_velocities[segment_index],
            waypoint_velocities[segment_index + 1],
            duration,
        )

        for sample_index in range(41):
            t = float(duration) * sample_index / 40.0
            _, qd, qdd, qddd = evaluate_quintic(coefficients, t)
            max_qd = np.maximum(max_qd, np.abs(qd))
            max_qdd = np.maximum(max_qdd, np.abs(qdd))
            max_qddd = np.maximum(max_qddd, np.abs(qddd))

    velocity_ratio = float(np.max(max_qd / JOINT_VELOCITY_LIMITS))
    acceleration_ratio = float(np.max(max_qdd / JOINT_ACCELERATION_LIMITS))
    jerk_ratio = float(np.max(max_qddd / JOINT_JERK_LIMITS))

    return velocity_ratio, acceleration_ratio, jerk_ratio


@dataclass
class Trajectory:
    path: np.ndarray
    durations: np.ndarray
    velocities: np.ndarray

    def segments(self):
        for i, duration in enumerate(self.durations):
            coefficients = quintic_coefficients(
                self.path[i], self.path[i + 1], self.velocities[i],
                self.velocities[i + 1], duration,
            )
            yield coefficients, float(duration)


def profile_collision_safe(trajectory, checker, **options):
    """Check the actual blended reference, not just the original RRT edges."""
    original, _ = checker.scene.arm_state()
    try:
        for i, (coefficients, duration) in enumerate(trajectory.segments()):
            delta_q = np.abs(trajectory.path[i + 1] - trajectory.path[i])
            samples = max(8, math.ceil(float(np.max(delta_q)) / EDGE_STEP) * 3)
            for j in range(samples + 1):
                q, _, _, _ = evaluate_quintic(coefficients, duration * j / samples)
                if not checker.configuration_safe(q, **options):
                    return False
        return True
    finally:
        checker.scene.set_configuration(original)


def prepare_trajectory(path, nominal_duration, checker, **options):
    """Blend internal velocities; reduce blending if collision checks fail."""
    path = np.asarray(path, dtype=float)
    _, base_durations, length = segment_timing(path, nominal_duration)
    if length <= 1e-12:
        return Trajectory(path, np.array([]), np.zeros_like(path))

    for blend in (0.80, 0.60, 0.40, 0.20):
        durations = base_durations.copy()
        for _ in range(4):
            velocities = waypoint_velocities_for_blend(path, durations, blend)
            v_ratio, a_ratio, j_ratio = reference_limit_ratios(path, durations, velocities)
            scale = max(1.0, v_ratio, math.sqrt(max(0.0, a_ratio)), np.cbrt(max(0.0, j_ratio)))
            if scale <= 1.001:
                break
            durations *= 1.03 * scale
        velocities = waypoint_velocities_for_blend(path, durations, blend)
        trajectory = Trajectory(path, durations, velocities)
        if profile_collision_safe(trajectory, checker, **options):
            return trajectory

    # Independent quintic segments stay on the collision-checked RRT edges.
    return Trajectory(path, base_durations, np.zeros_like(path))
