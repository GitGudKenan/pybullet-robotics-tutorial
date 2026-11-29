"""Joint torque PID with gravity compensation and actuator limits."""

import math
import time

import numpy as np
import pybullet as p

from config import (
    ARM_JOINTS, FINGER_JOINTS, GRIPPER_FORCE, INTEGRAL_LIMIT, KD, KI, KP,
    TIME_STEP, TORQUE_LIMITS, TORQUE_RATE_LIMIT, VELOCITY_FILTER_HZ,
)


class PIDController:
    def __init__(self, scene):
        self.scene = scene
        self.integral = np.zeros(7)
        self.filtered_velocity = None
        self.previous_torque = None
        # Disable the default motors before commanding external torques.
        p.setJointMotorControlArray(scene.robot, ARM_JOINTS, p.VELOCITY_CONTROL,
                                    forces=[0.0] * 7)

    def gravity(self, q):
        """Inverse dynamics with zero velocity and acceleration returns g(q)."""
        positions = []
        for joint in self.scene.movable_joints:
            if joint in ARM_JOINTS:
                positions.append(float(q[ARM_JOINTS.index(joint)]))
            else:
                positions.append(float(p.getJointState(self.scene.robot, joint)[0]))
        zeros = [0.0] * len(positions)
        full_torque = p.calculateInverseDynamics(self.scene.robot, positions, zeros, zeros)
        return np.array([full_torque[i] for i in self.scene.arm_dofs])

    def command_arm(self, q_desired, qd_desired):
        q, qd = self.scene.arm_state()
        if self.filtered_velocity is None:
            self.filtered_velocity = qd.copy()
        else:
            rc = 1 / (2 * math.pi * VELOCITY_FILTER_HZ)
            alpha = TIME_STEP / (rc + TIME_STEP)
            self.filtered_velocity += alpha * (qd - self.filtered_velocity)

        error = np.asarray(q_desired) - q
        velocity_error = np.asarray(qd_desired) - self.filtered_velocity
        gravity_torque = self.gravity(q)

        # Conditional integration prevents integral windup at torque saturation.
        candidate = np.clip(self.integral + error * TIME_STEP, -INTEGRAL_LIMIT, INTEGRAL_LIMIT)
        candidate_torque = KP * error + KI * candidate + KD * velocity_error + gravity_torque
        blocked = ((candidate_torque > TORQUE_LIMITS) & (error > 0)) | (
            (candidate_torque < -TORQUE_LIMITS) & (error < 0))
        self.integral[~blocked] = candidate[~blocked]

        # PID + gravity compensation, followed by magnitude and slew-rate limits.
        torque = KP * error + KI * self.integral + KD * velocity_error + gravity_torque
        torque = np.clip(torque, -TORQUE_LIMITS, TORQUE_LIMITS)
        if self.previous_torque is not None:
            delta_limit = TORQUE_RATE_LIMIT * TIME_STEP
            delta = np.clip(torque - self.previous_torque, -delta_limit, delta_limit)
            torque = self.previous_torque + delta
        torque = np.clip(torque, -TORQUE_LIMITS, TORQUE_LIMITS)
        self.previous_torque = torque.copy()
        p.setJointMotorControlArray(self.scene.robot, ARM_JOINTS, p.TORQUE_CONTROL,
                                    forces=torque.tolist())

    def command_gripper(self, target):
        for joint in FINGER_JOINTS:
            p.setJointMotorControl2(self.scene.robot, joint, p.POSITION_CONTROL,
                                   targetPosition=target, force=GRIPPER_FORCE)

    def step(self, q, qd, gripper, sleep=True):
        self.command_arm(q, qd)
        self.command_gripper(gripper)
        p.stepSimulation()
        if self.scene.gui and sleep:
            time.sleep(TIME_STEP)

    def hold(self, q, duration, gripper, round_up=False):
        steps = max(2, math.ceil(duration / TIME_STEP)) if round_up else max(1, int(duration / TIME_STEP))
        for _ in range(steps):
            self.step(q, np.zeros(7), gripper)
