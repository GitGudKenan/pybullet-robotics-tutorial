"""Offline task planning and physical grasp, transport and release."""

import math
from dataclasses import dataclass

import numpy as np
import pybullet as p

from collision import CollisionChecker
from config import (
    FINGER_JOINTS, GRIPPER_CLOSED, GRIPPER_DURATION, GRIPPER_OPEN, HOME,
    MAXIMUM_OBJECT_TCP_DISTANCE, MAXIMUM_PLACEMENT_ERROR, MINIMUM_LIFT,
    PLANNER_SEED, SAFETY_CLEARANCE, TIME_STEP,
)
from kinematics import InverseKinematics
from rrt_connect import Planner
from trajectory import evaluate_quintic, prepare_trajectory, Trajectory


@dataclass
class TaskPlan:
    index: int
    checker: CollisionChecker
    configurations: dict
    trajectories: dict
    target: np.ndarray


def plan_task(scene, task_index, cube, other_cube, destination):
    """Precompute all six paths and their execution profiles before motion."""
    checker = CollisionChecker(scene, cube, scene.obstacles + [other_cube])
    planner = Planner(checker)
    pick = p.getBasePositionAndOrientation(cube)[0]
    place = [*destination, pick[2]]
    q = InverseKinematics(checker).task_configurations(task_index, pick, place)

    # Name, endpoints, duration, payload, support contact and table clearance.
    segments = [
        ("approach", "home", "pick_approach", 2.5, False, False, SAFETY_CLEARANCE),
        ("descend", "pick_approach", "pick_grasp", 1.5, False, False, 0.0),
        ("lift", "pick_grasp", "pick_transport", 2.0, True, True, 0.0),
        ("transport", "pick_transport", "place_transport", 8.0, True, False, SAFETY_CLEARANCE),
        ("lower", "place_transport", "place_grasp", 1.5, True, True, 0.0),
        ("retreat", "place_grasp", "place_approach", 1.5, False, False, 0.0),
    ]
    paths, trajectories = {}, {}
    for i, (name, start, goal, duration, carrying, support, clearance) in enumerate(segments):
        paths[name] = planner.plan(name, q[start], q[goal], PLANNER_SEED + i,
                                   carrying_object=carrying, allow_support_contact=support,
                                   robot_table_clearance=clearance)
    color = [1.0, 0.75, 0.0] if task_index == 1 else [0.10, 0.55, 0.95]
    for path in paths.values():
        planner.draw_path(path, color)
    scene.reset_robot()
    checker.park_proxy()
    p.performCollisionDetection()
    for name, _, _, duration, carrying, support, clearance in segments:
        trajectories[name] = prepare_trajectory(paths[name], duration, checker,
                                                carrying_object=carrying, allow_support_contact=support,
                                                robot_table_clearance=clearance)
    checker.park_proxy()
    return TaskPlan(task_index, checker, q, trajectories, np.asarray(place))


def plan_home(scene, task, seed):
    checker = task.checker
    # Both physical cubes are obstacles during the empty-handed return.
    original_obstacles = checker.obstacles
    checker.obstacles = scene.obstacles + scene.cubes
    try:
        planner = Planner(checker)
        path = planner.plan("return home", task.configurations["place_approach"], HOME, seed,
                            robot_table_clearance=SAFETY_CLEARANCE)
        planner.draw_path(path, [0.72, 0.72, 0.72], restore=True)
        trajectory = prepare_trajectory(path, 3.0, checker, robot_table_clearance=SAFETY_CLEARANCE)
        scene.set_configuration(HOME)
        return trajectory
    finally:
        checker.obstacles = original_obstacles
        checker.park_proxy()


def execute_trajectory(controller, trajectory: Trajectory, gripper, checker=None):
    """Track a precomputed trajectory using torque control at every physics step."""
    if len(trajectory.durations) == 0:
        return True
    contact = False
    for coefficients, duration in trajectory.segments():
        steps = max(2, math.ceil(duration / TIME_STEP))
        for i in range(steps):
            t = min((i + 1) * TIME_STEP, duration)
            q, qd, _, _ = evaluate_quintic(coefficients, t)
            controller.step(q, qd, gripper)
            if checker is not None and checker.transport_contact():
                contact = True
    controller.step(trajectory.path[-1], np.zeros(7), gripper, sleep=False)
    return not contact


def execute_task(controller, task):
    """Run one physical pick-and-place task and validate the final result."""
    checker = task.checker
    scene, cube = checker.scene, checker.cube
    q = task.configurations
    trajectories = task.trajectories

    def move(name, gripper, monitor=False):
        return execute_trajectory(controller, trajectories[name], gripper, checker if monitor else None)

    def position():
        return np.asarray(p.getBasePositionAndOrientation(cube)[0])

    print(f"Task {task.index}: approach and grasp", flush=True)
    controller.hold(HOME, 0.5, GRIPPER_OPEN, round_up=True)
    move("approach", GRIPPER_OPEN)
    move("descend", GRIPPER_OPEN)
    actual_q, _ = scene.arm_state()
    controller.hold(actual_q, GRIPPER_DURATION, GRIPPER_CLOSED, round_up=True)
    controller.hold(actual_q, 0.5, GRIPPER_CLOSED)
    before_lift = position()
    move("lift", GRIPPER_CLOSED)
    controller.hold(q["pick_transport"], 0.5, GRIPPER_CLOSED)
    lifted = position()
    grasped = (
        lifted[2] - before_lift[2] >= MINIMUM_LIFT
        and np.linalg.norm(lifted - scene.tcp_position()) <= MAXIMUM_OBJECT_TCP_DISTANCE
        and all(p.getContactPoints(scene.robot, cube, linkIndexA=j) for j in FINGER_JOINTS)
    )
    if not grasped:
        print(f"Task {task.index}: grasp failed.")
        return False

    print(f"Task {task.index}: transport and release", flush=True)
    contact_free = move("transport", GRIPPER_CLOSED, monitor=True)
    controller.hold(q["place_transport"], 0.5, GRIPPER_CLOSED)
    move("lower", GRIPPER_CLOSED)
    controller.hold(q["place_grasp"], 0.5, GRIPPER_CLOSED)
    controller.hold(q["place_grasp"], GRIPPER_DURATION, GRIPPER_OPEN, round_up=True)
    controller.hold(q["place_grasp"], 1.0, GRIPPER_OPEN)
    move("retreat", GRIPPER_OPEN)
    controller.hold(q["place_approach"], 1.0, GRIPPER_OPEN)

    error = np.linalg.norm(position() - task.target)
    on_table = bool(p.getContactPoints(cube, scene.table))
    success = contact_free and error <= MAXIMUM_PLACEMENT_ERROR and on_table
    print(f"Task {task.index}: placement error {error * 1000:.2f} mm | "
          f"transport contact {'NO' if contact_free else 'YES'} | {'OK' if success else 'FAILED'}")
    return bool(success)
