import math
import sys
import time
from pathlib import Path

import numpy as np
import pybullet as p


sys.path.insert(
    0,
    str(Path(__file__).resolve().parents[1] / "05_motion_planning")
)

from scene import (
    create_scene,
    get_configurations,
    get_place_configuration,
    set_configuration
)

from collision import CollisionChecker
from rrt_connect import rrt_connect_plan

from path_utils import (
    calculate_path_length,
    smooth_path,
    visualize_tcp_path
)


TIME_STEP = 1 / 240
ARM_JOINTS = list(range(7))
FINGER_JOINTS = [9, 10]
TCP_LINK = 11

GRIPPER_OPEN = 0.04
GRIPPER_FORCE = 20.0


def step_simulation(duration):
    """Advance the physics simulation."""

    for _ in range(math.ceil(duration / TIME_STEP)):
        p.stepSimulation()
        time.sleep(TIME_STEP)


def command_arm(robot_id, q):
    """Send position references to the arm motors."""

    forces = [
        p.getJointInfo(robot_id, joint)[10]
        for joint in ARM_JOINTS
    ]

    p.setJointMotorControlArray(
        robot_id,
        ARM_JOINTS,
        p.POSITION_CONTROL,
        targetPositions=q.tolist(),
        forces=forces
    )


def control_gripper(robot_id, opening):
    """Open or close the gripper."""

    p.setJointMotorControlArray(
        robot_id,
        FINGER_JOINTS,
        p.POSITION_CONTROL,
        targetPositions=[opening, opening],
        forces=[GRIPPER_FORCE, GRIPPER_FORCE]
    )

    step_simulation(1.0)


def solve_ik(robot_id, position, q_seed):
    """Calculate a downward-facing TCP configuration."""

    set_configuration(robot_id, q_seed)

    return np.array(
        p.calculateInverseKinematics(
            robot_id,
            TCP_LINK,
            targetPosition=position,
            targetOrientation=p.getQuaternionFromEuler(
                [math.pi, 0, 0]
            ),
            jointDamping=[0.01] * 9,
            maxNumIterations=500,
            residualThreshold=1e-6
        )[:7]
    )


def plan_motion(checker, q_start, q_goal):
    """Plan and optimize collision-free motion."""

    raw_path = rrt_connect_plan(
        q_start,
        q_goal,
        checker.lower_limits,
        checker.upper_limits,
        checker.configuration_free,
        checker.edge_free,
        seed=7
    )

    if not checker.path_free(raw_path):
        raise RuntimeError("Motion planning failed.")

    path, _ = smooth_path(raw_path, checker)

    if not checker.path_free(path):
        raise RuntimeError("Invalid optimized path.")

    return path


def execute_path(robot_id, path, duration):
    """Execute a path using physical joint motors."""

    total_length = calculate_path_length(path)

    if total_length <= 1e-12:
        return

    for q_start, q_goal in zip(path[:-1], path[1:]):
        edge_length = np.linalg.norm(q_goal - q_start)

        if edge_length <= 1e-12:
            continue

        edge_duration = duration * edge_length / total_length

        steps = max(
            2,
            math.ceil(edge_duration / TIME_STEP)
        )

        for s in np.linspace(0, 1, steps + 1)[1:]:

            # Cubic time scaling
            h = 3 * s**2 - 2 * s**3

            q_desired = q_start + h * (q_goal - q_start)

            command_arm(robot_id, q_desired)

            p.stepSimulation()
            time.sleep(TIME_STEP)

    command_arm(robot_id, path[-1])
    step_simulation(0.5)


def main():
    p.connect(p.GUI)

    try:
        robot_id, table_id, obstacle_ids, object_id = (
            create_scene(return_object=True)
        )

        q_home, q_pick = get_configurations(robot_id)
        q_place = get_place_configuration(robot_id, q_home)

        checker = CollisionChecker(
            robot_id, table_id, obstacle_ids
        )

        # Configure contact friction
        p.changeDynamics(
            object_id, -1, lateralFriction=1.0
        )

        for joint in FINGER_JOINTS:
            p.changeDynamics(
                robot_id, joint, lateralFriction=1.0
            )

            p.resetJointState(
                robot_id, joint, GRIPPER_OPEN
            )

        set_configuration(robot_id, q_home)
        command_arm(robot_id, q_home)

        control_gripper(robot_id, GRIPPER_OPEN)

        # Read the settled object position
        object_position = np.array(
            p.getBasePositionAndOrientation(object_id)[0]
        )

        grasp_height = object_position[2] + 0.005

        # Calculate grasp and release configurations
        q_grasp = solve_ik(
            robot_id,
            [object_position[0], object_position[1], grasp_height],
            q_pick
        )

        q_release = solve_ik(
            robot_id,
            [0.55, 0.25, grasp_height],
            q_place
        )

        # Plan all motions before execution
        print("Planning motion...")

        approach_path = plan_motion(
            checker, q_home, q_pick
        )

        transport_path = plan_motion(
            checker, q_pick, q_place
        )

        return_path = plan_motion(
            checker, q_place, q_home
        )

        if not checker.edge_free(q_pick, q_grasp):
            raise RuntimeError("Invalid grasp approach.")

        if not checker.edge_free(q_place, q_release):
            raise RuntimeError("Invalid release approach.")

        visualize_tcp_path(robot_id, transport_path)

        # Restore initial configuration
        set_configuration(robot_id, q_home)
        command_arm(robot_id, q_home)

        control_gripper(robot_id, GRIPPER_OPEN)

        print("1. Moving to pick position")
        execute_path(robot_id, approach_path, 4.0)

        print("2. Descending")
        execute_path(robot_id, [q_pick, q_grasp], 2.0)

        print("3. Grasping object")
        control_gripper(robot_id, 0.0)

        print("4. Lifting object")
        execute_path(robot_id, [q_grasp, q_pick], 2.0)

        lifted_position = p.getBasePositionAndOrientation(
            object_id
        )[0]

        if lifted_position[2] < object_position[2] + 0.06:
            raise RuntimeError("Object grasp failed.")

        print("5. Transporting object")
        execute_path(robot_id, transport_path, 7.0)

        print("6. Descending to place")
        execute_path(robot_id, [q_place, q_release], 2.0)

        print("7. Releasing object")
        control_gripper(robot_id, GRIPPER_OPEN)

        print("8. Retreating")
        execute_path(robot_id, [q_release, q_place], 2.0)

        print("9. Returning home")
        execute_path(robot_id, return_path, 4.0)

        step_simulation(1.0)

        final_position = np.array(
            p.getBasePositionAndOrientation(object_id)[0]
        )

        target_position = np.array([
            0.55, 0.25, object_position[2]
        ])

        placement_error = np.linalg.norm(
            target_position - final_position
        )

        resting_on_table = bool(
            p.getContactPoints(object_id, table_id)
        )

        success = (
            placement_error < 0.03
            and resting_on_table
        )

        print("\nFinal object position:", final_position)
        print(f"Placement error: {placement_error:.4f} m")
        print("Pick and place success:", success)

        input("Press Enter to exit...")

    finally:
        p.disconnect()


if __name__ == "__main__":
    main()
