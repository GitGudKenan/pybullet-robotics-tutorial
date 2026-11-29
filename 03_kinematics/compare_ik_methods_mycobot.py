import sys
import time
from pathlib import Path

import numpy as np
import pybullet as p
import pybullet_data


project_root = Path(__file__).resolve().parent.parent

robot_path = (
    project_root
    / "assets"
    / "robots"
    / "mycobot_280_m5"
    / "mycobot_280m5_with_gripper_parallel.urdf"
)

ARM_JOINTS = [1, 2, 3, 4, 5, 6]

REFERENCE_CONFIGURATION = [
    0.3, -0.5, 0.7, -0.4, 0.5, 0.2
]

INITIAL_CONFIGURATION = [
    0.2, -0.4, 0.6, -0.3, 0.4, 0.1
]

MAX_ITERATIONS = 1000
RESIDUAL_THRESHOLD = 1e-7

POSITION_TOLERANCE = 1e-4
ORIENTATION_TOLERANCE = np.deg2rad(0.1)


def set_arm_configuration(robot_id, configuration):
    """Set the arm joint positions directly."""

    for index, position in zip(ARM_JOINTS, configuration):
        p.resetJointState(robot_id, index, position)


def get_tcp_pose(robot_id, tcp_index):
    """Return the TCP pose in the world frame."""

    state = p.getLinkState(
        robot_id,
        tcp_index,
        computeForwardKinematics=True
    )

    return np.array(state[4]), np.array(state[5])


def orientation_error(target, actual):
    """Calculate the angular distance between two quaternions."""

    target = target / np.linalg.norm(target)
    actual = actual / np.linalg.norm(actual)

    dot_product = np.clip(
        abs(np.dot(target, actual)),
        0.0,
        1.0
    )

    return 2.0 * np.arccos(dot_product)


def check_joint_limits(robot_id, configuration):
    """Check whether all arm joint limits are satisfied."""

    for index, angle in zip(ARM_JOINTS, configuration):
        info = p.getJointInfo(robot_id, index)

        if not info[8] <= angle <= info[9]:
            return False

    return True


def run_experiment(
    robot_id,
    tcp_index,
    movable_joints,
    target_position,
    target_orientation,
    solver,
    damping
):
    """Evaluate one inverse kinematics configuration."""

    # Restore the same initial configuration for every test
    set_arm_configuration(
        robot_id,
        INITIAL_CONFIGURATION
    )

    arguments = {
        "targetPosition": target_position.tolist(),
        "targetOrientation": target_orientation.tolist(),
        "solver": solver,
        "maxNumIterations": MAX_ITERATIONS,
        "residualThreshold": RESIDUAL_THRESHOLD
    }

    if damping is not None:
        arguments["jointDamping"] = [
            damping
        ] * len(movable_joints)

    # Measure inverse kinematics computation time
    start_time = time.perf_counter()

    solution = p.calculateInverseKinematics(
        robot_id,
        tcp_index,
        **arguments
    )

    elapsed_time = time.perf_counter() - start_time

    if len(solution) != len(movable_joints):
        raise RuntimeError("Unexpected IK solution size.")

    # Extract the arm configuration from the IK result
    joint_solution = dict(zip(movable_joints, solution))

    arm_solution = [
        joint_solution[index]
        for index in ARM_JOINTS
    ]

    set_arm_configuration(robot_id, arm_solution)

    actual_position, actual_orientation = get_tcp_pose(
        robot_id,
        tcp_index
    )

    position_error = np.linalg.norm(
        target_position - actual_position
    )

    angular_error = orientation_error(
        target_orientation,
        actual_orientation
    )

    limits_satisfied = check_joint_limits(
        robot_id,
        arm_solution
    )

    converged = (
        position_error < POSITION_TOLERANCE
        and angular_error < ORIENTATION_TOLERANCE
        and limits_satisfied
    )

    return (
        position_error * 1000,
        np.degrees(angular_error),
        elapsed_time * 1000,
        limits_satisfied,
        converged
    )


p.connect(p.GUI)

try:
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)

    p.loadURDF("plane.urdf")

    robot_id = p.loadURDF(
        str(robot_path),
        basePosition=[0, 0, 0.03],
        useFixedBase=True
    )

    p.resetDebugVisualizerCamera(
        cameraDistance=0.65,
        cameraYaw=45,
        cameraPitch=-20,
        cameraTargetPosition=[0, 0, 0.22]
    )

    # Identify the TCP and movable joints
    movable_joints = []
    link_indices = {}

    for index in range(p.getNumJoints(robot_id)):
        info = p.getJointInfo(robot_id, index)

        link_indices[info[12].decode()] = index

        if info[2] in [p.JOINT_REVOLUTE, p.JOINT_PRISMATIC]:
            movable_joints.append(index)

    movable_joints.sort(
        key=lambda index: p.getJointInfo(robot_id, index)[3]
    )

    tcp_index = link_indices["tcp"]

    # Generate the same reachable target pose for all tests
    set_arm_configuration(
        robot_id,
        REFERENCE_CONFIGURATION
    )

    target_position, target_orientation = get_tcp_pose(
        robot_id,
        tcp_index
    )

    # Select the experiments
    if "--sdls" in sys.argv:
        experiments = [
            ("SDLS", p.IK_SDLS, None)
        ]
    else:
        experiments = [
            ("DLS", p.IK_DLS, None),
            ("DLS", p.IK_DLS, 0.5),
            ("DLS", p.IK_DLS, 0.1),
            ("DLS", p.IK_DLS, 0.01),
            ("DLS", p.IK_DLS, 0.001),
            ("DLS", p.IK_DLS, 0.0001)
        ]

    print("\n--- IK Method Comparison ---")

    print(
        f"{'Method':<8}"
        f"{'Damping':>12}"
        f"{'Error [mm]':>16}"
        f"{'Error [deg]':>16}"
        f"{'Time [ms]':>14}"
        f"{'Limits':>10}"
        f"{'Converged':>12}"
    )

    print("-" * 88)

    for method, solver, damping in experiments:

        result = run_experiment(
            robot_id,
            tcp_index,
            movable_joints,
            target_position,
            target_orientation,
            solver,
            damping
        )

        (
            position_error,
            angular_error,
            elapsed_time,
            limits_satisfied,
            converged
        ) = result

        damping_label = (
            "Default" if damping is None else str(damping)
        )

        print(
            f"{method:<8}"
            f"{damping_label:>12}"
            f"{position_error:>16.6f}"
            f"{angular_error:>16.6f}"
            f"{elapsed_time:>14.3f}"
            f"{str(limits_satisfied):>10}"
            f"{str(converged):>12}",
            flush=True
        )

    input("\nPress Enter to close the simulation...")

except KeyboardInterrupt:
    print("\nSimulation interrupted by user.")

finally:
    if p.isConnected():
        p.disconnect()
