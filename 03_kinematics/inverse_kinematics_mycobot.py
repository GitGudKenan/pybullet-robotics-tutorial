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


def set_arm_configuration(robot_id, joint_positions):
    """Set the arm joint positions directly."""

    for index, position in zip(ARM_JOINTS, joint_positions):
        p.resetJointState(robot_id, index, position)


def get_tcp_pose(robot_id, tcp_index):
    """Return the TCP position and orientation in the world frame."""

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
    link_indices = {}
    movable_joints = []

    for index in range(p.getNumJoints(robot_id)):
        info = p.getJointInfo(robot_id, index)

        link_indices[info[12].decode()] = index

        if info[2] in [p.JOINT_REVOLUTE, p.JOINT_PRISMATIC]:
            movable_joints.append(index)

    movable_joints.sort(
        key=lambda index: p.getJointInfo(robot_id, index)[3]
    )

    tcp_index = link_indices["tcp"]

    # Generate a reachable target pose
    reference_configuration = [
        0.3, -0.5, 0.7, -0.4, 0.5, 0.2
    ]

    set_arm_configuration(robot_id, reference_configuration)

    target_position, target_orientation = get_tcp_pose(
        robot_id,
        tcp_index
    )

    # Draw the target position
    p.addUserDebugPoints(
        pointPositions=[target_position.tolist()],
        pointColorsRGB=[[1, 0, 0]],
        pointSize=8
    )

    time.sleep(2)

    # Move the arm to a different initial configuration
    initial_configuration = [
        0.2, -0.4, 0.6, -0.3, 0.4, 0.1
    ]

    set_arm_configuration(robot_id, initial_configuration)

    time.sleep(2)

    # Solve inverse kinematics
    solution = p.calculateInverseKinematics(
        robot_id,
        tcp_index,
        targetPosition=target_position.tolist(),
        targetOrientation=target_orientation.tolist(),
        maxNumIterations=1000,
        residualThreshold=1e-7
    )

    # Map the IK solution to the movable joint indices
    if len(solution) != len(movable_joints):
        raise RuntimeError("Unexpected IK solution size.")

    joint_solution = dict(zip(movable_joints, solution))

    # Extract only the arm joint positions
    arm_solution = [
        joint_solution[index]
        for index in ARM_JOINTS
    ]

    # Apply the calculated configuration
    set_arm_configuration(robot_id, arm_solution)

    # Evaluate the resulting TCP pose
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

    np.set_printoptions(precision=6, suppress=True)

    print("\n--- Inverse Kinematics ---")

    print("\nTarget position [m]:")
    print(target_position)

    print("\nActual position [m]:")
    print(actual_position)

    print("\nTarget orientation [quaternion]:")
    print(target_orientation)

    print("\nActual orientation [quaternion]:")
    print(actual_orientation)

    print("\n--- Pose Errors ---")

    print(f"Position error: {position_error:.9f} m")
    print(f"Position error: {position_error * 1000:.6f} mm")

    print(f"Orientation error: {angular_error:.9f} rad")
    print(f"Orientation error: {np.degrees(angular_error):.6f} deg")

    print("\n--- Joint Configuration Comparison ---")
    print(f"{'Joint':<8}{'Reference [rad]':>20}{'IK [rad]':>20}")

    for index, (reference, calculated) in enumerate(
        zip(reference_configuration, arm_solution), 1
    ):
        print(
            f"{index:<8}"
            f"{reference:>20.6f}"
            f"{calculated:>20.6f}"
        )

    # Check whether the calculated arm angles respect joint limits
    limits_satisfied = True

    for index, angle in zip(ARM_JOINTS, arm_solution):
        info = p.getJointInfo(robot_id, index)

        lower_limit = info[8]
        upper_limit = info[9]

        if not lower_limit <= angle <= upper_limit:
            limits_satisfied = False

    print("\n--- Joint Limit Validation ---")
    print("Joint limits satisfied:", limits_satisfied)

    input("\nPress Enter to close the simulation...")

except KeyboardInterrupt:
    print("\nSimulation interrupted by user.")

finally:
    if p.isConnected():
        p.disconnect()
