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


def get_transformation_matrix(position, orientation):
    """Construct a homogeneous transformation matrix."""

    rotation = np.array(
        p.getMatrixFromQuaternion(orientation)
    ).reshape(3, 3)

    transformation = np.eye(4)

    transformation[:3, :3] = rotation
    transformation[:3, 3] = position

    return transformation


def forward_kinematics(robot_id, tcp_index, joint_positions):
    """Calculate the TCP pose relative to the robot base."""

    # Set the arm joint positions directly
    for index, position in zip(ARM_JOINTS, joint_positions):
        p.resetJointState(robot_id, index, position)

    # Obtain the TCP pose in the world frame
    tcp_state = p.getLinkState(
        robot_id,
        tcp_index,
        computeForwardKinematics=True
    )

    world_to_tcp = get_transformation_matrix(
        tcp_state[4],
        tcp_state[5]
    )

    # Obtain the base inertial frame pose
    base_position, base_orientation = (
        p.getBasePositionAndOrientation(robot_id)
    )

    world_to_inertial = get_transformation_matrix(
        base_position,
        base_orientation
    )

    # Obtain the local inertial transformation
    dynamics = p.getDynamicsInfo(robot_id, -1)

    base_to_inertial = get_transformation_matrix(
        dynamics[3],
        dynamics[4]
    )

    # Recover the robot base frame
    world_to_base = (
        world_to_inertial
        @ np.linalg.inv(base_to_inertial)
    )

    # Express the TCP pose relative to the robot base
    base_to_tcp = (
        np.linalg.inv(world_to_base)
        @ world_to_tcp
    )

    return base_to_tcp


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

    # Find the TCP link index
    link_indices = {
        p.getJointInfo(robot_id, index)[12].decode(): index
        for index in range(p.getNumJoints(robot_id))
    }

    tcp_index = link_indices["tcp"]

    configurations = [
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.3, -0.5, 0.7, -0.4, 0.5, 0.2]
    ]

    np.set_printoptions(precision=6, suppress=True)

    # Evaluate forward kinematics for each configuration
    for number, joint_positions in enumerate(configurations, 1):

        transformation = forward_kinematics(
            robot_id,
            tcp_index,
            joint_positions
        )

        print(f"\n--- Configuration {number} ---")

        print("Joint positions [rad]:")
        print(np.array(joint_positions))

        print("\nTCP transformation matrix:")
        print(transformation)

        print("\nTCP position relative to base [m]:")
        print(transformation[:3, 3])

        print("\nTCP rotation matrix:")
        print(transformation[:3, :3])

        time.sleep(3)

    input("\nPress Enter to close the simulation...")

except KeyboardInterrupt:
    print("\nSimulation interrupted by user.")

finally:
    if p.isConnected():
        p.disconnect()
