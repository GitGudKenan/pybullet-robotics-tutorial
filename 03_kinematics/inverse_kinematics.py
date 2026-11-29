import math
import pybullet as p
import pybullet_data


# Connect to the PyBullet graphical interface
physics_client = p.connect(p.GUI)

try:
    # Configure the simulation
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)

    # Load the environment and robot
    p.loadURDF("plane.urdf")

    robot_id = p.loadURDF(
        "franka_panda/panda.urdf",
        useFixedBase=True
    )

    # Define the robot joint indices
    arm_joint_indices = [0, 1, 2, 3, 4, 5, 6]
    finger_joint_indices = [9, 10]

    movable_joint_indices = (
        arm_joint_indices + finger_joint_indices
    )

    # Select the TCP reference frame (panda_grasptarget)
    end_effector_index = 11

    # Define a known robot configuration
    known_configuration = [
        0.0, -0.4, 0.0, -2.0,
        0.0, 1.6, 0.8
    ]

    # Set the known configuration
    for joint_index, position in zip(
        arm_joint_indices,
        known_configuration
    ):
        p.resetJointState(
            robot_id,
            joint_index,
            targetValue=position
        )

    # Calculate a reachable target pose using forward kinematics
    target_state = p.getLinkState(
        robot_id,
        end_effector_index,
        computeForwardKinematics=True
    )

    target_position = target_state[4]
    target_orientation = target_state[5]

    # Define a different initial robot configuration
    start_configuration = [
        0.0, -0.2, 0.0, -1.5,
        0.0, 1.2, 0.5
    ]

    # Set the initial configuration
    for joint_index, position in zip(
        arm_joint_indices,
        start_configuration
    ):
        p.resetJointState(
            robot_id,
            joint_index,
            targetValue=position
        )

    # Calculate inverse kinematics
    joint_positions = p.calculateInverseKinematics(
        robot_id,
        end_effector_index,
        targetPosition=target_position,
        targetOrientation=target_orientation,
        maxNumIterations=200,
        residualThreshold=1e-5
    )

    # Apply the calculated joint positions
    for joint_index, position in zip(
        movable_joint_indices,
        joint_positions
    ):
        p.resetJointState(
            robot_id,
            joint_index,
            targetValue=position
        )

    # Retrieve the resulting TCP pose
    actual_state = p.getLinkState(
        robot_id,
        end_effector_index,
        computeForwardKinematics=True
    )

    actual_position = actual_state[4]
    actual_orientation = actual_state[5]

    # Calculate the Euclidean position error
    position_error = math.dist(
        target_position,
        actual_position
    )

    # Calculate the angular distance between orientations
    # Normalize the quaternion dot product for numerical accuracy
    quaternion_dot = sum(
        target * actual
        for target, actual in zip(
            target_orientation,
            actual_orientation
        )
    )

    target_norm = math.sqrt(
        sum(value ** 2 for value in target_orientation)
    )

    actual_norm = math.sqrt(
        sum(value ** 2 for value in actual_orientation)
    )

    quaternion_dot = abs(
        quaternion_dot / (target_norm * actual_norm)
    )

    # Clamp the dot product to avoid numerical domain errors
    quaternion_dot = min(1.0, quaternion_dot)

    orientation_error = 2.0 * math.acos(quaternion_dot)

    # Display the target and actual TCP positions
    print("\n--- TCP Position ---")

    print("Target position:")
    print([round(value, 6) for value in target_position])

    print("\nActual position:")
    print([round(value, 6) for value in actual_position])

    # Display the target and actual TCP orientations
    print("\n--- TCP Orientation (Quaternion) ---")

    print("Target orientation:")
    print([round(value, 6) for value in target_orientation])

    print("\nActual orientation:")
    print([round(value, 6) for value in actual_orientation])

    # Display the pose errors
    print("\n--- Inverse Kinematics Errors ---")

    print(f"Position error: {position_error:.9f} m")
    print(f"Position error: {position_error * 1000:.6f} mm")

    print(f"Orientation error: {orientation_error:.9f} rad")

    print(
        f"Orientation error: "
        f"{math.degrees(orientation_error):.6f} degrees"
    )

    # Compare the reference and calculated arm configurations
    print("\n--- Joint Configuration Comparison ---")

    print(f"{'Joint':<10}{'Reference [rad]':>18}{'IK [rad]':>18}")
    print("-" * 46)

    for i, reference in enumerate(known_configuration):
        calculated = joint_positions[i]

        print(
            f"{i + 1:<10}"
            f"{reference:>18.6f}"
            f"{calculated:>18.6f}"
        )

    # Keep the simulation open
    input("\nPress Enter to close the simulation...")

except KeyboardInterrupt:
    print("\nSimulation interrupted by user.")

finally:
    if p.isConnected():
        p.disconnect()
