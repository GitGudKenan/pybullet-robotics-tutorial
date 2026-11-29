from pathlib import Path

import pybullet as p
import pybullet_data


# Resolve the robot model path relative to this script
project_root = Path(__file__).resolve().parent.parent

robot_path = (
    project_root
    / "assets"
    / "robots"
    / "mycobot_280_m5"
    / "mycobot_280_m5.urdf"
)

p.connect(p.GUI)

try:
    # Configure the simulation environment
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)

    p.loadURDF("plane.urdf")

    # Offset the robot vertically to align its base with the ground
    robot_id = p.loadURDF(
        str(robot_path),
        basePosition=[0, 0, 0.03],
        useFixedBase=True
    )

    # Adjust the camera for the smaller robot
    p.resetDebugVisualizerCamera(
        cameraDistance=0.65,
        cameraYaw=45,
        cameraPitch=-25,
        cameraTargetPosition=[0, 0, 0.2]
    )

    num_joints = p.getNumJoints(robot_id)

    print("\n--- Robot Information ---")
    print("Robot: myCobot 280 M5")
    print(f"Number of joints: {num_joints}")

    movable_joint_indices = []

    # Inspect the kinematic structure of the robot
    for joint_index in range(num_joints):
        info = p.getJointInfo(robot_id, joint_index)

        joint_name = info[1].decode()
        joint_type = info[2]
        link_name = info[12].decode()
        joint_axis = info[13]

        print(f"\n--- Joint {joint_index} ---")
        print(f"Joint name: {joint_name}")
        print(f"Child link: {link_name}")

        if joint_type == p.JOINT_REVOLUTE:
            movable_joint_indices.append(joint_index)

            print("Joint type: REVOLUTE")
            print(f"Joint axis: {joint_axis}")
            print(f"Lower limit: {info[8]:.4f} rad")
            print(f"Upper limit: {info[9]:.4f} rad")

        elif joint_type == p.JOINT_FIXED:
            print("Joint type: FIXED")

        else:
            print(f"Joint type ID: {joint_type}")

    print("\n--- Kinematic Summary ---")
    print(f"Revolute joint indices: {movable_joint_indices}")
    print(f"Number of revolute joints: {len(movable_joint_indices)}")

    input("\nPress Enter to close the simulation...")

except KeyboardInterrupt:
    print("\nSimulation interrupted by user.")

finally:
    if p.isConnected():
        p.disconnect()
