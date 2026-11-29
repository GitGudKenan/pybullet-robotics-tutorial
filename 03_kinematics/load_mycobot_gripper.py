from pathlib import Path

import pybullet as p
import pybullet_data


def draw_coordinate_frame(robot_id, link_index, length=0.04):
    """Draw the URDF coordinate frame of a robot link."""

    dynamics = p.getDynamicsInfo(robot_id, link_index)

    frame_position, frame_orientation = p.invertTransform(
        dynamics[3],
        dynamics[4]
    )

    axes = [
        ([length, 0, 0], [1, 0, 0]),
        ([0, length, 0], [0, 1, 0]),
        ([0, 0, length], [0, 0, 1])
    ]

    for endpoint, color in axes:
        end_position, _ = p.multiplyTransforms(
            frame_position,
            frame_orientation,
            endpoint,
            [0, 0, 0, 1]
        )

        p.addUserDebugLine(
            lineFromXYZ=frame_position,
            lineToXYZ=end_position,
            lineColorRGB=color,
            lineWidth=3,
            parentObjectUniqueId=robot_id,
            parentLinkIndex=link_index
        )


project_root = Path(__file__).resolve().parent.parent

robot_path = (
    project_root
    / "assets"
    / "robots"
    / "mycobot_280_m5"
    / "mycobot_280m5_with_gripper_parallel.urdf"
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

    arm_joint_indices = [1, 2, 3, 4, 5, 6]

    link_indices = {}
    joint_indices = {}

    # Map URDF names to PyBullet indices
    for index in range(p.getNumJoints(robot_id)):
        info = p.getJointInfo(robot_id, index)

        joint_indices[info[1].decode()] = index
        link_indices[info[12].decode()] = index

    gripper_joint_names = [
        "gripper_controller",
        "gripper_left3_to_gripper_left1",
        "gripper_base_to_gripper_left2",
        "gripper_base_to_gripper_right3",
        "gripper_right3_to_gripper_right1",
        "gripper_base_to_gripper_right2"
    ]

    gripper_joint_indices = [
        joint_indices[name]
        for name in gripper_joint_names
    ]

    tcp_index = link_indices["tcp"]

    # Visualize the base and tool coordinate frames
    draw_coordinate_frame(robot_id, -1, length=0.05)
    draw_coordinate_frame(robot_id, tcp_index, length=0.03)

    tcp_state = p.getLinkState(
        robot_id,
        tcp_index,
        computeForwardKinematics=True
    )

    tcp_position = tcp_state[4]
    tcp_orientation = tcp_state[5]

    print("\n--- Robot Information ---")
    print("Robot: myCobot 280 M5 with parallel gripper")
    print("Number of joints:", p.getNumJoints(robot_id))
    print("Arm joints:", arm_joint_indices)
    print("Gripper joints:", gripper_joint_indices)
    print("TCP link index:", tcp_index)

    print("\n--- TCP Pose in World Frame ---")

    print("Position [m]:")
    print([round(value, 6) for value in tcp_position])

    print("\nOrientation [quaternion]:")
    print([round(value, 6) for value in tcp_orientation])

    input("\nPress Enter to close the simulation...")

except KeyboardInterrupt:
    print("\nSimulation interrupted by user.")

finally:
    if p.isConnected():
        p.disconnect()
