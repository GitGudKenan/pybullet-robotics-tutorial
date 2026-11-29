import time
from pathlib import Path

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
GRIPPER_JOINTS = [8, 9, 10, 11, 12, 13]

# Mimic multipliers defined in the original URDF
GRIPPER_MULTIPLIERS = [1, -1, 1, -1, 1, -1]

GRIPPER_OPEN = 0.15
GRIPPER_CLOSED = -0.50

TIME_STEP = 1.0 / 240.0


def set_gripper_position(robot_id, angle):
    """Command all gripper joints using a single angle."""

    if not GRIPPER_CLOSED <= angle <= GRIPPER_OPEN:
        raise ValueError("Gripper angle is outside the joint limits.")

    target_positions = [
        multiplier * angle
        for multiplier in GRIPPER_MULTIPLIERS
    ]

    p.setJointMotorControlArray(
        robot_id,
        jointIndices=GRIPPER_JOINTS,
        controlMode=p.POSITION_CONTROL,
        targetPositions=target_positions,
        forces=[2.0] * len(GRIPPER_JOINTS)
    )


def open_gripper(robot_id):
    set_gripper_position(robot_id, GRIPPER_OPEN)


def close_gripper(robot_id):
    set_gripper_position(robot_id, GRIPPER_CLOSED)


def simulate(duration):
    """Advance the simulation for a specified duration."""

    steps = int(duration / TIME_STEP)

    for _ in range(steps):
        p.stepSimulation()
        time.sleep(TIME_STEP)


p.connect(p.GUI)

try:
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    p.setTimeStep(TIME_STEP)

    p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)

    p.loadURDF("plane.urdf")

    robot_id = p.loadURDF(
        str(robot_path),
        basePosition=[0, 0, 0.03],
        useFixedBase=True
    )

    p.resetDebugVisualizerCamera(
        cameraDistance=0.65,
        cameraYaw=45,
        cameraPitch=-15,
        cameraTargetPosition=[0, 0, 0.25]
    )

    # Hold the arm in its initial configuration
    p.setJointMotorControlArray(
        robot_id,
        jointIndices=ARM_JOINTS,
        controlMode=p.POSITION_CONTROL,
        targetPositions=[0.0] * 6,
        forces=[10.0] * 6
    )

    # Execute an open-close-open sequence
    print("Opening gripper...")
    open_gripper(robot_id)
    simulate(3.0)

    print("Closing gripper...")
    close_gripper(robot_id)
    simulate(3.0)

    print("Opening gripper...")
    open_gripper(robot_id)
    simulate(3.0)

    print("\nGripper movement completed.")

    input("\nPress Enter to close the simulation...")

except KeyboardInterrupt:
    print("\nSimulation interrupted by user.")

finally:
    if p.isConnected():
        p.disconnect()
