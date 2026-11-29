import time

import numpy as np
import pybullet as p
import pybullet_data


TIME_STEP = 1 / 240
ARM_JOINTS = list(range(7))

p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.setTimeStep(TIME_STEP)

p.loadURDF("plane.urdf")

robot_id = p.loadURDF(
    "franka_panda/panda.urdf",
    useFixedBase=True
)

p.resetDebugVisualizerCamera(
    1.5, 45, -30, [0, 0, 0.5]
)

# Initial joint configuration
q_home = np.array([
    0.0, -0.785, 0.0, -2.356,
    0.0, 1.571, 0.785
])

# Desired joint configuration
q_target = np.array([
    0.8, -0.3, 0.2, -1.8,
    0.0, 1.5, 0.785
])

# Initialize the robot configuration
for joint, position in zip(ARM_JOINTS, q_home):
    p.resetJointState(robot_id, joint, position)

# Read maximum joint forces from the URDF
max_forces = [
    p.getJointInfo(robot_id, joint)[10]
    for joint in ARM_JOINTS
]

# Configure position-controlled joint motors
p.setJointMotorControlArray(
    bodyUniqueId=robot_id,
    jointIndices=ARM_JOINTS,
    controlMode=p.POSITION_CONTROL,
    targetPositions=q_target.tolist(),
    forces=max_forces
)

# Run the physics simulation
try:
    for _ in range(int(5 / TIME_STEP)):
        p.stepSimulation()
        time.sleep(TIME_STEP)

    # Read actual joint positions
    states = p.getJointStates(robot_id, ARM_JOINTS)

    q_actual = np.array([
        state[0] for state in states
    ])

    error = q_target - q_actual

    np.set_printoptions(precision=4, suppress=True)

    print("Desired positions:", q_target)
    print("Actual positions: ", q_actual)
    print("Position errors:  ", error)
    print("Error norm:", np.linalg.norm(error), "rad")

    input("Press Enter to exit...")

finally:
    p.disconnect()
