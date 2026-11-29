
import time
import pybullet as p
import pybullet_data


# Connect to the PyBullet graphical interface
physics_client = p.connect(p.GUI)

# Configure the simulation
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.setTimeStep(1.0 / 240.0)

p.resetDebugVisualizerCamera(
    cameraDistance=1.5,
    cameraYaw=50,
    cameraPitch=-35,
    cameraTargetPosition=[0, 0, 0.5]
)

# Load the environment and robot
p.loadURDF("plane.urdf")

robot_id = p.loadURDF(
    "franka_panda/panda.urdf",
    basePosition=[0, 0, 0],
    useFixedBase=True
)

# Select the seven arm joints
arm_joint_indices = [0, 1, 2, 3, 4, 5, 6]
arm_joint_forces = [87, 87, 87, 87, 12, 12, 12]

# Define target robot configurations in radians
target_configurations = [
    [0.0, -0.4, 0.0, -2.0, 0.0, 1.6, 0.8],
    [0.5, -0.3, 0.2, -1.8, 0.3, 1.5, -0.5],
    [-0.5, 0.2, -0.3, -2.2, -0.3, 1.8, 0.5],
    [0.0, -0.4, 0.0, -2.0, 0.0, 1.6, 0.8]
]

# Get the initial joint positions
current_positions = [
    p.getJointState(robot_id, joint_index)[0]
    for joint_index in arm_joint_indices
]

# Define movement duration and simulation frequency
movement_duration = 5.0
simulation_frequency = 240
num_steps = int(movement_duration * simulation_frequency)

try:
    while p.isConnected():

        for target_positions in target_configurations:

            print(f"Moving to configuration: {target_positions}")

            for step in range(num_steps):

                if not p.isConnected():
                    break

                # Normalize simulation time between 0 and 1
                u = step / num_steps

                # Smooth acceleration and deceleration
                s = 3 * u**2 - 2 * u**3

                # Calculate intermediate joint positions
                interpolated_positions = [
                    start + s * (target - start)
                    for start, target in zip(
                        current_positions,
                        target_positions
                    )
                ]

                # Command all seven joints
                p.setJointMotorControlArray(
                    bodyUniqueId=robot_id,
                    jointIndices=arm_joint_indices,
                    controlMode=p.POSITION_CONTROL,
                    targetPositions=interpolated_positions,
                    forces=arm_joint_forces
                )

                p.stepSimulation()
                time.sleep(1.0 / simulation_frequency)

            if not p.isConnected():
                break

            current_positions = target_positions.copy()

except KeyboardInterrupt:
    print("\nSimulation interrupted by user.")

finally:
    if p.isConnected():
        p.disconnect()

