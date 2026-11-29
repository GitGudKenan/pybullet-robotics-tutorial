
import time

import pybullet as p
import pybullet_data


# Connect to the PyBullet graphical interface
physics_client = p.connect(p.GUI)

# Configure the simulation environment
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.setTimeStep(1.0 / 240.0)

# Configure the camera
p.resetDebugVisualizerCamera(
    cameraDistance=1.5,
    cameraYaw=50,
    cameraPitch=-35,
    cameraTargetPosition=[0, 0, 0.5]
)

# Load the ground plane
plane_id = p.loadURDF("plane.urdf")

# Load the Franka Panda robot
robot_id = p.loadURDF(
    "franka_panda/panda.urdf",
    basePosition=[0, 0, 0],
    useFixedBase=True
)

print(f"Robot loaded successfully. Robot ID: {robot_id}")

# Run the simulation
while p.isConnected():
    p.stepSimulation()
    time.sleep(1.0 / 240.0)

p.disconnect()

