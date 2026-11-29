
import time

import pybullet as p
import pybullet_data


# Connect to the PyBullet graphical interface
physics_client = p.connect(p.GUI)

# Add the directory containing PyBullet example assets
p.setAdditionalSearchPath(pybullet_data.getDataPath())

# Configure the physics simulation
p.setGravity(0, 0, -9.81)
p.setTimeStep(1.0 / 240.0)

# Load a flat ground plane
plane_id = p.loadURDF("plane.urdf")

# Create the collision shape of a cube
cube_collision = p.createCollisionShape(
    shapeType=p.GEOM_BOX,
    halfExtents=[0.1, 0.1, 0.1]
)

# Create the visual appearance of the cube
cube_visual = p.createVisualShape(
    shapeType=p.GEOM_BOX,
    halfExtents=[0.1, 0.1, 0.1],
    rgbaColor=[0.2, 0.4, 0.8, 1.0]
)

# Create a dynamic cube above the ground
cube_id = p.createMultiBody(
    baseMass=1.0,
    baseCollisionShapeIndex=cube_collision,
    baseVisualShapeIndex=cube_visual,
    basePosition=[0, 0, 1]
)

# Run the simulation
while p.isConnected():
    p.stepSimulation()
    time.sleep(1.0 / 240.0)

# Disconnect from the physics server
p.disconnect()

