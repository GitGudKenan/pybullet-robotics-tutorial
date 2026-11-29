
import math
import pybullet as p
import pybullet_data


# Connect to the PyBullet graphical interface
physics_client = p.connect(p.GUI)

# Configure the simulation
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

# Load the environment and robot
p.loadURDF("plane.urdf")

robot_id = p.loadURDF(
    "franka_panda/panda.urdf",
    basePosition=[0, 0, 0],
    useFixedBase=True
)

# Define the seven arm joints
arm_joint_indices = [0, 1, 2, 3, 4, 5, 6]

# Define a robot configuration in radians
joint_positions = [0.0, -0.4, 0.0, -2.0, 0.0, 1.6, 0.8]

# Set the joint positions
for joint_index, position in zip(
    arm_joint_indices,
    joint_positions
):
    p.resetJointState(
        robot_id,
        joint_index,
        targetValue=position
    )

# Select the end-effector link
end_effector_index = 11

# Calculate forward kinematics
link_state = p.getLinkState(
    robot_id,
    end_effector_index,
    computeForwardKinematics=True
)

# Extract position and orientation
position = link_state[4]
orientation = link_state[5]

# Print end-effector position
print("\nEnd-effector position:")
print(f"X: {position[0]:.4f} m")
print(f"Y: {position[1]:.4f} m")
print(f"Z: {position[2]:.4f} m")

# Print quaternion orientation
print("\nEnd-effector orientation (quaternion):")
print(orientation)

# Convert quaternion to Euler angles
euler_orientation = p.getEulerFromQuaternion(orientation)

roll, pitch, yaw = euler_orientation

# Print Euler angles in degrees
print("\nEnd-effector orientation (Euler angles):")
print(f"Roll:  {math.degrees(roll):.2f} degrees")
print(f"Pitch: {math.degrees(pitch):.2f} degrees")
print(f"Yaw:   {math.degrees(yaw):.2f} degrees")

# Keep the simulation open until Enter is pressed
try:
    input("\nPress Enter to close the simulation...")

except KeyboardInterrupt:
    print("\nSimulation interrupted by user.")

finally:
    if p.isConnected():
        p.disconnect()

