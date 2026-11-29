
import pybullet as p
import pybullet_data


# Connect to the PyBullet graphical interface
physics_client = p.connect(p.GUI)

# Configure the simulation environment
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

# Load the ground plane and Panda robot
p.loadURDF("plane.urdf")

robot_id = p.loadURDF(
    "franka_panda/panda.urdf",
    basePosition=[0, 0, 0],
    useFixedBase=True
)

# Get the total number of joints
num_joints = p.getNumJoints(robot_id)

print(f"\nTotal number of joints: {num_joints}\n")

# Map PyBullet joint types to readable names
joint_types = {
    p.JOINT_REVOLUTE: "REVOLUTE",
    p.JOINT_PRISMATIC: "PRISMATIC",
    p.JOINT_FIXED: "FIXED",
    p.JOINT_SPHERICAL: "SPHERICAL",
    p.JOINT_PLANAR: "PLANAR"
}

# Inspect every joint
for joint_index in range(num_joints):

    joint_info = p.getJointInfo(robot_id, joint_index)

    joint_name = joint_info[1].decode("utf-8")
    joint_type = joint_types.get(joint_info[2], "UNKNOWN")
    joint_lower_limit = joint_info[8]
    joint_upper_limit = joint_info[9]
    joint_max_force = joint_info[10]
    joint_max_velocity = joint_info[11]
    link_name = joint_info[12].decode("utf-8")

    print(f"Joint index: {joint_index}")
    print(f"  Joint name: {joint_name}")
    print(f"  Joint type: {joint_type}")
    print(f"  Link name: {link_name}")

    if joint_type != "FIXED":
        print(f"  Lower limit: {joint_lower_limit:.3f} rad")
        print(f"  Upper limit: {joint_upper_limit:.3f} rad")
        print(f"  Maximum force: {joint_max_force:.3f} N or Nm")
        print(f"  Maximum velocity: {joint_max_velocity:.3f} rad/s")

    print("-" * 50)

# Keep the simulation open until the user presses Enter
input("\nPress Enter to close the simulation...")

p.disconnect()

