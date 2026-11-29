
import time
import pybullet as p
import pybullet_data


physics_client = p.connect(p.GUI)

p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.setTimeStep(1.0 / 240.0)

p.resetDebugVisualizerCamera(
    cameraDistance=1.5,
    cameraYaw=50,
    cameraPitch=-35,
    cameraTargetPosition=[0, 0, 0.5]
)

p.loadURDF("plane.urdf")

robot_id = p.loadURDF(
    "franka_panda/panda.urdf",
    basePosition=[0, 0, 0],
    useFixedBase=True
)

joint_index = 0

# Define target positions in radians
target_positions = [0.8, -0.8, 0.0]

while p.isConnected():

    for target_position in target_positions:

        print(f"Moving joint to {target_position:.2f} radians")

        p.setJointMotorControl2(
            bodyUniqueId=robot_id,
            jointIndex=joint_index,
            controlMode=p.POSITION_CONTROL,
            targetPosition=target_position,
            force=87,
            maxVelocity=0.5
        )

        # Allow time for the joint to reach its target
        for _ in range(240 * 3):
            p.stepSimulation()
            time.sleep(1.0 / 240.0)

p.disconnect()

