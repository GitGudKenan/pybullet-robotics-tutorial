# Lesson 02 – Robot Modeling and Joint Control

## 1. Learning Objectives

After completing this lesson, students should be able to:

- Understand the structure and purpose of a URDF robot model.
- Load a robotic manipulator into PyBullet.
- Identify robot joints and links.
- Understand joint types, limits, and degrees of freedom.
- Control individual robot joints using position control.
- Control multiple joints simultaneously.
- Understand the difference between a robot configuration and a trajectory.

## 2. Introduction to Robot Modeling

A robot manipulator consists of rigid bodies connected through joints.

The rigid bodies are called **links**, while the mechanical connections between them are called **joints**.

The Franka Emika Panda is a seven-degree-of-freedom (7-DoF) robotic manipulator commonly used in robotics research and education.

In this lesson, the Panda robot will be used to introduce robot modeling and joint-level control.

## 3. Unified Robot Description Format (URDF)

URDF is an XML-based format used to describe the structure and physical properties of a robot.

A URDF model typically contains:

- Links and their geometry.
- Joint connections between links.
- Joint types and motion limits.
- Visual and collision geometries.
- Inertial properties, including mass and inertia.

PyBullet can load URDF files directly.

### 3.1 Loading the Panda Robot

```python
robot_id = p.loadURDF(
    "franka_panda/panda.urdf",
    basePosition=[0, 0, 0],
    useFixedBase=True
)
```

The `loadURDF()` function loads the robot model into the simulation.

The `basePosition` parameter defines the initial position of the robot base.

The `useFixedBase=True` parameter fixes the robot base in place, preventing the entire manipulator from moving due to gravity or other forces.

The returned `robot_id` identifies the loaded robot inside PyBullet.

## 4. Robot Structure: Links and Joints

A joint connects two links and defines their relative motion.

The Panda model contains 12 joint entries in PyBullet:

- 7 revolute joints for the robotic arm.
- 2 fixed joints in the arm and hand structure.
- 2 prismatic joints for the gripper fingers.
- 1 additional fixed joint for the grasp target.

Although the model contains 12 joint entries, the main robotic arm has seven independent degrees of freedom.

### 4.1 Joint Types

**Revolute joint**

Allows rotational motion around a specified axis.

Its position is measured in radians.

**Prismatic joint**

Allows linear translation along a specified axis.

Its position is measured in meters.

**Fixed joint**

Connects two links without allowing relative movement.

Fixed joints do not introduce an independent degree of freedom.

### 4.2 Inspecting Robot Joints

PyBullet provides functions for inspecting the robot structure.

```python
num_joints = p.getNumJoints(robot_id)

joint_info = p.getJointInfo(robot_id, joint_index)
```

`getNumJoints()` returns the number of joint entries in the loaded model.

`getJointInfo()` returns information such as:

- Joint index and name.
- Joint type.
- Lower and upper motion limits.
- Maximum force or torque.
- Maximum velocity.
- Associated link name.

Joint indices are used by PyBullet API functions to identify specific joints.

For the Panda arm, indices 0–6 correspond to the seven revolute joints.

## 5. Joint Position Control

A robot configuration describes the positions of all its independent joints.

For a seven-degree-of-freedom manipulator, the configuration can be represented as:

\[
\mathbf{q} =
[q_1,q_2,q_3,q_4,q_5,q_6,q_7]^T
\]

Each value represents the angular position of one arm joint.

PyBullet supports motor control through `setJointMotorControl2()`.

### 5.1 Controlling a Single Joint

```python
p.setJointMotorControl2(
    bodyUniqueId=robot_id,
    jointIndex=0,
    controlMode=p.POSITION_CONTROL,
    targetPosition=0.5,
    force=87
)
```

The command requests that the first joint reach a target position of 0.5 radians.

In position control, PyBullet's motor controller applies the required motor effort, subject to the specified force limit.

The command does not teleport the joint directly to its target.

### 5.2 Controlling Multiple Joints

For simultaneous control of multiple joints, PyBullet provides `setJointMotorControlArray()`.

```python
arm_joint_indices = [0, 1, 2, 3, 4, 5, 6]

target_positions = [
    0.0, -0.4, 0.0, -2.0, 0.0, 1.6, 0.8
]

p.setJointMotorControlArray(
    bodyUniqueId=robot_id,
    jointIndices=arm_joint_indices,
    controlMode=p.POSITION_CONTROL,
    targetPositions=target_positions,
    forces=[87, 87, 87, 87, 12, 12, 12]
)
```

Each target position corresponds to the joint with the same position in the `jointIndices` list.

This allows all seven arm joints to receive commands simultaneously.

## 6. Robot Configurations and Trajectories

A **robot configuration** defines the positions of all independent joints at a particular instant.

A **trajectory** describes how the robot moves from one configuration to another over time.

Simply changing the target configuration does not guarantee smooth motion.

To obtain smoother motion, intermediate joint positions can be calculated and sent to the motor controllers throughout the movement.

In the implementation, a cubic smoothstep function is used:

\[
s(u)=3u^2-2u^3
\]

where:

\[
u \in [0,1]
\]

The intermediate position of each joint is calculated as:

\[
q_i(u)=q_{i,0}+s(u)(q_{i,f}-q_{i,0})
\]

Here:

- \(q_{i,0}\) is the initial joint position.
- \(q_{i,f}\) is the target joint position.
- \(u\) is normalized time.
- \(s(u)\) controls the progression between the two configurations.

This provides zero velocity at the beginning and end of the interpolation.

A complete study of trajectory generation, including cubic polynomial interpolation and acceleration constraints, is covered in Lesson 04.

## 7. Running the Examples

Activate the Conda environment:

```bash
conda activate pybullet-tutorial
```

Navigate to the robot modeling directory:

```bash
cd 02_robot_model
```

Run the examples:

```bash
python load_panda.py
python inspect_joints.py
python move_joint.py
python move_arm.py
```

Each script demonstrates a different aspect of robot modeling and joint control.

## 8. Key Concepts

| Concept | Description |
|---|---|
| URDF | XML-based robot description format |
| Link | Rigid body of a robot |
| Joint | Connection between two links |
| Revolute joint | Rotational movement |
| Prismatic joint | Linear movement |
| Fixed joint | Connection without relative movement |
| DoF | Independent degrees of freedom |
| Joint configuration | Positions of the robot's joints |
| Position control | Motor control toward target positions |
| Trajectory | Robot configuration as a function of time |

## 9. Exercises

1. Inspect the Panda robot and identify its seven arm joints.
2. Change the target position of the first joint and observe the movement.
3. Define a different seven-joint configuration.
4. Compare direct target-position commands with interpolated joint motion.

## 10. References

- [Franka Emika](https://www.franka.de/)
- [Bullet Physics SDK](https://github.com/bulletphysics/bullet3)
- [PyBullet Quickstart Guide](https://github.com/bulletphysics/bullet3/blob/master/docs/pybullet_quickstart_guide/PyBulletQuickstartGuide.md)
