# Lesson 06 – Robot Control

## Learning Objectives

- Understand the difference between kinematic motion and physical control.
- Use PyBullet's built-in position controller.
- Execute planned joint-space trajectories using joint motors.
- Control a robotic gripper.
- Perform physical pick-and-place manipulation.

## 1. Kinematic Motion vs. Physical Control

In the previous lessons, robot configurations were set directly using:

```python
p.resetJointState()
```

This function changes the joint state without physically executing the motion.

Physical robot control instead uses joint motors:

```python
p.setJointMotorControlArray()
```

The physics engine calculates the resulting motion while considering
gravity, inertia, actuator forces, friction, and contact.

## 2. Position Control

PyBullet provides a built-in position controller through:

```python
p.POSITION_CONTROL
```

The controller receives desired joint positions and applies motor efforts
to move the robot toward them.

Run the basic position control example:

```bash
python 06_robot_control/position_control.py
```

The script moves the Panda robot from its initial configuration to a
desired joint configuration and calculates the final positioning error.

## 3. Physical Pick-and-Place

The second example combines motion planning with physical robot control.

RRT-Connect generates collision-checked joint-space paths, while cubic
time scaling converts the paths into position references for the motors.

The robot performs the following operations:

1. Move toward the object.
2. Descend to the grasp position.
3. Close the gripper.
4. Lift the object.
5. Transport the object around the industrial obstacle.
6. Lower and release the object.
7. Retreat and return home.

Run the simulation:

```bash
python 06_robot_control/pick_and_place.py
```

The object is manipulated through physical contact and friction rather
than an artificial attachment to the gripper.

## 4. Relevant PyBullet Functions

| Function | Purpose |
|---|---|
| `setJointMotorControlArray()` | Control multiple joint motors |
| `getJointStates()` | Read joint positions and velocities |
| `stepSimulation()` | Advance the physics simulation |
| `changeDynamics()` | Configure physical contact properties |
| `getContactPoints()` | Retrieve physical contact information |
| `getBasePositionAndOrientation()` | Read the object pose |

## 5. Simulation Limitations

The motion planner checks robot configurations and paths against the
environment. However, this example does not explicitly include the
carried object's geometry in transport planning.

The final project introduces carried-object collision checking and
a custom torque-based controller.

## Key Takeaways

- Motion planning determines where the robot should move.
- Trajectory generation determines how the motion evolves over time.
- Robot control determines how the actuators execute the motion.
- Physical manipulation depends on contact, friction, and motor forces.

## Next Lesson

[Lesson 07 – Final Project](../07_final_project/lesson.md)
