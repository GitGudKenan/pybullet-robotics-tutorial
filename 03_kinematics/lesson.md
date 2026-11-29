# Lesson 03 — Robot Kinematics

## 1. Learning Objectives

By the end of this lesson, you should be able to:

- Understand forward and inverse kinematics.
- Represent robot poses using transformation matrices and quaternions.
- Distinguish between world, base, flange, and tool coordinate frames.
- Calculate forward and inverse kinematics using PyBullet.
- Import an external robot model.
- Control a robotic gripper with dependent joints.
- Understand kinematic redundancy and singularities.
- Evaluate inverse kinematics accuracy and numerical damping.

## 2. Introduction

Robot kinematics describes the motion of a robot without considering
the forces and torques responsible for that motion.

Two fundamental problems are studied in robot kinematics:

- Forward kinematics (FK): determining the end-effector pose from
  known joint positions.
- Inverse kinematics (IK): determining joint positions that achieve
  a desired end-effector pose.

This lesson uses two robotic manipulators:

- Franka Emika Panda — a seven-degree-of-freedom manipulator.
- Elephant Robotics myCobot 280 M5 — a six-degree-of-freedom manipulator.

## 3. Coordinate Frames

A robot pose must always be expressed relative to a reference frame.

The main coordinate frames used in this tutorial are:

- World frame: the global simulation coordinate system.
- Base frame: the coordinate system attached to the robot base.
- Flange frame: the coordinate system at the mechanical wrist.
- Tool Center Point (TCP): the coordinate system representing
  the operational point of the tool.

A rigid-body transformation is represented by a homogeneous
transformation matrix:

$$
{}^A T_B =
\begin{bmatrix}
R &amp; p \\
0 &amp; 1
\end{bmatrix}
$$

where R is a 3 × 3 rotation matrix and p is a three-dimensional
position vector.

The TCP pose relative to the robot base can be calculated as:

$$
{}^B T_{TCP} =
({}^W T_B)^{-1} {}^W T_{TCP}
$$

## 4. Forward Kinematics

Forward kinematics determines the position and orientation of
the TCP from a known joint configuration.

$$
T = f(q)
$$

For an n-joint manipulator, the joint configuration is:

$$
q = [q_1, q_2, \ldots, q_n]^T
$$

In PyBullet, joint positions can be assigned directly using
`resetJointState()`.

The corresponding link pose is obtained using `getLinkState()`.

The world link frame position and orientation are returned
at indices 4 and 5, respectively. These should not be confused
with the center-of-mass pose.

PyBullet represents orientations using quaternions in
the following order:

$$
Q = [x, y, z, w]
$$

Rotation matrices can be obtained using
`getMatrixFromQuaternion()`.

### Examples

Run the Panda forward kinematics example:

```bash
python 03_kinematics/forward_kinematics.py
```

Run the myCobot forward kinematics example:

```bash
python 03_kinematics/forward_kinematics_mycobot.py
```

The myCobot example evaluates two joint configurations and
expresses the TCP transformation relative to the robot base.

## 5. Inverse Kinematics

Inverse kinematics determines a joint configuration that achieves
a desired TCP position and orientation.

$$
q_d = f^{-1}(T_d)
$$

The inverse kinematics problem may have:

- No solution.
- A unique solution.
- Multiple discrete solutions.
- Infinitely many solutions in redundant configurations.

Numerical inverse kinematics algorithms generally require an
initial joint configuration and iteratively approach a solution.

PyBullet provides the `calculateInverseKinematics()` function
for solving this problem.

### Validation

A reachable target pose is generated using forward kinematics.
The robot is then moved to a different initial configuration,
and the IK solver attempts to recover the target pose.

Position error is calculated as:

$$
e_p = \|p_d - p_a\|_2
$$

Orientation error is calculated using normalized quaternions:

$$
e_R = 2\arccos(|Q_d^T Q_a|)
$$

The absolute value accounts for the fact that opposite
unit quaternions represent the same rotation.

The calculated joint positions must also be checked against
the robot joint limits.

### Examples

```bash
python 03_kinematics/inverse_kinematics.py
```

```bash
python 03_kinematics/inverse_kinematics_mycobot.py
```

## 6. External Robot Model Integration

Unlike the Panda model included with PyBullet, the myCobot model
is imported from an external URDF repository.

The original model was adapted for standalone PyBullet usage by:

- Replacing ROS package paths with relative mesh paths.
- Converting incompatible DAE meshes to OBJ.
- Correcting the base mesh orientation.
- Adding a nominal TCP link to the gripper model.

Additional model information is available in:

[myCobot model documentation](../assets/robots/mycobot_280_m5/README.md)

Run the model inspection examples:

```bash
python 03_kinematics/load_mycobot.py
```

```bash
python 03_kinematics/load_mycobot_gripper.py
```

## 7. Gripper Kinematics

The Panda gripper uses two prismatic joints.

The myCobot parallel gripper uses six revolute joints connected
through a mechanical linkage.

One joint acts as the controller, while the remaining five
joints follow mimic relationships.

The dependent joint positions are defined as:

$$
q_i = k_i q_g + b_i
$$

where:

- q_g is the controller joint position.
- k_i is the mimic multiplier.
- b_i is the mimic offset.

The tutorial implements these relationships programmatically
using position-controlled joint motors.

This provides coordinated movement but does not reproduce
the physical mechanical coupling between the joints.

Run the gripper example:

```bash
python 03_kinematics/move_mycobot_gripper.py
```

## 8. Geometric Jacobian

The geometric Jacobian relates joint velocities to the
linear and angular velocities of the TCP.

$$
\begin{bmatrix}
v \\
\omega
\end{bmatrix}
=
J(q)\dot{q}
$$

For the Panda manipulator:

$$
J_{\mathrm{Panda}} \in \mathbb{R}^{6 \times 7}
$$

For the myCobot manipulator:

$$
J_{\mathrm{myCobot}} \in \mathbb{R}^{6 \times 6}
$$

The Jacobian is fundamental to differential kinematics,
numerical inverse kinematics, Cartesian velocity control,
and singularity analysis.

## 9. Kinematic Redundancy and Singularities

A manipulator is kinematically redundant when it has more
independent degrees of freedom than required by the task.

For a full six-dimensional spatial pose task:

- Panda has one redundant degree of freedom at full-rank
  configurations.
- myCobot is non-redundant at full-rank configurations.

Redundancy can be used to optimize secondary objectives,
such as obstacle avoidance, joint limit avoidance, or
manipulability.

A kinematic singularity occurs when the Jacobian loses rank.

Near singularities, certain TCP motions may require large
joint velocities, and numerical inverse kinematics may
become poorly conditioned.

## 10. Damped Least Squares

Damped Least Squares (DLS) regularizes the numerical
inverse kinematics problem.

A standard DLS formulation is:

$$
\Delta q =
J^T(JJ^T + \lambda^2 I)^{-1}e
$$

where:

- J is the Jacobian.
- e is the task-space pose error.
- lambda is the damping coefficient.
- I is the identity matrix.

Larger damping generally improves numerical stability but
may slow convergence.

Smaller damping can improve local convergence but increases
sensitivity near singular configurations.

PyBullet exposes numerical regularization through the
`jointDamping` parameter. This parameter should not be
confused with physical joint damping.

## 11. Inverse Kinematics Experiments

The following results were obtained for a reachable myCobot
target pose using identical initial joint configurations.

| Joint damping | Position error (mm) | Orientation error (deg) |
|---------------|---------------------|-------------------------|
| 0.5           | 1.193034            | 0.008917                |
| 0.1           | 0.004365            | 0.000036                |
| 0.01          | 0.000080            | 0.000010                |
| 0.001         | 0.000037            | 0.000007                |
| 0.0001        | 0.000000            | 0.000005                |

All calculated arm configurations satisfied the joint limits.

The value 0.01 was selected for the tutorial example because
it achieved excellent numerical accuracy while retaining
nonzero regularization.

These results apply to the tested configuration and do not
establish optimal damping for the entire robot workspace.

A reported zero error represents the displayed numerical
precision, not necessarily an exact mathematical solution.

Run the comparison:

```bash
python 03_kinematics/compare_ik_methods_mycobot.py
```

The optional SDLS experiment caused a segmentation fault
with PyBullet 3.2.7 and the tested robot model. Therefore,
SDLS is not recommended for this example.

## 12. Simulation Limitations

The examples focus primarily on robot kinematics.

The myCobot inertial parameters have not been physically
validated, and the custom TCP is a geometric approximation.

The IK examples evaluate numerical pose accuracy rather than
the positioning accuracy of a real physical robot.

A valid inverse kinematics solution does not necessarily
provide a collision-free configuration or trajectory.

## 13. Key Takeaways

- Forward kinematics maps joint configurations to TCP poses.
- Inverse kinematics maps desired TCP poses to joint configurations.
- Coordinate frames must be handled consistently.
- Gripper mechanisms may contain dependent joints.
- Kinematic redundancy depends on the task and Jacobian rank.
- Numerical damping influences IK convergence and stability.
- Every IK solution should be validated before use.
- Kinematics alone does not guarantee collision-free motion.

The next lesson introduces trajectory planning, where robot
motion is described as a continuous function of time.
