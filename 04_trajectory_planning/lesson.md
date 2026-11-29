# Lesson 04 — Trajectory Planning

## 1. Learning Objectives

By the end of this lesson, you should be able to:

- Distinguish between paths and trajectories.
- Understand joint-space and Cartesian-space trajectory planning.
- Generate linear, cubic, and quintic joint-space trajectories.
- Calculate joint position, velocity, and acceleration profiles.
- Generate straight-line Cartesian trajectories using inverse kinematics.
- Evaluate and compare different interpolation methods.
- Visualize planned robot motion and numerical trajectory errors.

## 2. Introduction

Robot kinematics establishes the relationship between joint
configurations and end-effector poses.

However, knowing the initial and final configurations is not
sufficient to describe robot motion.

Trajectory planning determines how the robot moves between
configurations over time.

A path describes the geometric shape of the motion, while a
trajectory additionally defines its time dependence.

For an n-joint manipulator, the joint trajectory is represented as:

$$
\mathbf{q}(t) =
\begin{bmatrix}
q_1(t) \\
q_2(t) \\
\vdots \\
q_n(t)
\end{bmatrix}
$$

The corresponding derivatives are:

| Quantity | Symbol | Unit |
|---|---|---|
| Joint position | $q(t)$ | rad |
| Joint velocity | $\dot{q}(t)$ | rad/s |
| Joint acceleration | $\ddot{q}(t)$ | rad/s² |
| Joint jerk | $\dddot{q}(t)$ | rad/s³ |

These units apply to revolute joints. Prismatic joints use
linear displacement units.

Trajectory planning determines the desired motion, while robot
control determines the forces or torques required to execute it.

## 3. Joint-Space and Cartesian-Space Planning

### Joint-Space Planning

Joint-space planning directly defines the motion of individual
robot joints.

Given an initial configuration and a final configuration,
interpolation generates intermediate joint positions.

The resulting TCP path is generally nonlinear in Cartesian space.

### Cartesian-Space Planning

Cartesian-space planning directly defines the desired position
and orientation of the TCP.

Inverse kinematics is then used to calculate the corresponding
joint configurations.

Cartesian planning is particularly useful for:

- Pick-and-place operations.
- Welding.
- Painting.
- Assembly.
- Straight-line approach and retreat movements.

## 4. Linear Joint-Space Interpolation

Linear interpolation is the simplest method of generating
a trajectory between two joint configurations.

Let:

- $\mathbf{q}_0$ be the initial configuration.
- $\mathbf{q}_f$ be the final configuration.
- $T$ be the total motion duration.

The normalized time is defined as:

$$
s = \frac{t}{T}, \qquad 0 \leq t \leq T
$$

The joint position is:

$$
\mathbf{q}(t) =
\mathbf{q}_0 +
s(\mathbf{q}_f-\mathbf{q}_0)
$$

Differentiating with respect to time gives:

$$
\dot{\mathbf{q}}(t) =
\frac{\mathbf{q}_f-\mathbf{q}_0}{T}
$$

The acceleration inside the motion interval is:

$$
\ddot{\mathbf{q}}(t)=0
$$

Linear interpolation produces constant joint velocities.

Its main limitation is the discontinuous velocity at the
beginning and end of motion when transitioning from and to rest.

These discontinuities correspond to idealized impulsive
accelerations that cannot be achieved by a physical robot.

### Implementation

Run:

```bash
python 04_trajectory_planning/joint_space_interpolation.py
```

The example generates a four-second trajectory for all seven
arm joints of the Franka Emika Panda.

### Results

![Linear trajectory](../assets/plots/linear_trajectory.png)

The results show:

- Linear joint position profiles.
- Constant joint velocities.
- Zero acceleration within the motion interval.

The acceleration impulses at the motion boundaries are not
represented in the plot.

## 5. Cubic Polynomial Interpolation

Cubic interpolation uses a third-order polynomial:

$$
q(t)=a_0+a_1t+a_2t^2+a_3t^3
$$

Four coefficients allow four boundary conditions to be imposed.

For motion starting and ending at rest:

$$
q(0)=q_0
$$

$$
q(T)=q_f
$$

$$
\dot{q}(0)=\dot{q}(T)=0
$$

Solving the boundary conditions gives:

$$
a_0=q_0
$$

$$
a_1=0
$$

$$
a_2=\frac{3(q_f-q_0)}{T^2}
$$

$$
a_3=-\frac{2(q_f-q_0)}{T^3}
$$

Using normalized time, the resulting trajectory is:

$$
q(t)=q_0+(q_f-q_0)(3s^2-2s^3)
$$

The velocity is:

$$
\dot{q}(t)=
\frac{q_f-q_0}{T}(6s-6s^2)
$$

The acceleration is:

$$
\ddot{q}(t)=
\frac{q_f-q_0}{T^2}(6-12s)
$$

The same equations can be applied independently to every
joint of a robotic manipulator.

Cubic interpolation provides continuous position and velocity
when transitioning between rest and motion.

However, acceleration is generally nonzero at the motion
boundaries.

### Implementation

Run:

```bash
python 04_trajectory_planning/cubic_trajectory.py
```

### Results

![Cubic trajectory](../assets/plots/cubic_trajectory.png)

The velocity profiles start and end at zero, while the
acceleration profiles change linearly over time.

Compared with linear interpolation, cubic interpolation
provides smoother transitions between rest and motion.

## 6. Quintic Polynomial Interpolation

Quintic interpolation uses a fifth-order polynomial:

$$
q(t)=a_0+a_1t+a_2t^2+a_3t^3+a_4t^4+a_5t^5
$$

Six coefficients allow six boundary conditions to be imposed.

The initial and final positions are:

$$
q(0)=q_0,\qquad q(T)=q_f
$$

The boundary velocities are:

$$
\dot{q}(0)=\dot{q}(T)=0
$$

The boundary accelerations are:

$$
\ddot{q}(0)=\ddot{q}(T)=0
$$

Solving these conditions gives:

$$
a_0=q_0,\qquad a_1=a_2=0
$$

$$
a_3=\frac{10(q_f-q_0)}{T^3}
$$

$$
a_4=-\frac{15(q_f-q_0)}{T^4}
$$

$$
a_5=\frac{6(q_f-q_0)}{T^5}
$$

The normalized position profile is:

$$
q(t)=q_0+(q_f-q_0)(10s^3-15s^4+6s^5)
$$

The velocity is:

$$
\dot{q}(t)=
\frac{q_f-q_0}{T}
(30s^2-60s^3+30s^4)
$$

The acceleration is:

$$
\ddot{q}(t)=
\frac{q_f-q_0}{T^2}
(60s-180s^2+120s^3)
$$

Quintic interpolation provides continuous position, velocity,
and acceleration when transitioning between rest and motion.

This makes it suitable for robotic applications that require
smooth motion.

However, quintic interpolation does not necessarily minimize
peak velocity, acceleration, or jerk.

### Implementation

Run:

```bash
python 04_trajectory_planning/quintic_trajectory.py
```

### Results

![Quintic trajectory](../assets/plots/quintic_trajectory.png)

Both velocity and acceleration begin and end at zero.

The acceleration changes continuously throughout the motion.

## 7. Comparison of Joint-Space Trajectories

All three methods are evaluated using identical initial
and final joint configurations:

$$
\mathbf{q}_0 =
[0,-0.4,0,-2,0,1.6,0.8]^T
$$

$$
\mathbf{q}_f =
[0.7,-0.8,0.4,-1.5,-0.3,1.2,0.5]^T
$$

The motion duration is:

$$
T=4\ \mathrm{s}
$$

The sampling interval is:

$$
\Delta t=\frac{1}{240}\ \mathrm{s}
$$

This produces 961 trajectory samples, including the initial
and final configurations.

Run the comparison:

```bash
python 04_trajectory_planning/trajectory_comparison.py
```

![Trajectory comparison](../assets/plots/trajectory_comparison.png)

The comparison focuses on the first joint, which moves
from 0 to 0.7 radians.

| Property | Linear | Cubic | Quintic |
|---|---|---|---|
| Polynomial degree | 1 | 3 | 5 |
| Continuous position | Yes | Yes | Yes |
| Continuous velocity at rest transitions | No | Yes | Yes |
| Continuous acceleration at rest transitions | No | No | Yes |
| Peak velocity (rad/s) | 0.1750 | 0.2625 | 0.3281 |
| Peak absolute acceleration within motion (rad/s²) | 0 | 0.2625 | 0.2526 |

The zero acceleration reported for linear interpolation
excludes the idealized impulses at the motion boundaries.

Although quintic interpolation provides smoother motion
boundaries, it requires a higher peak velocity for the same
displacement and duration.

The appropriate trajectory duration must therefore be selected
according to the robot's velocity and acceleration limits.

All three interpolation methods follow the same geometric
joint-space path but use different time profiles.

## 8. Cartesian Trajectory Planning

Cartesian trajectory planning defines the desired TCP motion
directly in physical space.

For a straight-line trajectory:

$$
\mathbf{p}(t)=
\mathbf{p}_0+
h(s)(\mathbf{p}_f-\mathbf{p}_0)
$$

where the quintic time-scaling function is:

$$
h(s)=10s^3-15s^4+6s^5
$$

The TCP orientation is kept constant:

$$
R(t)=R_0
$$

For every Cartesian trajectory sample, inverse kinematics
calculates the corresponding joint configuration:

$$
\mathbf{q}(t)=
\mathrm{IK}(\mathbf{p}(t),R_0)
$$

The previous joint configuration is used as the starting
configuration for the next IK calculation.

This helps maintain continuity between consecutive solutions,
although continuity is not guaranteed in every configuration.

### Implementation

The Cartesian trajectory example moves the Panda TCP by
100 mm along the world Y-axis while commanding a constant
orientation.

The entire joint trajectory is calculated before visualization.

Run:

```bash
python 04_trajectory_planning/cartesian_trajectory.py
```

### Position Error

The numerical TCP position error is calculated as:

$$
e_p(t)=
\left\|
\mathbf{p}_d(t)-\mathbf{p}_a(t)
\right\|_2
$$

The maximum error over all trajectory samples is:

$$
e_{\max}=\max_k e_p(t_k)
$$

### Results

![Cartesian trajectory](../assets/plots/cartesian_trajectory.png)

The maximum numerical position error observed in the
experiment was approximately:

$$
e_{\max}=0.2002\ \mu\mathrm{m}
$$

The desired and calculated TCP paths nearly overlap.

Equal spatial scaling is used for the three-dimensional plot
to prevent small numerical deviations from being visually
exaggerated.

The reported error represents numerical inverse kinematics
accuracy, not the physical positioning accuracy of the robot.

## 9. Trajectory Visualization in PyBullet

The examples use `resetJointState()` to directly assign
the calculated joint positions.

This separates trajectory generation from robot dynamics
and control.

The robot therefore follows the sampled configurations
kinematically, without requiring motor torque calculations.

The visualization does not represent dynamic trajectory
tracking.

Dynamic execution using position and torque controllers
will be introduced in Lesson 06.

## 10. Limitations

The trajectory examples demonstrate fundamental interpolation
and kinematic planning methods.

They do not guarantee:

- Collision-free motion.
- Satisfaction of joint velocity and acceleration limits.
- Continuous inverse kinematics solutions for arbitrary paths.
- Collision-free or dynamically feasible joint configurations.
- Physical trajectory tracking accuracy.

The Cartesian example evaluates position error but does not
explicitly validate orientation error along the trajectory.

Collision detection and collision-free path planning will
be introduced in the next lesson.

## 11. Key Takeaways

- A trajectory describes robot motion as a function of time.
- Joint-space and Cartesian-space planning serve different purposes.
- Linear interpolation produces constant joint velocities.
- Cubic interpolation provides zero boundary velocities.
- Quintic interpolation provides zero boundary velocities and accelerations.
- Smoother motion does not necessarily imply lower peak velocity.
- Cartesian trajectories require inverse kinematics.
- Numerical kinematic accuracy differs from physical tracking accuracy.
- A smooth trajectory is not necessarily collision-free.

The next lesson introduces motion planning, collision detection,
configuration spaces, RRT, and RRT-Connect.
