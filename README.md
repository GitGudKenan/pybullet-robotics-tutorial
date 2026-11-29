# PyBullet Robotics Tutorial

A practical, step-by-step introduction to robotics simulation, kinematics, trajectory planning, motion planning, and robot control using Python and PyBullet.

## Overview

This project is an educational tutorial designed to introduce students to the fundamental concepts of robotic manipulation through practical simulation examples.

Using the PyBullet physics simulator, students will gradually develop an understanding of how robotic manipulators are modeled, how their motion is calculated, how collision-free paths are planned, and how robot motion is controlled.

The tutorial combines theoretical explanations, mathematical foundations, Python implementations, and practical experiments.

## Robot Models

The tutorial uses two robotic manipulators:

### Franka Emika Panda

- Seven revolute arm joints.
- Seven degrees of freedom.
- Parallel gripper with two prismatic joints.
- Built-in PyBullet URDF model.
- Used to demonstrate robot modelling, kinematics, trajectory planning, motion planning, and control.

### Elephant Robotics myCobot 280 M5

- Six revolute arm joints.
- Six degrees of freedom.
- Parallel gripper with dependent revolute joints.
- External URDF model adapted for PyBullet.
- Used to demonstrate external robot integration, gripper control, kinematics, and numerical inverse kinematics.

Additional model information is available in the [myCobot model documentation](assets/robots/mycobot_280_m5/README.md).

## Learning Objectives

By completing this tutorial, students will be able to:

- Understand the fundamentals of physics-based robotics simulation.
- Load and inspect robotic manipulators using URDF models.
- Import and adapt external robot models.
- Understand robot joints, coordinate frames, and kinematic chains.
- Define and use Tool Center Point (TCP) frames.
- Calculate forward and inverse kinematics.
- Understand kinematic redundancy and singularities.
- Evaluate numerical inverse kinematics accuracy.
- Control robotic grippers with dependent joints.
- Generate joint-space trajectories using linear, cubic, and quintic interpolation.
- Generate Cartesian-space trajectories.
- Detect collisions between robots and their environment.
- Implement sampling-based motion planning algorithms, including RRT and RRT-Connect.
- Understand and implement PID-based robot control.
- Apply inverse dynamics and gravity compensation.
- Develop a complete robotic pick-and-place application.

## Tutorial Structure

The tutorial is organized into seven progressive sections.

| Section | Topic | Main concepts |
|---|---|---|
| 01 | [Getting Started](01_getting_started/lesson.md) | PyBullet, simulation, physics, gravity |
| 02 | [Robot Model](02_robot_model/lesson.md) | URDF, joints, links, robot structure |
| 03 | [Kinematics](03_kinematics/lesson.md) | FK, IK, TCP, grippers, numerical damping |
| 04 | [Trajectory Planning](04_trajectory_planning/lesson.md) | Linear, cubic, quintic and Cartesian trajectories |
| 05 | Motion Planning | Collision detection, RRT, RRT-Connect |
| 06 | Robot Control | PID, torque control, gravity compensation, inverse dynamics |
| 07 | Final Project | Complete pick-and-place application |

Each section combines theoretical explanations, mathematical foundations, practical Python examples, and simulation experiments.

## Technologies

- **Python 3.11** – Main programming language.
- **PyBullet 3.2.7** – Physics simulation and robotics engine.
- **NumPy** – Numerical computations and mathematical operations.
- **Matplotlib** – Visualization and plotting.
- **Conda** – Python environment and dependency management.

## Getting Started

To install the project dependencies and prepare the development environment, follow the [Installation Guide](INSTALLATION.md).

The project uses a Conda environment defined in `environment.yml`.

Activate the environment:

```bash
conda activate pybullet-tutorial
```

Run the first simulation:

```bash
python 01_getting_started/simulation_basics.py
```

## Prerequisites

Students should have basic familiarity with:

- Python programming.
- Linear algebra and vectors.
- Basic calculus.
- Fundamental concepts of robotics are helpful but not required.

The tutorial introduces the necessary robotics concepts progressively.

## Project Structure

```text
pybullet-robotics-tutorial/
├── 01_getting_started/
├── 02_robot_model/
├── 03_kinematics/
├── 04_trajectory_planning/
├── 05_motion_planning/
├── 06_robot_control/
├── 07_final_project/
├── assets/
│   ├── images/
│   ├── plots/
│   └── robots/
│       └── mycobot_280_m5/
├── .gitignore
├── environment.yml
├── INSTALLATION.md
└── README.md
```

## Learning Approach

Each tutorial section is intended to include:

1. **Learning objectives** – What you should understand after completing the section.
2. **Theory** – Explanations of the relevant robotics concepts.
3. **Mathematical foundations** – Equations and their practical meaning.
4. **Implementation** – Step-by-step Python examples.
5. **Experiments and results** – Practical simulations and numerical analysis.
6. **Key takeaways** – A summary of the most important concepts.

Students are encouraged to modify the examples, experiment with different parameters, and observe how these changes affect the simulated robot.

## Simulation Limitations

This project is intended for educational and simulation purposes.

Numerical kinematic accuracy should not be confused with the positioning accuracy of a physical robot.

The external myCobot model includes an approximate TCP definition and unvalidated inertial parameters. Further validation is required before using the model for physically accurate dynamic simulations.

## Project Status

**Work in progress.**

- [x] 01 — Getting Started
- [x] 02 — Robot Model
- [x] 03 — Kinematics
- [x] 04 — Trajectory Planning
- [ ] 05 — Motion Planning
- [ ] 06 — Robot Control
- [ ] 07 — Final Project

Tutorial sections and practical examples are being developed progressively.

## Acknowledgements and References

This project uses the open-source PyBullet physics simulation engine and builds upon established robotics concepts and algorithms.

- [PyBullet – Official GitHub Repository](https://github.com/bulletphysics/bullet3)
- [PyBullet Quickstart Guide](https://github.com/bulletphysics/bullet3/blob/master/docs/pybullet_quickstart_guide/PyBulletQuickstartGuide.md)
- [Elephant Robotics – myCobot ROS Repository](https://github.com/elephantrobotics/mycobot_ros)
