# PyBullet Robotics Tutorial

A practical, step-by-step introduction to robotic manipulation using
Python and the PyBullet physics simulator.

The tutorial progresses from basic simulation concepts to a complete
industrial pick-and-place application using RRT-Connect motion planning
and PID control with gravity compensation.

## Overview

This project is designed for students, engineers, and anyone interested
in learning robotics through practical simulation.

The tutorial combines robotics theory, mathematical foundations,
readable Python implementations, and interactive physics simulations.

## Robot Models

### Franka Emika Panda

- Seven revolute arm joints.
- Seven degrees of freedom.
- Parallel gripper with two prismatic joints.
- Built-in PyBullet URDF model.
- Used for kinematics, trajectory planning, motion planning,
  robot control, and physical manipulation.

### Elephant Robotics myCobot 280 M5

- Six revolute arm joints.
- Six degrees of freedom.
- Gripper with dependent revolute joints.
- External URDF model adapted for PyBullet.
- Used for external robot integration, kinematics,
  numerical inverse kinematics, and gripper control.

Additional information is available in the
[myCobot model documentation](assets/robots/mycobot_280_m5/README.md).

## Learning Objectives

By completing this tutorial, students will learn how to:

- Create physics-based robotics simulations.
- Load and inspect URDF robot models.
- Import external robotic manipulators.
- Work with joints, links, coordinate frames, and TCP frames.
- Calculate forward and inverse kinematics.
- Understand kinematic redundancy and numerical IK.
- Generate linear, cubic, and quintic joint-space trajectories.
- Generate Cartesian-space trajectories.
- Detect robot-environment and self-collisions.
- Implement RRT and RRT-Connect motion planning.
- Optimize and visualize planned paths.
- Execute trajectories using physical joint motors.
- Implement PID control with gravity compensation.
- Perform physical pick-and-place manipulation.

## Tutorial Structure

| Section | Topic | Main Concepts |
|---|---|---|
| 01 | [Getting Started](01_getting_started/lesson.md) | Simulation, physics, gravity |
| 02 | [Robot Model](02_robot_model/lesson.md) | URDF, joints, links |
| 03 | [Kinematics](03_kinematics/lesson.md) | FK, IK, TCP, grippers |
| 04 | [Trajectory Planning](04_trajectory_planning/lesson.md) | Linear, cubic, quintic and Cartesian trajectories |
| 05 | [Motion Planning](05_motion_planning/lesson.md) | Collision detection, RRT, RRT-Connect |
| 06 | [Robot Control](06_robot_control/lesson.md) | Position control, physical grasping |
| 07 | [Final Project](07_final_project/lesson.md) | Industrial manipulation, PID, gravity compensation |

## Getting Started

Follow the [Installation Guide](INSTALLATION.md) to prepare the
development environment.

Create and activate the Conda environment:

```bash
conda env create -f environment.yml
conda activate pybullet-tutorial
```

Run the first simulation:

```bash
python 01_getting_started/simulation_basics.py
```

All commands should be executed from the project root directory.

## Example Simulations

### Robot Kinematics

```bash
python 03_kinematics/forward_kinematics.py
python 03_kinematics/inverse_kinematics.py
```

### Trajectory Planning

```bash
python 04_trajectory_planning/quintic_trajectory.py
python 04_trajectory_planning/cartesian_trajectory.py
```

### Motion Planning

```bash
python 05_motion_planning/run_rrt.py
python 05_motion_planning/run_rrt_connect.py
```

### Physical Pick-and-Place

```bash
python 06_robot_control/pick_and_place.py
```

## Final Project

The final project demonstrates a complete industrial manipulation
application using the seven-DOF Franka Panda robot.

The simulated workcell contains two industrial portals, additional
obstacles, two objects, and two pick-and-place stations.

The application integrates:

- Numerical inverse kinematics.
- Robot-environment and self-collision checking.
- Carried-object collision checking.
- RRT-Connect motion planning.
- Path smoothing and optimization.
- Continuous quintic trajectory generation.
- PID torque control with gravity compensation.
- Velocity filtering and integral anti-windup.
- Torque and torque-rate limiting.
- Physical grasping through contact and friction.
- Placement accuracy and transport contact verification.

All motion paths are planned before physical execution begins.

Run the final application:

```bash
python 07_final_project/main.py
```

### Final Project Architecture

| Module | Responsibility |
|---|---|
| `config.py` | Simulation and controller parameters |
| `scene.py` | Robot and industrial workcell |
| `kinematics.py` | Inverse kinematics |
| `collision.py` | Collision checking |
| `rrt_connect.py` | Motion planning and path optimization |
| `trajectory.py` | Trajectory generation |
| `pid_control.py` | PID control and gravity compensation |
| `pick_and_place.py` | Manipulation tasks |
| `main.py` | Application entry point |

The modules are intentionally separated to make the application easier
to understand, maintain, and extend.

## Technologies

- Python 3.11
- PyBullet 3.2.7
- NumPy
- Matplotlib
- Conda

## Prerequisites

Basic knowledge of Python, linear algebra, and calculus is recommended.

Previous robotics experience is helpful but not required.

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
├── .gitignore
├── environment.yml
├── INSTALLATION.md
└── README.md
```

## Simulation Limitations

This project is intended for educational and simulation purposes.

Numerical simulation accuracy should not be confused with the
positioning accuracy of a physical robot.

The external myCobot model includes an approximate TCP definition
and unvalidated inertial parameters.

The simulated control algorithms and parameters must be independently
validated before use on physical robotic systems.

## Project Status

All seven tutorial sections are implemented.

- [x] 01 — Getting Started
- [x] 02 — Robot Model
- [x] 03 — Kinematics
- [x] 04 — Trajectory Planning
- [x] 05 — Motion Planning
- [x] 06 — Robot Control
- [x] 07 — Final Project

## Acknowledgements and References

- [PyBullet – Official Repository](https://github.com/bulletphysics/bullet3)
- [PyBullet Quickstart Guide](https://github.com/bulletphysics/bullet3/blob/master/docs/pybullet_quickstart_guide/PyBulletQuickstartGuide.md)
- [Elephant Robotics – myCobot ROS Repository](https://github.com/elephantrobotics/mycobot_ros)

## License

The original tutorial code and documentation are licensed under the
[MIT License](LICENSE).

The third-party myCobot robot models and associated mesh assets retain
their original licensing terms. See the
[BSD 3-Clause License](assets/robots/mycobot_280_m5/LICENSE).

The myCobot models originate from the
[Elephant Robotics repository](https://github.com/elephantrobotics/mycobot_ros)
and have been adapted for use in PyBullet.

## License

The original tutorial code and documentation are licensed under the
[MIT License](LICENSE).

The third-party myCobot robot models and associated mesh assets retain
their original licensing terms. See the
[BSD 3-Clause License](assets/robots/mycobot_280_m5/LICENSE).

The myCobot models originate from the
[Elephant Robotics repository](https://github.com/elephantrobotics/mycobot_ros)
and have been adapted for use in PyBullet.
