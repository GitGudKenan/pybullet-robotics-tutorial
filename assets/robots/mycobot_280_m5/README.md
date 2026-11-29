# Elephant Robotics myCobot 280 M5

The myCobot 280 M5 is a six-degree-of-freedom robotic manipulator used in this tutorial to demonstrate robot modelling, forward kinematics, inverse kinematics, and gripper control.

## Model Source

- Manufacturer: Elephant Robotics
- Robot: myCobot 280 M5
- Repository: https://github.com/elephantrobotics/mycobot_ros
- Branch: `noetic`
- Original directory: `mycobot_description/urdf/mycobot_280_m5`

## Robot Models

Two URDF models are provided:

- `mycobot_280_m5.urdf` — manipulator without a gripper.
- `mycobot_280m5_with_gripper_parallel.urdf` — manipulator with a parallel gripper and a custom TCP frame.

## Model Modifications

The original models have been adapted for standalone use in PyBullet without requiring ROS.

- Replaced ROS package paths with relative mesh paths.
- Converted the base mesh from DAE to OBJ.
- Adjusted the base mesh orientation.
- Converted all seven gripper meshes from DAE to OBJ.
- Added a fixed TCP link to the gripper model.

The original arm joint definitions, joint limits, and kinematic transformations remain unchanged.

## Kinematic Structure

### Manipulator

- Six revolute joints.
- Six degrees of freedom.
- End-effector flange: `joint6_flange`.

### Parallel Gripper

- Six revolute joints.
- One independent gripper degree of freedom.
- Controller joint: `gripper_controller`.
- Five dependent mimic joints.

The mimic relationships are implemented programmatically in PyBullet. Independent position motors provide coordinated movement but do not enforce the physical mechanical coupling.

## Tool Center Point

A nominal TCP frame is attached to `gripper_base` through a fixed joint.

Translation:

- X: 0.0 m
- Y: 0.065 m
- Z: -0.0082 m

Rotation:

- Roll: -90 degrees
- Pitch: 0 degrees
- Yaw: 0 degrees

The TCP is geometrically estimated for tutorial purposes and is not a manufacturer-calibrated tool frame.

## Simulation Limitations

The robot is loaded with a fixed base and a vertical offset of 0.03 m.

The original arm-only URDF does not define inertial parameters.

The gripper-equipped URDF contains inertial parameters, but their physical accuracy has not been validated.

The models are currently intended primarily for kinematic demonstrations.

## License

The upstream license is retained in the accompanying `LICENSE` file. Mesh redistribution terms should be verified before public distribution.
