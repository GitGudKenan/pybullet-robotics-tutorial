# Lesson 01 – Introduction to PyBullet

## 1. Learning Objectives

After completing this lesson, students should be able to:

- Understand the basic purpose of PyBullet.
- Create and configure a physics simulation.
- Load a ground plane into the simulation.
- Create simple collision and visual shapes.
- Understand gravity and simulation time steps.
- Run and control a basic simulation loop.

## 2. Introduction

PyBullet is a Python interface to the Bullet Physics SDK. It provides tools for simulating rigid bodies, articulated mechanisms, collision detection, and robot dynamics.

In robotics, physics simulation allows us to test robot models, movements, and control algorithms without requiring access to physical hardware.

In this tutorial, PyBullet will be used to develop and test robotic manipulation algorithms.

## 3. Physics Simulation Basics

A physics simulation consists of objects, physical properties, and a simulation loop.

### 3.1 Connecting to the Simulator

```python
physics_client = p.connect(p.GUI)
```

This establishes a connection to the PyBullet physics server.

The `p.GUI` option starts the graphical interface, allowing us to observe the simulation.

### 3.2 Gravity

```python
p.setGravity(0, 0, -9.81)
```

Gravity is defined as a three-dimensional vector:

\[
\mathbf{g} = [g_x,g_y,g_z]
\]

The value \(-9.81\ \text{m/s}^2\) represents gravitational acceleration along the negative Z axis.

### 3.3 Simulation Time Step

```python
p.setTimeStep(1.0 / 240.0)
```

The time step defines the amount of simulated time advanced during each simulation step.

A time step of \(1/240\) seconds corresponds to 240 simulation steps per second.

A smaller time step generally provides more accurate numerical simulation, but requires more computation.

## 4. Creating Objects

PyBullet separates the physical collision geometry from the visual representation of an object.

### 4.1 Collision Shape

```python
cube_collision = p.createCollisionShape(
    shapeType=p.GEOM_BOX,
    halfExtents=[0.1, 0.1, 0.1]
)
```

The collision shape determines how an object interacts physically with other objects.

The `halfExtents` parameter defines half the dimensions of the box. Therefore, the resulting cube has dimensions of:

\[
0.2 \times 0.2 \times 0.2\ \text{m}
\]

### 4.2 Visual Shape

```python
cube_visual = p.createVisualShape(
    shapeType=p.GEOM_BOX,
    halfExtents=[0.1, 0.1, 0.1],
    rgbaColor=[0.2, 0.4, 0.8, 1.0]
)
```

The visual shape defines how the object appears in the graphical simulation.

It specifies the geometry and color independently of the collision shape.

### 4.3 Creating a Rigid Body

```python
cube_id = p.createMultiBody(
    baseMass=1.0,
    baseCollisionShapeIndex=cube_collision,
    baseVisualShapeIndex=cube_visual,
    basePosition=[0, 0, 1]
)
```

This creates a rigid body using the previously defined collision and visual shapes.

The cube has a mass of 1 kg and starts one meter above the ground.

## 5. Running the Simulation

```python
while p.isConnected():
    p.stepSimulation()
    time.sleep(1.0 / 240.0)
```

The simulation loop repeatedly advances the physics engine.

The `stepSimulation()` function calculates the next simulation state, including object positions, velocities, and physical interactions.

The `time.sleep()` call controls the execution speed so that the simulation approximately follows real time.

## 6. Running the Example

Navigate to the project directory and activate the Conda environment:

```bash
conda activate pybullet-tutorial
cd 01_getting_started
python simulation_basics.py
```

### Expected Results

A graphical simulation window should appear containing:

- A ground plane.
- A blue cube positioned above the ground.

The cube should fall under gravity and eventually rest on the ground due to collision detection and contact physics.

## 7. Key Concepts

| Concept | Description |
|---|---|
| Physics server | Executes the simulation |
| Gravity | Defines gravitational acceleration |
| Time step | Defines simulated time per step |
| Collision shape | Defines physical interaction geometry |
| Visual shape | Defines object appearance |
| Rigid body | Represents a physical object |
| Simulation loop | Repeatedly advances the physics simulation |

## 8. Exercises

1. Change the initial height of the cube and observe its movement.
2. Change the cube dimensions and observe the resulting geometry.
3. Modify the visual color of the cube.

## 9. References

- [Bullet Physics SDK](https://github.com/bulletphysics/bullet3)
- [PyBullet Quickstart Guide](https://github.com/bulletphysics/bullet3/blob/master/docs/pybullet_quickstart_guide/PyBulletQuickstartGuide.md)
