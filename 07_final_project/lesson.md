# 07 - Final Project

This project combines collision-aware motion planning and physical robot
control in a dual pick-and-place workcell using the Franka Panda.

## Run

From the tutorial repository root:

```bash
python 07_final_project/main.py
```

The optional `--no-gui` argument runs the same task without visualization.

## Project structure

| Module | Responsibility |
| --- | --- |
| `config.py` | Simulation, planning and PID parameters |
| `scene.py` | Workcell, Panda, obstacles, cubes and robot state |
| `collision.py` | Joint limits, robot and carried-object collision checks |
| `kinematics.py` | Inverse kinematics and valid task configurations |
| `rrt_connect.py` | RRT-Connect, shortcut optimization and path visualization |
| `trajectory.py` | Continuous quintic reference trajectories and validation |
| `pid_control.py` | Joint torque PID, gravity compensation and gripper control |
| `pick_and_place.py` | Task planning, physical execution and success checks |
| `main.py` | Coordinates both tasks and returns to home |

## Execution sequence

1. Create the workcell and let both cubes settle.
2. Plan both tasks and home returns before starting physical motion.
3. Restore the initial scene after offline collision checking.
4. Execute the first pick-and-place task and return home.
5. Execute the second task and return home again.

The arm uses direct torque control:

`tau = Kp * e + Ki * integral(e) + Kd * edot + gravity(q)`

Gravity is obtained from `calculateInverseDynamics()` using the current joint
positions and zero velocities and accelerations. The controller includes
filtered velocity feedback, conditional integration, torque saturation and
rate limits. The gripper uses position control and physical contact; cubes
are not attached to the end effector with artificial constraints.

The collision checker uses a temporary proxy for the carried object during
offline planning. The reference trajectories are sampled for collision
checking before execution. Physical success requires a verified grasp,
no forbidden contacts during the main transport phase, a cube resting on
the table and a placement error no greater than 30 mm. Collision checks are
discrete, not a continuous safety guarantee.
