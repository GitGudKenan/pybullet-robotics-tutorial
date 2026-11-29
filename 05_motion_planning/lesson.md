# 05 - Motion Planning

## Learning Objectives

- Create a robotic workcell with obstacles.
- Perform collision detection in PyBullet.
- Check joint limits and self-collisions.
- Plan collision-free robot motion using RRT and RRT-Connect.
- Optimize and visualize planned paths.

## PyBullet API

| Function | Description |
|---|---|
| `createCollisionShape()` | Creates collision geometry |
| `createVisualShape()` | Creates visual geometry |
| `createMultiBody()` | Creates a simulation body |
| `getClosestPoints()` | Queries distances between bodies |
| `performCollisionDetection()` | Updates collision detection |
| `setCollisionFilterPair()` | Enables or disables collision pairs |
| `addUserDebugLine()` | Draws lines in the simulation |
| `addUserDebugText()` | Adds text labels |

## Examples

### Collision Detection

    python 05_motion_planning/collision_detection.py

Checks joint limits, obstacle clearance, table clearance,
and relevant robot self-collisions.

### RRT

    python 05_motion_planning/run_rrt.py

Plans collision-free motion using a randomly growing tree
in joint space.

### RRT-Connect

    python 05_motion_planning/run_rrt_connect.py

Plans collision-free motion using two trees growing from
the start and goal configurations.

## Supporting Modules

- `scene.py` - Robot and workcell configuration.
- `collision.py` - Collision checking and filtering.
- `rrt.py` - RRT motion planning algorithm.
- `rrt_connect.py` - RRT-Connect motion planning algorithm.
- `path_utils.py` - Path optimization and visualization.

## Notes

Both planners execute the following motion sequence:

HOME -> PICK -> PLACE -> HOME

The planned paths are optimized using randomized shortcuts.

Motion is visualized kinematically using `resetJointState()`.
Physical robot control and object manipulation are introduced
in the following lessons.
