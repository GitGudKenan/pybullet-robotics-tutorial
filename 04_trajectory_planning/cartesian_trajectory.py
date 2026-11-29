import time
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pybullet as p
import pybullet_data


def cartesian_trajectory(p_start, p_goal, duration, dt):
    """Generate a straight-line Cartesian trajectory."""

    times = np.linspace(0, duration, round(duration / dt) + 1)
    s = times[:, None] / duration

    h = 10 * s**3 - 15 * s**4 + 6 * s**5

    return times, p_start + h * (p_goal - p_start)


def set_configuration(robot_id, configuration):
    for joint, position in enumerate(configuration):
        p.resetJointState(robot_id, joint, position)


# Initialize simulation
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

p.loadURDF("plane.urdf")
robot_id = p.loadURDF("franka_panda/panda.urdf", useFixedBase=True)

p.resetDebugVisualizerCamera(1.5, 45, -25, [0, 0, 0.5])

tcp_index = 11
dt = 1 / 240
duration = 4.0

q_start = np.array([0.0, -0.4, 0.0, -2.0, 0.0, 1.6, 0.8])

try:
    set_configuration(robot_id, q_start)

    state = p.getLinkState(
        robot_id, tcp_index,
        computeForwardKinematics=True
    )

    p_start = np.array(state[4])
    orientation = state[5]

    p_goal = p_start + np.array([0.0, 0.1, 0.0])

    times, positions = cartesian_trajectory(
        p_start, p_goal, duration, dt
    )

    p.addUserDebugLine(
        p_start, p_goal, [0, 1, 0], lineWidth=3
    )

    joint_trajectory = [q_start]
    actual_positions = [p_start]

    # Calculate inverse kinematics along the Cartesian path
    for position in positions[1:]:
        solution = p.calculateInverseKinematics(
            robot_id,
            tcp_index,
            targetPosition=position,
            targetOrientation=orientation,
            jointDamping=[0.01] * 9,
            maxNumIterations=200,
            residualThreshold=1e-6
        )

        configuration = solution[:7]
        set_configuration(robot_id, configuration)

        actual = p.getLinkState(
            robot_id, tcp_index,
            computeForwardKinematics=True
        )[4]

        actual_positions.append(actual)
        joint_trajectory.append(configuration)

    actual_positions = np.array(actual_positions)

    # Calculate position errors in micrometers
    errors = np.linalg.norm(
        positions - actual_positions, axis=1
    ) * 1e6

    print(f"Maximum TCP position error: {max(errors):.4f} um")

    # Visualize the planned trajectory
    set_configuration(robot_id, q_start)
    time.sleep(2)

    for configuration in joint_trajectory[1:]:
        time.sleep(dt)
        set_configuration(robot_id, configuration)

    input("Press Enter to view trajectory plots...")

finally:
    p.disconnect()


# Express Cartesian displacement in millimeters
desired = (positions - p_start) * 1000
actual = (actual_positions - p_start) * 1000

fig = plt.figure(figsize=(13, 6), layout="constrained")

# Cartesian path with equal spatial scaling
ax1 = fig.add_subplot(121, projection="3d")

ax1.plot(*desired.T, linewidth=3, label="Desired path")
ax1.plot(*actual.T, "--", linewidth=1.5, label="Actual path")

ax1.scatter(*desired[0], color="green", s=60, label="Start")
ax1.scatter(*desired[-1], color="red", s=60, label="Goal")

center = (desired[0] + desired[-1]) / 2
radius = np.linalg.norm(desired[-1] - desired[0]) * 0.6

ax1.set_xlim(center[0] - radius, center[0] + radius)
ax1.set_ylim(center[1] - radius, center[1] + radius)
ax1.set_zlim(center[2] - radius, center[2] + radius)

ax1.set_box_aspect([1, 1, 1])
ax1.view_init(elev=25, azim=-55)

ax1.set_xlabel("X displacement [mm]")
ax1.set_ylabel("Y displacement [mm]")
ax1.set_zlabel("Z displacement [mm]")
ax1.set_title("Cartesian TCP Path")
ax1.legend()

# Cartesian position error
ax2 = fig.add_subplot(122)

ax2.plot(times, errors, label="Position error")

ax2.axhline(
    max(errors),
    color="red",
    linestyle="--",
    label=f"Maximum: {max(errors):.4f} µm"
)

ax2.set_xlim(0, duration)
ax2.set_ylim(bottom=0)
ax2.set_xlabel("Time [s]")
ax2.set_ylabel("Position error [µm]")
ax2.set_title("Cartesian IK Position Error")
ax2.grid(True, alpha=0.3)
ax2.legend()

# Save the figure
plot_dir = Path(__file__).resolve().parent.parent / "assets" / "plots"
plot_dir.mkdir(parents=True, exist_ok=True)

fig.savefig(plot_dir / "cartesian_trajectory.png", dpi=150)

plt.show()
