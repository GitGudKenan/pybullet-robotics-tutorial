import time
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pybullet as p
import pybullet_data


def quintic_trajectory(q_start, q_goal, duration, dt):
    """Generate a quintic trajectory with zero boundary velocities
    and accelerations."""

    times = np.linspace(0, duration, round(duration / dt) + 1)
    s = times[:, None] / duration
    displacement = q_goal - q_start

    positions = q_start + displacement * (
        10 * s**3 - 15 * s**4 + 6 * s**5
    )

    velocities = displacement * (
        30 * s**2 - 60 * s**3 + 30 * s**4
    ) / duration

    accelerations = displacement * (
        60 * s - 180 * s**2 + 120 * s**3
    ) / duration**2

    return times, positions, velocities, accelerations


# Trajectory parameters
q_start = np.array([0.0, -0.4, 0.0, -2.0, 0.0, 1.6, 0.8])
q_goal = np.array([0.7, -0.8, 0.4, -1.5, -0.3, 1.2, 0.5])

duration = 4.0
dt = 1 / 240

times, positions, velocities, accelerations = quintic_trajectory(
    q_start, q_goal, duration, dt
)

# Initialize simulation
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

p.loadURDF("plane.urdf")
robot_id = p.loadURDF("franka_panda/panda.urdf", useFixedBase=True)

p.resetDebugVisualizerCamera(1.5, 45, -25, [0, 0, 0.5])

try:
    for joint, position in enumerate(q_start):
        p.resetJointState(robot_id, joint, position)

    time.sleep(2)

    # Visualize the planned trajectory
    for configuration in positions[1:]:
        time.sleep(dt)

        for joint, position in enumerate(configuration):
            p.resetJointState(robot_id, joint, position)

    input("Press Enter to view trajectory plots...")

finally:
    p.disconnect()


# Plot trajectory profiles
fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)

for joint in range(7):
    axes[0].plot(times, positions[:, joint], label=f"Joint {joint + 1}")
    axes[1].plot(times, velocities[:, joint])
    axes[2].plot(times, accelerations[:, joint])

axes[0].set_ylabel("Position [rad]")
axes[1].set_ylabel("Velocity [rad/s]")
axes[2].set_ylabel("Acceleration [rad/s²]")
axes[2].set_xlabel("Time [s]")

axes[0].legend(ncol=4)

for ax in axes:
    ax.grid(True, alpha=0.3)

fig.suptitle("Quintic Joint-Space Trajectory")
fig.tight_layout()

plot_dir = Path(__file__).resolve().parent.parent / "assets" / "plots"
plot_dir.mkdir(parents=True, exist_ok=True)

fig.savefig(plot_dir / "quintic_trajectory.png", dpi=150)

plt.show()
