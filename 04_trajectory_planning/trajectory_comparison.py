from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


# Trajectory parameters
q_start = 0.0
q_goal = 0.7
duration = 4.0

t = np.linspace(0, duration, 961)
s = t / duration
dq = q_goal - q_start

# Linear interpolation
q_linear = q_start + dq * s
v_linear = np.full_like(t, dq / duration)
a_linear = np.zeros_like(t)

# Cubic interpolation
q_cubic = q_start + dq * (3 * s**2 - 2 * s**3)
v_cubic = dq * (6 * s - 6 * s**2) / duration
a_cubic = dq * (6 - 12 * s) / duration**2

# Quintic interpolation
q_quintic = q_start + dq * (10 * s**3 - 15 * s**4 + 6 * s**5)
v_quintic = dq * (30 * s**2 - 60 * s**3 + 30 * s**4) / duration
a_quintic = dq * (60 * s - 180 * s**2 + 120 * s**3) / duration**2

# Compare trajectory profiles
fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)

profiles = [
    (q_linear, q_cubic, q_quintic, "Position [rad]"),
    (v_linear, v_cubic, v_quintic, "Velocity [rad/s]"),
    (a_linear, a_cubic, a_quintic, "Acceleration [rad/s²]")
]

for ax, (linear, cubic, quintic, ylabel) in zip(axes, profiles):
    ax.plot(t, linear, "--", label="Linear", linewidth=2)
    ax.plot(t, cubic, label="Cubic", linewidth=2)
    ax.plot(t, quintic, label="Quintic", linewidth=2)

    ax.set_ylabel(ylabel)
    ax.grid(True, alpha=0.3)
    ax.legend()

axes[-1].set_xlabel("Time [s]")

fig.suptitle("Joint-Space Trajectory Comparison")
fig.tight_layout()

plot_dir = Path(__file__).resolve().parent.parent / "assets" / "plots"
fig.savefig(plot_dir / "trajectory_comparison.png", dpi=150)

plt.show()
