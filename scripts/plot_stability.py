from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

data = np.loadtxt("sim_trace.csv", delimiter=",", skiprows=1)
t, f_raw, f_guard, p_raw, p_guard = data.T

Path("results").mkdir(exist_ok=True)
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.5, 6.0), sharex=True)

ax1.plot(t, f_raw, color="#dc2626", alpha=0.85, label="Uncontrolled (60 ms delay)")
ax1.plot(t, f_guard, color="#2563eb", linewidth=1.8, label="haptic-guard (TDPA + 6.5 N clamp)")
ax1.axhline(6.5, color="#111827", linestyle="--", linewidth=1.2, label="Clinical Limit (6.5 N)")
ax1.set_ylabel("Tool-Tip Force (N)")
ax1.set_title("1 kHz Bilateral Telesurgery Stability Under 60 ms Network Delay")
ax1.legend()
ax1.grid(alpha=0.25)

ax2.plot(t, p_raw, color="#dc2626", alpha=0.85, label="Uncontrolled Tip Position")
ax2.plot(t, p_guard, color="#2563eb", linewidth=1.8, label="haptic-guard Tip Position")
ax2.set_xlabel("Time (s)")
ax2.set_ylabel("Instrument Position (mm)")
ax2.legend()
ax2.grid(alpha=0.25)

fig.tight_layout()
fig.savefig("results/stability.png", dpi=160)