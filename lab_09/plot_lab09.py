import sys
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv(sys.argv[1])
t = df["time_ms"] / 1000.0

series = [
    ("red_percent", "Red pixels (%)", "Red percentage vs time"),
    ("green_percent", "Green pixels (%)", "Green percentage vs time"),
    ("target_speed", "Target speed", "Target speed vs time"),
    ("pitch_deg", "Pitch (deg)", "Pitch angle vs time"),
    ("left_pwm", "Left PWM", "Left PWM vs time"),
    ("right_pwm", "Right PWM", "Right PWM vs time"),
]

fig, ax = plt.subplots(len(series), 1, figsize=(10, 14), sharex=True)
for a, (col, ylabel, title) in zip(ax, series):
    a.plot(t, df[col])
    a.set_ylabel(ylabel)
    a.set_title(title)
    a.grid(alpha=0.3)
ax[0].axhline(8.0, color="r", linestyle="--", linewidth=0.8)
ax[1].axhline(8.0, color="g", linestyle="--", linewidth=0.8)
ax[-1].set_xlabel("Time (s)")

fig.tight_layout()
fig.savefig(sys.argv[1].replace(".csv", "_plots.png"), dpi=150)
