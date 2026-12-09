import sys
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv(sys.argv[1])
t = df["time_ms"] / 1000.0
events = df[df["audio_feedback"] == 1]

fig, ax = plt.subplots(4, 1, figsize=(10, 11), sharex=True)

ax[0].plot(t, df["target_speed"])
ax[0].set_ylabel("Target speed")
ax[0].set_title("Target speed vs time")

ax[1].plot(t, df["measured_speed"], color="tab:orange")
ax[1].set_ylabel("Robot speed")
ax[1].set_title("Robot speed vs time")

ax[2].plot(t, df["pitch_deg"], label="pitch")
ax[2].plot(t, df["pitch_target_deg"], "--", label="pitch target")
ax[2].set_ylabel("Pitch (deg)")
ax[2].set_title("Pitch angle vs time")
ax[2].legend()

ax[3].plot(t, df["left_pwm"], label="left")
ax[3].plot(t, df["right_pwm"], label="right")
ax[3].set_ylabel("PWM duty")
ax[3].set_xlabel("Time (s)")
ax[3].set_title("Left and right PWM vs time")
ax[3].legend()

for a in ax:
    a.grid(alpha=0.3)
    for et, cmd in zip(events["time_ms"] / 1000.0, events["recognized_command"]):
        a.axvline(et, color="gray", alpha=0.4, linewidth=0.8)
for et, cmd in zip(events["time_ms"] / 1000.0, events["recognized_command"]):
    ax[0].annotate(cmd, (et, 1), xycoords=("data", "axes fraction"), rotation=90,
                   va="top", fontsize=8)

fig.tight_layout()
fig.savefig(sys.argv[1].replace(".csv", "_plots.png"), dpi=150)
