import numpy as np
import matplotlib
matplotlib.use("Agg")          # save plots to a file, the VM has no screen
import matplotlib.pyplot as plt

DT = 1.0            # seconds between radar scans
N = 120             # number of scans
START = 50000.0     # starting range, m
SPEED = -200.0      # m/s, negative = flying toward the radar
NOISE = 50.0        # typical radar error, m

def g_h_filter(data, x0, dx, g, h, dt):
    x_est = x0
    results = []
    for z in data:
        x_pred = x_est + dx * dt
        residual = z - x_pred
        dx = dx + h * residual / dt
        x_est = x_pred + g * residual
        results.append(x_est)
    return np.array(results)

def rmse(estimate, truth):     # typical size of the error, in meters
    return np.sqrt(np.mean((estimate - truth) ** 2))

rng = np.random.default_rng(42)        # same "random" noise every run
t = np.arange(1, N + 1) * DT           # 1, 2, 3 ... 120 seconds
truth = START + SPEED * t              # where the aircraft really is
radar = truth + rng.normal(0, NOISE, N)  # what the radar reports
track = g_h_filter(radar, x0=START, dx=SPEED, g=0.2, h=0.02, dt=DT)

print("Raw radar error:", round(rmse(radar, truth), 1), "m")
print("Filtered error: ", round(rmse(track, truth), 1), "m")

plt.plot(t, radar - truth, "o", markersize=3, label="Radar error")
plt.plot(t, track - truth, label="Filter error")
plt.axhline(0, color="black", linewidth=0.8)
plt.xlabel("Time (s)")
plt.ylabel("Range error (m)")
plt.legend()
plt.savefig("plots/session1.png", dpi=150)
