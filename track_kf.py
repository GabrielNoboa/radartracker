import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

DT = 1.0
N = 120
START = 50000.0
SPEED = -200.0
NOISE = 50.0

GUESS = 52000.0          # starting guess, 2 km wrong on purpose
GUESS_ERROR = 2000.0     # how wrong we admit it could be, m
MODEL_ERROR = 2.0        # how far off each prediction could be, m

def kalman_filter(data, x0, p0, speed, dt, q, r):
    x = x0
    p = p0
    estimates, gains = [], []
    for z in data:
        # predict
        x = x + speed * dt
        p = p +q                # old doubt + q (prediction adds doubt)
        # update
        k = p / (p + r)                # my doubt / (my doubt + radar doubt r)
        x = x + k * (z - x)
        p = (1 - k) * p                # (1 - k) * old doubt
        estimates.append(x)
        gains.append(k)
    return np.array(estimates), np.array(gains)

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

def rmse(estimate, truth):
    return np.sqrt(np.mean((estimate - truth) ** 2))

rng = np.random.default_rng(42)
t = np.arange(1, N + 1) * DT
truth = START + SPEED * t
radar = truth + rng.normal(0, NOISE, N)

gh = g_h_filter(radar, x0=GUESS, dx=SPEED, g=0.2, h=0.02, dt=DT)
kf, gain = kalman_filter(radar, x0=GUESS, p0=GUESS_ERROR**2, speed=SPEED,
                         dt=DT, q=MODEL_ERROR**2, r=NOISE**2)

print("Raw radar error:", round(rmse(radar, truth), 1), "m")
print("g-h filter:     ", round(rmse(gh, truth), 1), "m")
print("Kalman filter:  ", round(rmse(kf, truth), 1), "m")
print("Gain at scans 1, 2, 5, 120:", gain[[0, 1, 4, 119]].round(3))

fig, (top, bottom) = plt.subplots(2, 1, sharex=True, figsize=(8, 7))
top.plot(t, radar - truth, "o", markersize=3, label="Radar error")
top.plot(t, gh - truth, label="g-h error")
top.plot(t, kf - truth, label="Kalman error")
top.axhline(0, color="black", linewidth=0.8)
top.set_ylim(-300, 300)
top.set_ylabel("Range error (m)")
top.legend()
bottom.plot(t, gain)
bottom.set_ylabel("Kalman gain")
bottom.set_xlabel("Time (s)")
plt.savefig("plots/session2.png", dpi=150)
