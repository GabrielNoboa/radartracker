import numpy as np
import matplotlib.pyplot as plt
import track_2d as s3
import track_ekf as s4

RUNS = 500


def run_2d(seed):
    """One Session 3 flight with fresh noise. Returns radar error, filter error."""
    rng = np.random.default_rng(seed)
    radar = s3.truth[:, :2] + rng.normal(0, s3.NOISE, (s3.N, 2))
    x0 = np.array([radar[0, 0], radar[0, 1], 0.0, 0.0])
    kf = s3.KalmanFilter(x0, s3.P0, s3.F, s3.H, s3.Q, s3.R)
    track = [x0]
    for z in radar[1:]:
        kf.predict()
        kf.update(z)
        track.append(kf.x)
    return (s3.rmse(s3.position_error(radar)),
            s3.rmse(s3.position_error(np.array(track))))


def run_turn(seed):
    """One Session 4 flight with fresh noise. Returns error in each part."""
    rng = np.random.default_rng(seed)
    x, y = s4.truth[:, 0], s4.truth[:, 1]
    s4.ranges = np.hypot(x, y) + rng.normal(0, s4.RANGE_NOISE, s4.N)
    s4.angles = np.arctan2(y, x) + rng.normal(0, s4.ANGLE_NOISE, s4.N)
    s4.radar_xy = np.column_stack([s4.ranges * np.cos(s4.angles),
                                   s4.ranges * np.sin(s4.angles)])
    result = []
    for estimate in [s4.radar_xy, s4.run_filter(s4.ACCEL)]:
        e = s4.error(estimate)
        result.append([s4.rmse(e[20:60]), s4.rmse(e[60:120]), s4.rmse(e[120:])])
    return result


flat = np.array([run_2d(seed) for seed in range(RUNS)])
turn = np.array([run_turn(seed) for seed in range(RUNS)])


def report(name, radar, kalman):
    low, high = np.percentile(kalman, [2.5, 97.5])
    wins = np.mean(kalman < radar) * 100
    print(f"{name:10s}{radar.mean():8.1f}{kalman.mean():9.1f}"
          f"{low:9.1f} to {high:5.1f}{wins:8.1f}%")


print(f"\n{RUNS} runs      radar   filter   95% of runs    filter wins")
report("2D", flat[:, 0], flat[:, 1])
for i, name in enumerate(["Straight", "Turning", "After"]):
    report(name, turn[:, 0, i], turn[:, 1, i])

plt.figure(figsize=(8, 5))
plt.hist(turn[:, 0, 1], bins=30, alpha=0.6, label="Radar")
plt.hist(turn[:, 1, 1], bins=30, alpha=0.6, label="Kalman filter")
plt.xlabel("Error during the turn (m)")
plt.ylabel("Number of runs")
plt.legend()
plt.savefig("plots/monte_carlo.png", dpi=150)
