import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

DT = 1.0
N = 180
RANGE_NOISE = 50.0                 # m
ANGLE_NOISE = np.radians(0.2)      # 0.2 degrees, in radians
SPEED_ERROR = 300.0                # m/s
ACCEL = 5.0                        # how hard the plane might turn, m/s^2


def radar_view(x):
    """What the radar should read if the plane is at x."""
    return np.array([np.hypot(x[0], x[1]), np.arctan2(x[1], x[0])])


def radar_slope(x):
    """How range and angle change when the plane moves a little."""
    r = np.hypot(x[0], x[1])
    return np.array([[x[0] / r, x[1] / r, 0, 0],
                     [-x[1] / r**2, x[0] / r**2, 0, 0]])


class ExtendedKalmanFilter:
    def __init__(self, x, P, F, Q, R):
        self.x, self.P, self.F, self.Q, self.R = x, P, F, Q, R

    def predict(self):
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q

    def update(self, z):
        H = radar_slope(self.x)                     # the slope at our best guess
        residual = z - radar_view(self.x)             # radar - what it should read at our guess
        residual[1] = (residual[1] + np.pi) % (2 * np.pi) - np.pi
        S = H @ self.P @ H.T + self.R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ residual
        self.P = (np.eye(4) - K @ H) @ self.P


# the real flight: straight, a 90 degree turn, then straight again
truth = np.zeros((N, 4))
truth[0] = [50000.0, 20000.0, -200.0, 50.0]
for i in range(1, N):
    turn = np.radians(1.5) if 60 <= i < 120 else 0.0     # 1.5 degrees a second
    c, s = np.cos(turn * DT), np.sin(turn * DT)
    px, py, vx, vy = truth[i - 1]
    vx, vy = c * vx - s * vy, s * vx + c * vy
    truth[i] = [px + vx * DT, py + vy * DT, vx, vy]

rng = np.random.default_rng(42)
ranges = np.hypot(truth[:, 0], truth[:, 1]) + rng.normal(0, RANGE_NOISE, N)
angles = np.arctan2(truth[:, 1], truth[:, 0]) + rng.normal(0, ANGLE_NOISE, N)
radar_xy = np.column_stack([ranges * np.cos(angles), ranges * np.sin(angles)])


def run_filter(accel):
    F = np.eye(4)
    F[0, 2] = F[1, 3] = DT
    G = np.array([[DT**2 / 2, 0], [0, DT**2 / 2], [DT, 0], [0, DT]])
    Q = G @ G.T * accel**2
    R = np.diag([RANGE_NOISE**2, ANGLE_NOISE**2])
    x0 = np.array([radar_xy[0, 0], radar_xy[0, 1], 0.0, 0.0])
    P0 = np.diag([200.0**2, 200.0**2, SPEED_ERROR**2, SPEED_ERROR**2])
    ekf = ExtendedKalmanFilter(x0, P0, F, Q, R)
    track = [x0]
    for z in np.column_stack([ranges, angles])[1:]:
        ekf.predict()
        ekf.update(z)
        track.append(ekf.x)
    return np.array(track)


def error(estimate):
    return np.hypot(estimate[:, 0] - truth[:, 0], estimate[:, 1] - truth[:, 1])


def rmse(e):
    return np.sqrt(np.mean(e**2))


stiff = run_filter(0.05)
track = run_filter(ACCEL)

print("                straight   turn   after")
for name, est in [("Raw radar", radar_xy), ("Expects no turns", stiff),
                  ("Expects turns", track)]:
    e = error(est)
    print(f"{name:17s}{rmse(e[20:60]):7.1f}{rmse(e[60:120]):8.1f}{rmse(e[120:]):8.1f}  m")

fig, (left, right) = plt.subplots(1, 2, figsize=(13, 5.5))
left.plot(radar_xy[:, 0] / 1000, radar_xy[:, 1] / 1000, ".", markersize=4, label="Radar")
left.plot(truth[:, 0] / 1000, truth[:, 1] / 1000, "k:", label="Real path")
left.plot(stiff[:, 0] / 1000, stiff[:, 1] / 1000, label="Expects no turns")
left.plot(track[:, 0] / 1000, track[:, 1] / 1000, label="Expects turns")
left.set_xlabel("x (km)")
left.set_ylabel("y (km)")
left.axis("equal")
left.legend()
right.plot(error(stiff), label="Expects no turns")
right.plot(error(track), label="Expects turns")
right.axvspan(60, 120, color="gray", alpha=0.2, label="Turning")
right.set_xlabel("Scan")
right.set_ylabel("Position error (m)")
right.legend()
plt.tight_layout()
plt.savefig("plots/session4.png", dpi=150)
