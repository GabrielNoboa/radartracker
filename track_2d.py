import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

DT = 1.0
N = 120
NOISE = 50.0             # radar error in x and in y, m
SPEED_ERROR = 300.0      # how wrong the starting speed could be, m/s
ACCEL = 0.5              # how much the plane might speed up or turn, m/s^2


class KalmanFilter:
    def __init__(self, x, P, F, H, Q, R):
        self.x = x       # best guess
        self.P = P       # doubt
        self.F = F       # how the plane moves
        self.H = H       # what the radar can see
        self.Q = Q       # doubt added per prediction
        self.R = R       # radar's doubt

    def predict(self):
        self.x = self.F @ self.x                      # move the guess forward
        self.P = self.F @ self.P @ self.F.T + self.Q

    def update(self, z):
        residual = z - self.H @ self.x                    # radar - what we expected it to see
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ residual                      # old guess + gain on the residual
        self.P = (np.eye(len(self.x)) - K @ self.H) @ self.P


# the real flight: x, y, x speed, y speed
truth = np.zeros((N, 4))
truth[0] = [50000.0, 20000.0, -200.0, 50.0]
F = np.array([[1, 0, DT, 0],
              [0, 1, 0, DT],
              [0, 0, 1, 0],
              [0, 0, 0, 1]])
for i in range(1, N):
    truth[i] = F @ truth[i - 1]

rng = np.random.default_rng(42)
radar = truth[:, :2] + rng.normal(0, NOISE, (N, 2))

H = np.array([[1, 0, 0, 0],
              [0, 1, 0, 0]])
R = np.eye(2) * NOISE**2
G = np.array([[DT**2 / 2, 0], [0, DT**2 / 2], [DT, 0], [0, DT]])
Q = G @ G.T * ACCEL**2

# start at the first radar reading, with no idea of the speed
x0 = np.array([radar[0, 0], radar[0, 1], 0.0, 0.0])
P0 = np.diag([NOISE**2, NOISE**2, SPEED_ERROR**2, SPEED_ERROR**2])
kf = KalmanFilter(x0, P0, F, H, Q, R)

track = [x0]
for z in radar[1:]:
    kf.predict()
    kf.update(z)
    track.append(kf.x)
track = np.array(track)


def position_error(estimate):
    return np.hypot(estimate[:, 0] - truth[:, 0], estimate[:, 1] - truth[:, 1])


def rmse(error):
    return np.sqrt(np.mean(error**2))


print("Raw radar error:", round(rmse(position_error(radar)), 1), "m")
print("Kalman error:   ", round(rmse(position_error(track)), 1), "m")
for scan in [1, 2, 5, 20, 120]:
    print("Scan", scan, "speed guess:", track[scan - 1, 2:].round(1))

fig, (left, right) = plt.subplots(1, 2, figsize=(12, 5))
left.plot(position_error(radar), "o", markersize=3, label="Radar error")
left.plot(position_error(track), label="Kalman error")
left.set_xlabel("Scan")
left.set_ylabel("Position error (m)")
left.legend()
right.plot(track[:, 2], label="x speed guess")
right.plot(track[:, 3], label="y speed guess")
right.axhline(-200, color="black", linestyle=":", label="True speeds")
right.axhline(50, color="black", linestyle=":")
right.set_xlabel("Scan")
right.set_ylabel("Speed (m/s)")
right.legend()
plt.tight_layout()
plt.savefig("plots/session3.png", dpi=150)
