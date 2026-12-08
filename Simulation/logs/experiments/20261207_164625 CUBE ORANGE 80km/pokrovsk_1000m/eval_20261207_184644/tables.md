# Results

Map Pokrovsk (UA), height 1000 m, 4.8 m plane.

## Accuracy per phase (RMSE / max [deg])

| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch | gyro only roll | vision [Hz] | NIS mean, rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C climb | 148 | 523 | on | 0.96 / 3.84 | 1.32 / 4.03 | 3.64 / 22.28 | 0.57 / 3.05 | 0.73 / 4.53 | 3.04 / 5.07 | 3.2 | 0.90, 0 % |
| P pattern | 2287 | 999 | on | 0.77 / 2.27 | 0.51 / 1.41 | 2.33 / 6.59 | 1.49 / 40.79 | 1.81 / 41.96 | 12.06 / 27.24 | 3.9 | 5.07, 4 % |

## Dead reckoning: horizontal position error [m]

| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |
|---|---|---|---|---|---|---|
| 1 | 148 | 4.88 | on | 261 / 332 / 105 | 79 / 82 / 76 | 2.2 / 1.56 |
| 2 | 2293 | 80.23 | on | 68 / 206 / 3419 | 2 / 56 / 1618 | 4.3 / 2.02 |

## Technical requirements (report 4.3.2)

| # | requirement | measured |
|---|---|---|
| 1, 2 | IMU-only roll | RMSE 12.1 deg, max 27.2 deg with an injected roll-rate bias of 0.03 deg/s (2 deg/min) |
| 3 | Visual roll | RMSE 1.46 deg in flight |
| 4, 6 | Fused (EKF) roll | RMSE 0.79 deg, max 3.84 deg |
| 5 | Feature accuracy | disparity residual of the inliers 0.10 px (median) |
| 9 | Vision update rate | 3.8 Hz measured (camera 10 Hz), fused at 0.8 Hz |
| 11 | Altitude range | 128-1002 m flown (error per height: report/error_vs_height) |
| 12 | Processing time | 232 ms mean, 291 ms p95 per stereo pair, 100 ms between frames |
| 13 | Reject invalid measurements | NIS gate 99 % (chi2, 2 dof): 3.7 % of the fused frames rejected |
| 14 | Output for flight control | EKF at 250 Hz, published at 50 Hz |
