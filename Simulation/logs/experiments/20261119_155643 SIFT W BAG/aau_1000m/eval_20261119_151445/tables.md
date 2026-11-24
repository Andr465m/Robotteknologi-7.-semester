# Results

Map AAU (DK), height 1000 m, 4.8 m plane.

## Accuracy per phase (RMSE / max [deg])

| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch | gyro only roll | vision [Hz] | NIS mean, rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C climb | 154 | 503 | on | 0.80 / 4.38 | 1.29 / 7.96 | 6.54 / 23.82 | 1.10 / 5.11 | 1.35 / 9.50 | 11.47 / 19.29 | 2.4 | 3.63, 9 % |
| P pattern | 1159 | 998 | on | 1.29 / 3.14 | 1.55 / 5.28 | 8.03 / 23.55 | 1.42 / 3.73 | 1.50 / 4.80 | 32.05 / 67.59 | 2.4 | 2.39, 3 % |

## Dead reckoning: horizontal position error [m]

| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |
|---|---|---|---|---|---|---|
| 1 | 154 | 4.98 | on | 167 / 195 / 192 | 137 / 130 / 117 | 3.9 / 2.34 |
| 2 | 1164 | 40.28 | on | 122 / 376 / 7040 | 114 / 135 / 2048 | 17.5 / 5.08 |

## Technical requirements (report 4.3.2)

| # | requirement | measured |
|---|---|---|
| 1, 2 | IMU-only roll | RMSE 32.1 deg, max 67.6 deg with an injected roll-rate bias of 0.19 deg/s (11 deg/min) |
| 3 | Visual roll | RMSE 1.39 deg in flight |
| 4, 6 | Fused (EKF) roll | RMSE 1.26 deg, max 4.38 deg |
| 5 | Feature accuracy | disparity residual of the inliers 0.10 px (median) |
| 9 | Vision update rate | 2.4 Hz measured (camera 10 Hz), fused at 0.8 Hz |
| 11 | Altitude range | 128-1002 m flown (error per height: report/error_vs_height) |
| 12 | Processing time | 286 ms mean, 340 ms p95 per stereo pair, 100 ms between frames |
| 13 | Reject invalid measurements | NIS gate 99 % (chi2, 2 dof): 4.2 % of the fused frames rejected |
| 14 | Output for flight control | EKF at 250 Hz, published at 50 Hz |
