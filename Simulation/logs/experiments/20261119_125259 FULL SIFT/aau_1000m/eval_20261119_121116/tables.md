# Results

Map AAU (DK), height 1000 m, 4.8 m plane.

## Accuracy per phase (RMSE / max [deg])

| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch | gyro only roll | vision [Hz] | NIS mean, rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C climb | 154 | 503 | on | 3.20 / 11.59 | 2.88 / 12.74 | 16.19 / 51.27 | 1.18 / 5.13 | 1.45 / 8.42 | 15.17 / 24.25 | 2.0 | 7.44, 22 % |
| P pattern | 1159 | 998 | on | 1.29 / 3.18 | 1.54 / 4.86 | 7.76 / 23.01 | 1.41 / 3.73 | 1.49 / 4.55 | 31.44 / 65.95 | 2.0 | 2.06, 4 % |

## Dead reckoning: horizontal position error [m]

| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |
|---|---|---|---|---|---|---|
| 1 | 154 | 4.97 | on | 639 / 731 / 212 | 459 / 473 / 465 | 4.3 / 9.35 |
| 2 | 1174 | 40.61 | on | 57 / 285 / 6270 | 112 / 139 / 2083 | 15.4 / 5.13 |

## Technical requirements (report 4.3.2)

| # | requirement | measured |
|---|---|---|
| 1, 2 | IMU-only roll | RMSE 31.4 deg, max 65.9 deg with an injected roll-rate bias of 0.19 deg/s (11 deg/min) |
| 3 | Visual roll | RMSE 1.38 deg in flight |
| 4, 6 | Fused (EKF) roll | RMSE 1.63 deg, max 11.59 deg |
| 5 | Feature accuracy | disparity residual of the inliers 0.10 px (median) |
| 9 | Vision update rate | 2.0 Hz measured (camera 10 Hz), fused at 0.8 Hz |
| 11 | Altitude range | 128-1005 m flown (error per height: report/error_vs_height) |
| 12 | Processing time | 321 ms mean, 433 ms p95 per stereo pair, 100 ms between frames |
| 13 | Reject invalid measurements | NIS gate 99 % (chi2, 2 dof): 5.8 % of the fused frames rejected |
| 14 | Output for flight control | EKF at 250 Hz, published at 50 Hz |
