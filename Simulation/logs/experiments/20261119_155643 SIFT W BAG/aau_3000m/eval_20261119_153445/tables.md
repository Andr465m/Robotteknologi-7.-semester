# Results

Map AAU (DK), height 3000 m, 4.8 m plane.

## Accuracy per phase (RMSE / max [deg])

| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch | gyro only roll | vision [Hz] | NIS mean, rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C climb | 450 | 1468 | on | 0.79 / 4.77 | 0.99 / 8.21 | 4.14 / 42.23 | 0.87 / 5.18 | 1.08 / 12.68 | 12.88 / 23.29 | 2.5 | 1.65, 3 % |
| P pattern | 1024 | 3000 | on | 0.60 / 1.63 | 0.77 / 2.26 | 2.59 / 7.48 | 0.70 / 2.67 | 0.90 / 3.17 | 27.12 / 62.34 | 2.6 | 1.13, 0 % |

## Dead reckoning: horizontal position error [m]

| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |
|---|---|---|---|---|---|---|
| 1 | 450 | 15.85 | on | 504 / 580 / 648 | 53 / 59 / 111 | 4.1 / 0.70 |
| 2 | 1027 | 39.54 | on | 76 / 395 / 4620 | 82 / 119 / 556 | 11.7 / 1.41 |

## Technical requirements (report 4.3.2)

| # | requirement | measured |
|---|---|---|
| 1, 2 | IMU-only roll | RMSE 27.1 deg, max 62.3 deg with an injected roll-rate bias of 0.19 deg/s (11 deg/min) |
| 3 | Visual roll | RMSE 0.75 deg in flight |
| 4, 6 | Fused (EKF) roll | RMSE 0.67 deg, max 4.77 deg |
| 5 | Feature accuracy | disparity residual of the inliers 0.11 px (median) |
| 9 | Vision update rate | 2.6 Hz measured (camera 10 Hz), fused at 0.8 Hz |
| 11 | Altitude range | 128-3002 m flown (error per height: report/error_vs_height) |
| 12 | Processing time | 262 ms mean, 300 ms p95 per stereo pair, 100 ms between frames |
| 13 | Reject invalid measurements | NIS gate 99 % (chi2, 2 dof): 1.1 % of the fused frames rejected |
| 14 | Output for flight control | EKF at 250 Hz, published at 50 Hz |
