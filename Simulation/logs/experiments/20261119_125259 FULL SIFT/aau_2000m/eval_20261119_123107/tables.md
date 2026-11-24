# Results

Map AAU (DK), height 2000 m, 4.8 m plane.

## Accuracy per phase (RMSE / max [deg])

| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch | gyro only roll | vision [Hz] | NIS mean, rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C climb | 300 | 981 | on | 0.75 / 3.01 | 0.66 / 2.07 | 2.88 / 20.84 | 0.99 / 4.25 | 1.16 / 7.39 | 7.21 / 13.47 | 2.0 | 1.65, 3 % |
| P pattern | 1090 | 1997 | on | 0.85 / 2.10 | 1.09 / 3.24 | 3.58 / 10.78 | 0.96 / 2.77 | 1.10 / 3.86 | 24.17 / 59.73 | 2.0 | 1.62, 0 % |

## Dead reckoning: horizontal position error [m]

| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |
|---|---|---|---|---|---|---|
| 1 | 300 | 10.17 | on | 267 / 319 / 103 | 60 / 83 / 138 | 1.0 / 1.35 |
| 2 | 1096 | 40.08 | on | 51 / 381 / 7123 | 53 / 74 / 407 | 17.8 / 1.02 |

## Technical requirements (report 4.3.2)

| # | requirement | measured |
|---|---|---|
| 1, 2 | IMU-only roll | RMSE 24.2 deg, max 59.7 deg with an injected roll-rate bias of 0.19 deg/s (11 deg/min) |
| 3 | Visual roll | RMSE 0.96 deg in flight |
| 4, 6 | Fused (EKF) roll | RMSE 0.83 deg, max 3.01 deg |
| 5 | Feature accuracy | disparity residual of the inliers 0.11 px (median) |
| 9 | Vision update rate | 2.0 Hz measured (camera 10 Hz), fused at 0.8 Hz |
| 11 | Altitude range | 128-2004 m flown (error per height: report/error_vs_height) |
| 12 | Processing time | 329 ms mean, 415 ms p95 per stereo pair, 100 ms between frames |
| 13 | Reject invalid measurements | NIS gate 99 % (chi2, 2 dof): 1.1 % of the fused frames rejected |
| 14 | Output for flight control | EKF at 250 Hz, published at 50 Hz |
