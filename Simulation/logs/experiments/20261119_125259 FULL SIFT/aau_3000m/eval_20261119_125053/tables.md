# Results

Map AAU (DK), height 3000 m, 4.8 m plane.

## Accuracy per phase (RMSE / max [deg])

| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch | gyro only roll | vision [Hz] | NIS mean, rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C climb | 450 | 1468 | on | 0.70 / 3.06 | 0.68 / 4.94 | 3.23 / 36.32 | 0.89 / 9.26 | 1.04 / 10.67 | 9.68 / 17.72 | 2.0 | 1.43, 3 % |
| P pattern | 1023 | 3000 | on | 0.58 / 1.56 | 0.79 / 2.45 | 2.54 / 6.58 | 0.69 / 2.53 | 0.92 / 3.26 | 15.15 / 49.06 | 1.9 | 2.27, 1 % |

## Dead reckoning: horizontal position error [m]

| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |
|---|---|---|---|---|---|---|
| 1 | 450 | 15.86 | on | 343 / 406 / 503 | 27 / 5 / 88 | 3.2 / 0.55 |
| 2 | 1028 | 40.23 | on | 65 / 523 / 6068 | 79 / 89 / 272 | 15.1 / 0.68 |

## Technical requirements (report 4.3.2)

| # | requirement | measured |
|---|---|---|
| 1, 2 | IMU-only roll | RMSE 15.1 deg, max 49.1 deg with an injected roll-rate bias of 0.19 deg/s (11 deg/min) |
| 3 | Visual roll | RMSE 0.76 deg in flight |
| 4, 6 | Fused (EKF) roll | RMSE 0.62 deg, max 3.06 deg |
| 5 | Feature accuracy | disparity residual of the inliers 0.11 px (median) |
| 9 | Vision update rate | 1.9 Hz measured (camera 10 Hz), fused at 0.8 Hz |
| 11 | Altitude range | 128-3004 m flown (error per height: report/error_vs_height) |
| 12 | Processing time | 329 ms mean, 400 ms p95 per stereo pair, 100 ms between frames |
| 13 | Reject invalid measurements | NIS gate 99 % (chi2, 2 dof): 1.5 % of the fused frames rejected |
| 14 | Output for flight control | EKF at 250 Hz, published at 50 Hz |
