# Results

Map AAU (DK), height 1000 m, 4.8 m plane.

## Accuracy per phase (RMSE / max [deg])

| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch | gyro only roll | vision [Hz] | NIS mean, rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C climb | 155 | 503 | on | 3.25 / 16.73 | 2.06 / 10.88 | 15.82 / 51.17 | 1.22 / 12.98 | 1.40 / 8.69 | 10.21 / 14.85 | 4.1 | 6.12, 10 % |
| P pattern | 2313 | 999 | on | 1.03 / 3.29 | 1.14 / 4.29 | 3.41 / 14.12 | 1.18 / 3.71 | 1.29 / 5.03 | 10.49 / 22.92 | 3.9 | 2.21, 4 % |

## Dead reckoning: horizontal position error [m]

| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |
|---|---|---|---|---|---|---|
| 1 | 155 | 5.00 | on | 545 / 595 / 154 | 356 / 339 / 354 | 3.1 / 7.08 |
| 2 | 2316 | 80.16 | on | 115 / 331 / 1920 | 70 / 177 / 1267 | 2.4 / 1.58 |

## Technical requirements (report 4.3.2)

| # | requirement | measured |
|---|---|---|
| 1, 2 | IMU-only roll | RMSE 10.5 deg, max 22.9 deg with an injected roll-rate bias of 0.03 deg/s (2 deg/min) |
| 3 | Visual roll | RMSE 1.18 deg in flight |
| 4, 6 | Fused (EKF) roll | RMSE 1.29 deg, max 16.73 deg |
| 5 | Feature accuracy | disparity residual of the inliers 0.10 px (median) |
| 9 | Vision update rate | 3.9 Hz measured (camera 10 Hz), fused at 0.9 Hz |
| 11 | Altitude range | 128-1004 m flown (error per height: report/error_vs_height) |
| 12 | Processing time | 243 ms mean, 278 ms p95 per stereo pair, 100 ms between frames |
| 13 | Reject invalid measurements | NIS gate 99 % (chi2, 2 dof): 4.7 % of the fused frames rejected |
| 14 | Output for flight control | EKF at 250 Hz, published at 50 Hz |
