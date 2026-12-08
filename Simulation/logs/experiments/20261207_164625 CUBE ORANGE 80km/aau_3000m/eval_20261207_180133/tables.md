# Results

Map AAU (DK), height 3000 m, 4.8 m plane.

## Accuracy per phase (RMSE / max [deg])

| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch | gyro only roll | vision [Hz] | NIS mean, rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C climb | 451 | 1467 | on | 3.08 / 23.40 | 1.71 / 11.74 | 18.29 / 70.05 | 0.88 / 6.04 | 1.05 / 11.20 | 11.92 / 17.31 | 3.7 | 5.56, 8 % |
| P pattern | 2044 | 3000 | on | 0.52 / 1.64 | 0.58 / 1.60 | 2.27 / 7.95 | 0.61 / 2.90 | 0.88 / 3.16 | 10.14 / 15.98 | 3.5 | 0.93, 0 % |

## Dead reckoning: horizontal position error [m]

| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |
|---|---|---|---|---|---|---|
| 1 | 451 | 15.88 | on | 718 / 782 / 744 | 737 / 719 / 732 | 4.7 / 4.61 |
| 2 | 2047 | 80.20 | on | 22 / 149 / 6929 | 32 / 68 / 945 | 8.6 / 1.18 |

## Technical requirements (report 4.3.2)

| # | requirement | measured |
|---|---|---|
| 1, 2 | IMU-only roll | RMSE 11.9 deg, max 17.3 deg with an injected roll-rate bias of 0.03 deg/s (2 deg/min) |
| 3 | Visual roll | RMSE 0.67 deg in flight |
| 4, 6 | Fused (EKF) roll | RMSE 1.39 deg, max 23.40 deg |
| 5 | Feature accuracy | disparity residual of the inliers 0.11 px (median) |
| 9 | Vision update rate | 3.6 Hz measured (camera 10 Hz), fused at 0.9 Hz |
| 11 | Altitude range | 128-3006 m flown (error per height: report/error_vs_height) |
| 12 | Processing time | 269 ms mean, 333 ms p95 per stereo pair, 100 ms between frames |
| 13 | Reject invalid measurements | NIS gate 99 % (chi2, 2 dof): 1.7 % of the fused frames rejected |
| 14 | Output for flight control | EKF at 250 Hz, published at 50 Hz |
