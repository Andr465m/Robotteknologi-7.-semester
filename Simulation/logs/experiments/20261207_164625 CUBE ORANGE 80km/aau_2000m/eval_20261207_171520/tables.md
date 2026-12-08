# Results

Map AAU (DK), height 2000 m, 4.8 m plane.

## Accuracy per phase (RMSE / max [deg])

| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch | gyro only roll | vision [Hz] | NIS mean, rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C climb | 301 | 976 | on | 2.74 / 15.65 | 1.99 / 11.28 | 12.00 / 53.79 | 0.97 / 6.10 | 1.14 / 7.08 | 11.19 / 16.87 | 3.5 | 3.98, 7 % |
| P pattern | 2171 | 1999 | on | 0.78 / 2.28 | 0.70 / 1.93 | 2.29 / 6.70 | 0.78 / 2.78 | 1.00 / 3.98 | 6.04 / 15.14 | 3.1 | 1.09, 0 % |

## Dead reckoning: horizontal position error [m]

| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |
|---|---|---|---|---|---|---|
| 1 | 301 | 10.20 | on | 638 / 730 / 118 | 350 / 339 / 345 | 1.2 / 3.39 |
| 2 | 2174 | 80.20 | on | 19 / 60 / 6769 | 32 / 40 / 1182 | 8.4 / 1.47 |

## Technical requirements (report 4.3.2)

| # | requirement | measured |
|---|---|---|
| 1, 2 | IMU-only roll | RMSE 11.2 deg, max 16.9 deg with an injected roll-rate bias of 0.03 deg/s (2 deg/min) |
| 3 | Visual roll | RMSE 0.81 deg in flight |
| 4, 6 | Fused (EKF) roll | RMSE 1.20 deg, max 15.65 deg |
| 5 | Feature accuracy | disparity residual of the inliers 0.11 px (median) |
| 9 | Vision update rate | 3.2 Hz measured (camera 10 Hz), fused at 0.8 Hz |
| 11 | Altitude range | 127-2003 m flown (error per height: report/error_vs_height) |
| 12 | Processing time | 264 ms mean, 314 ms p95 per stereo pair, 100 ms between frames |
| 13 | Reject invalid measurements | NIS gate 99 % (chi2, 2 dof): 1.1 % of the fused frames rejected |
| 14 | Output for flight control | EKF at 250 Hz, published at 50 Hz |
