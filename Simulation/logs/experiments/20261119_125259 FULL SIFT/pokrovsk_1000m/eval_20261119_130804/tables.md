# Results

Map Pokrovsk (UA), height 1000 m, 4.8 m plane.

## Accuracy per phase (RMSE / max [deg])

| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch | gyro only roll | vision [Hz] | NIS mean, rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C climb | 147 | 525 | on | 2.63 / 7.00 | 2.62 / 7.42 | 10.31 / 22.08 | 0.60 / 3.07 | 0.80 / 4.49 | 10.44 / 17.96 | 1.8 | 1.81, 6 % |
| P pattern | 1148 | 998 | on | 0.71 / 2.20 | 0.70 / 2.82 | 2.28 / 8.66 | 1.33 / 27.37 | 1.35 / 18.12 | 36.38 / 70.00 | 2.2 | 3.15, 3 % |

## Dead reckoning: horizontal position error [m]

| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |
|---|---|---|---|---|---|---|
| 1 | 147 | 4.86 | on | 205 / 275 / 160 | 291 / 280 / 278 | 3.3 / 5.72 |
| 2 | 1153 | 40.21 | on | 78 / 449 / 5110 | 86 / 189 / 570 | 12.7 / 1.42 |

## Technical requirements (report 4.3.2)

| # | requirement | measured |
|---|---|---|
| 1, 2 | IMU-only roll | RMSE 36.4 deg, max 70.0 deg with an injected roll-rate bias of 0.19 deg/s (11 deg/min) |
| 3 | Visual roll | RMSE 1.28 deg in flight |
| 4, 6 | Fused (EKF) roll | RMSE 1.12 deg, max 7.00 deg |
| 5 | Feature accuracy | disparity residual of the inliers 0.10 px (median) |
| 9 | Vision update rate | 2.2 Hz measured (camera 10 Hz), fused at 0.7 Hz |
| 11 | Altitude range | 128-1002 m flown (error per height: report/error_vs_height) |
| 12 | Processing time | 267 ms mean, 343 ms p95 per stereo pair, 100 ms between frames |
| 13 | Reject invalid measurements | NIS gate 99 % (chi2, 2 dof): 3.7 % of the fused frames rejected |
| 14 | Output for flight control | EKF at 250 Hz, published at 50 Hz |
