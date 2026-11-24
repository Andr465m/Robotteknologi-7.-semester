# Results

Map Pokrovsk (UA), height 2000 m, 4.8 m plane.

## Accuracy per phase (RMSE / max [deg])

| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch | gyro only roll | vision [Hz] | NIS mean, rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C climb | 292 | 1004 | on | 0.71 / 4.14 | 0.40 / 1.95 | 2.08 / 12.36 | 0.52 / 3.77 | 0.56 / 2.95 | 7.73 / 14.41 | 2.0 | 0.47, 0 % |
| P pattern | 1074 | 1997 | on | 0.52 / 1.54 | 0.48 / 1.56 | 1.39 / 3.88 | 0.60 / 2.78 | 0.63 / 5.64 | 25.82 / 63.23 | 2.2 | 0.45, 0 % |

## Dead reckoning: horizontal position error [m]

| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |
|---|---|---|---|---|---|---|
| 1 | 292 | 10.09 | on | 114 / 158 / 211 | 65 / 69 / 63 | 2.1 / 0.62 |
| 2 | 1078 | 39.83 | on | 154 / 401 / 6273 | 3 / 25 / 501 | 15.8 / 1.26 |

## Technical requirements (report 4.3.2)

| # | requirement | measured |
|---|---|---|
| 1, 2 | IMU-only roll | RMSE 25.8 deg, max 63.2 deg with an injected roll-rate bias of 0.19 deg/s (11 deg/min) |
| 3 | Visual roll | RMSE 0.58 deg in flight |
| 4, 6 | Fused (EKF) roll | RMSE 0.57 deg, max 4.14 deg |
| 5 | Feature accuracy | disparity residual of the inliers 0.10 px (median) |
| 9 | Vision update rate | 2.1 Hz measured (camera 10 Hz), fused at 0.8 Hz |
| 11 | Altitude range | 129-2002 m flown (error per height: report/error_vs_height) |
| 12 | Processing time | 277 ms mean, 348 ms p95 per stereo pair, 100 ms between frames |
| 13 | Reject invalid measurements | NIS gate 99 % (chi2, 2 dof): 0.4 % of the fused frames rejected |
| 14 | Output for flight control | EKF at 250 Hz, published at 50 Hz |
