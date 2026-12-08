# Results

Map Pokrovsk (UA), height 3000 m, 4.8 m plane.

## Accuracy per phase (RMSE / max [deg])

| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch | gyro only roll | vision [Hz] | NIS mean, rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C climb | 443 | 1488 | on | 0.68 / 3.59 | 0.63 / 3.34 | 1.19 / 10.64 | 0.49 / 3.72 | 0.60 / 3.01 | 2.51 / 4.61 | 3.9 | 0.72, 1 % |
| P pattern | 2014 | 3000 | on | 0.44 / 1.31 | 0.32 / 1.22 | 2.39 / 6.54 | 0.62 / 2.96 | 0.81 / 4.75 | 5.47 / 15.30 | 4.0 | 0.93, 1 % |

## Dead reckoning: horizontal position error [m]

| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |
|---|---|---|---|---|---|---|
| 1 | 443 | 15.87 | on | 30 / 32 / 157 | 40 / 39 / 34 | 1.0 / 0.22 |
| 2 | 2019 | 80.22 | on | 25 / 69 / 2310 | 9 / 14 / 1870 | 2.9 / 2.33 |

## Technical requirements (report 4.3.2)

| # | requirement | measured |
|---|---|---|
| 1, 2 | IMU-only roll | RMSE 5.5 deg, max 15.3 deg with an injected roll-rate bias of 0.03 deg/s (2 deg/min) |
| 3 | Visual roll | RMSE 0.60 deg in flight |
| 4, 6 | Fused (EKF) roll | RMSE 0.49 deg, max 3.59 deg |
| 5 | Feature accuracy | disparity residual of the inliers 0.10 px (median) |
| 9 | Vision update rate | 4.0 Hz measured (camera 10 Hz), fused at 0.9 Hz |
| 11 | Altitude range | 127-3004 m flown (error per height: report/error_vs_height) |
| 12 | Processing time | 204 ms mean, 243 ms p95 per stereo pair, 100 ms between frames |
| 13 | Reject invalid measurements | NIS gate 99 % (chi2, 2 dof): 0.7 % of the fused frames rejected |
| 14 | Output for flight control | EKF at 250 Hz, published at 50 Hz |
