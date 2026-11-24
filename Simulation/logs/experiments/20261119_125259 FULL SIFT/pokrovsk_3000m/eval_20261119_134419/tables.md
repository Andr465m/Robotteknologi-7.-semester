# Results

Map Pokrovsk (UA), height 3000 m, 4.8 m plane.

## Accuracy per phase (RMSE / max [deg])

| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch | gyro only roll | vision [Hz] | NIS mean, rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C climb | 442 | 1492 | on | 2.41 / 10.27 | 2.04 / 9.68 | 8.80 / 30.45 | 0.49 / 2.95 | 0.60 / 3.97 | 10.54 / 18.86 | 1.7 | 1.12, 4 % |
| P pattern | 1008 | 2999 | on | 0.43 / 1.02 | 0.49 / 1.87 | 1.51 / 4.92 | 0.58 / 1.90 | 0.74 / 3.37 | 23.32 / 62.48 | 1.9 | 0.65, 0 % |

## Dead reckoning: horizontal position error [m]

| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |
|---|---|---|---|---|---|---|
| 1 | 441 | 15.81 | on | 229 / 310 / 450 | 362 / 340 / 364 | 2.8 / 2.30 |
| 2 | 1014 | 40.18 | on | 42 / 148 / 6005 | 24 / 103 / 384 | 14.9 / 0.95 |

## Technical requirements (report 4.3.2)

| # | requirement | measured |
|---|---|---|
| 1, 2 | IMU-only roll | RMSE 23.3 deg, max 62.5 deg with an injected roll-rate bias of 0.19 deg/s (11 deg/min) |
| 3 | Visual roll | RMSE 0.55 deg in flight |
| 4, 6 | Fused (EKF) roll | RMSE 1.38 deg, max 10.27 deg |
| 5 | Feature accuracy | disparity residual of the inliers 0.10 px (median) |
| 9 | Vision update rate | 1.8 Hz measured (camera 10 Hz), fused at 0.7 Hz |
| 11 | Altitude range | 128-3004 m flown (error per height: report/error_vs_height) |
| 12 | Processing time | 275 ms mean, 336 ms p95 per stereo pair, 100 ms between frames |
| 13 | Reject invalid measurements | NIS gate 99 % (chi2, 2 dof): 1.2 % of the fused frames rejected |
| 14 | Output for flight control | EKF at 250 Hz, published at 50 Hz |
