# Results

Map Pokrovsk (UA), height 2000 m, 4.8 m plane.

## Accuracy per phase (RMSE / max [deg])

| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch | gyro only roll | vision [Hz] | NIS mean, rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C climb | 293 | 1001 | on | 0.72 / 3.37 | 0.56 / 2.77 | 1.72 / 7.44 | 0.45 / 4.15 | 0.48 / 2.78 | 1.44 / 2.32 | 3.8 | 0.53, 0 % |
| P pattern | 2146 | 1999 | on | 0.53 / 1.37 | 0.40 / 1.17 | 2.39 / 6.15 | 0.63 / 5.79 | 1.05 / 35.09 | 7.97 / 21.62 | 3.9 | 0.90, 0 % |

## Dead reckoning: horizontal position error [m]

| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |
|---|---|---|---|---|---|---|
| 1 | 293 | 10.12 | on | 83 / 114 / 18 | 63 / 55 / 60 | 0.2 / 0.60 |
| 2 | 2152 | 80.27 | on | 52 / 112 / 6160 | 60 / 125 / 2308 | 7.7 / 2.88 |

## Technical requirements (report 4.3.2)

| # | requirement | measured |
|---|---|---|
| 1, 2 | IMU-only roll | RMSE 8.0 deg, max 21.6 deg with an injected roll-rate bias of 0.03 deg/s (2 deg/min) |
| 3 | Visual roll | RMSE 0.61 deg in flight |
| 4, 6 | Fused (EKF) roll | RMSE 0.56 deg, max 3.37 deg |
| 5 | Feature accuracy | disparity residual of the inliers 0.10 px (median) |
| 9 | Vision update rate | 3.9 Hz measured (camera 10 Hz), fused at 0.9 Hz |
| 11 | Altitude range | 128-2005 m flown (error per height: report/error_vs_height) |
| 12 | Processing time | 223 ms mean, 275 ms p95 per stereo pair, 100 ms between frames |
| 13 | Reject invalid measurements | NIS gate 99 % (chi2, 2 dof): 0.4 % of the fused frames rejected |
| 14 | Output for flight control | EKF at 250 Hz, published at 50 Hz |
