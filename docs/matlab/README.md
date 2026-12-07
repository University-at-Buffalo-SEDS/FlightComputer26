# FC Kalman filters in MATLAB

These scripts copy the flight computer's two estimators so they can be studied, reviewed and changed. They follow `Core/Src/kalman.c` and `Core/Src/estimator_thread.c` closely; the parameters come from `fcconfig.h`. The maths is explained in `docs/gps-nav-and-fc-estimator.pdf`.

| File | What it is |
|---|---|
| `fc_filter_params.m` | Every filter constant, with the firmware name of each |
| `ascent_ekf_predict.m` | Ascent EKF prediction: quaternion, vertical acceleration, covariance |
| `ascent_ekf_baro_update.m` | Ascent barometer update |
| `descent_kf_predict.m` | Descent prediction, with the IMU acceleration as its input and a bias state |
| `descent_kf_update.m` | Descent position update (GPS position, baro or GPS altitude) |
| `kf_scalar_update.m` | Gated single-state update (GPS velocity, GPS altitude) |
| `history_at.m` | The estimate at a GPS fix's epoch, for delayed innovations |
| `quat_from_accel.m` | Initial attitude from the pad's specific force |
| `run_fc_filters.m` | Both filters, the sensor fallbacks and the flight states, run over recorded inputs |
| `load_fc_inputs.m` | Reads a sensor-input CSV |
| `example_fc_filters.m` | Runs `data/` and plots the model against the firmware and the truth |

Every sensor reading is an input variable: specific force, body rates, barometer altitude, GPS altitude, GPS vertical velocity, and its reported accuracies. Change a column of the input file, or build the input struct yourself, to test a sensor or failure case. `run_fc_filters.m` lists what it leaves out: the plausibility checks on bad-but-present samples, the backup timers and the dead-reckoning descent model.

Works in MATLAB R2016b or later, and in GNU Octave.
