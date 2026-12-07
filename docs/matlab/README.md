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
| `fc_flight_states.m` | The flight state machine (Launch to Landed) |
| `validate_against_firmware.m` | Runs the model on a replay's inputs and compares it with the firmware's output on the same inputs |

Every sensor reading is an input variable: specific force, body rates, barometer altitude, GPS altitude, GPS vertical velocity, and its reported accuracies. Change a column of the input file, or build the input struct yourself, to test a sensor or failure case. `run_fc_filters.m` lists what it leaves out: the plausibility checks on bad-but-present samples, the backup timers and the dead-reckoning descent model.

## Checked against the firmware

`validate_against_firmware` was run in GNU Octave 11.3. It compared these files with the firmware's estimator, built for the host by `tools/igt_replay_host.py`, on the same inputs: the nominal 10 km flight, with sensors taken out from the given time.

| Case | Flight-state times | Climb altitude, RMS (max) | Descent altitude, RMS (max) |
|---|---|---|---|
| All working (`data/`) | identical | 0.000 m (0.001) | 0.000 m (0.007) |
| Barometer out from 45 s | identical | 0.000 m (0.001) | 1.0 m (7.9) |
| Barometer and GPS out from 45 s | identical | 0.000 m (0.001) | 0.14 m (0.18) |
| Barometer out from liftoff | identical | 5.5 m (43) | 1.0 m (7.9) |
| IMU out from liftoff | identical | 0.007 m (0.22) | 0.000 m (0.001) |
| IMU and barometer out from liftoff | identical up to the main (+0.08 s); Landed 4.7 s later | 6.0 m (135) | 1.0 m (7.9) |

The differences with sensors out come from the firmware's plausibility logic, which the model leaves out. When the barometer turns implausible, the firmware re-seats the climb filter on the IMU-only track from the last clean barometer step; the model does not, so it runs about 5 m apart until late Coast, when GPS altitude pulls both back. The rest comes from where the estimator's 40 ms timeouts fall. The firmware runs in single precision and the model in double.

Works in MATLAB R2016b or later, and in GNU Octave.
