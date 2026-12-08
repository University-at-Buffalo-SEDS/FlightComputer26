# Integrated ground test image

The full design is in GroundStation26 `docs/integrated-ground-test.md`. This
page covers what lives in the FC.

## Build

The ground-test code is compiled only into a dedicated image. Build it with:

```sh
python3 build.py build --release --ground-test
```

It has both replay sources: the SD-card CSVs (`IGT_Enter`) and the thrust
source (`IGT_Thrust`, GS doc section 13), which flies the burn from the
stand's thrust and takes the rest of the flight from the CSVs when the card
has them. `--ground-test-thrust` is an alias of `--ground-test`.

A ground test fires the real recovery pyros at the deployment events: that
is its point. There is no dry-run (the retired `IGT_Live_Pyro` /
`IGT_Dry_Run`, compat 30/31, are refused); the arming checks, the watchdog
record and Abort are the flight's.

This passes `-DINTEGRATED_GROUND_TEST=ON`, which defines `FC_GROUND_TEST=1`.
Every other build passes OFF explicitly. A flight image contains none of the
replay code: each hook in the sources sits under `#if FC_GROUND_TEST`, and
`tests/test_ground_test.py` checks this. The flight image reports no
ground-test support, so the station refuses the IGT commands.

Sizes, Release, measured against SEDSnet 6.0.3 (main ebdb444):

| Image | FLASH | Free | RAM |
| --- | --- | --- | --- |
| flight (default) | 467,064 B (+404 B vs dev e615de3) | 7,560 B | +0 B |
| `--ground-test` | 473,152 B (−128 B vs the previous ground-test build) | 1,472 B | 198,912 B |

Since then the SEDS-SD format block (+648 B flight, +652 B ground test) and
the then flight-only SD read service (+3,400 B) were added: flight 471,192 B
(3,432 B free), `--ground-test` 473,892 B (732 B free).

Both images now link `Core/Src/zstd_compress_stub.c` in place of zstd's
compressor, which the FC never runs (`payload_compress_threshold = SIZE_MAX`
in `telemetry.c`): -27,352 B. The SD transfer v2 service (streaming, SDX
encoder, SHA-256, remount handling) then added 5,636 B to the flight image.
Release, against SEDSnet main ebdb444, on top of the card-swap remount
change (flight 472,008 B with 2,616 B free, `--ground-test` 474,256 B with
368 B free): flight 450,292 B (24,332 B free, RAM 261,352 B),
`--ground-test` 446,904 B (27,720 B free, RAM 264,460 B).

With that room the ground-test image now has the SD read service too (CMake
`FC_SD_SERVICE` is no longer forced off): the station collects the launch
file after the simulated landing as it does after a flight, and records the
`/IGT` dataset (directory 1, read-only) for the capture's provenance. See
`docs/data-pipeline.md` 8.2 for how the service and the replay share the SD
thread. Release, on dev 2e182ed (CAN link v2, SEDSnet 7 wire), against
SEDSnet main 882daa3:

| Image | FLASH | Free | RAM |
| --- | --- | --- | --- |
| flight (default) | 445,880 B | 28,744 B | 253,560 B |
| `--ground-test` (with the service, `/IGT` listing, remount reset) | 452,028 B | 22,596 B | 256,960 B |

The flight image's +404 B covers:

- the `SIM_SAMPLE` and `LAUNCH_SITE` schema entries;
- the station-set launch site (its handler and echo);
- the SD state and `FcSdRetry`;
- the compat command slots and one SD event label.

The ground-test image dropped the real-motion override, and reports CSV
problems as a reason code instead of text.

Release, against SEDSnet main, with the thrust source (dev b921036 plus
this change; slot A 465,920 B):

| Image | FLASH | Free | RAM |
| --- | --- | --- | --- |
| flight (default) | 458,132 B (+108 B: two schema entries, one compat slot) | 7,788 B | 250,188 B (+0) |
| `--ground-test` (CSV replay) | 464,544 B (+280 B) | 1,376 B | 253,588 B (+0) |
| `--ground-test-thrust` | 465,576 B | 344 B | 254,344 B |

The thrust source with the CSV replay in one image overflowed by 3.1 KB.
To make one image fit:

- FileX's fault-tolerant journal is no longer built (both images): it was
  compiled in but never enabled (no `fx_fault_tolerant_enable` call). Its
  write-through behaviour stays (`FX_FAULT_TOLERANT`, `FX_FAULT_TOLERANT_DATA`
  in `FileX/App/fx_user.h`: every file write flushes its data sectors and
  directory updates flush the FAT), so the card sees the same writes. Local
  paths (`FX_NO_LOCAL_PATH`), never used, are off too.
- Every image (flight and ground test alike) maps the ThreadX and FileX APIs
  straight to their services (`TX_DISABLE_ERROR_CHECKING` in
  `Core/Inc/tx_user.h`, `FX_DISABLE_ERROR_CHECKING` in `FileX/App/fx_user.h`;
  about 3 KB). The checks could only fire on a misuse the FC does not make:
  its ISRs call only `tx_event_flags_set` / `tx_semaphore_put` (no waits),
  the lock hooks check `__get_IPSR()` and `tx_thread_identify()` themselves,
  FileX runs only in the SD thread on static objects, and the remaining
  checks (pointers, sizes, priorities, double creation) are fixed
  configuration the first boot exercises. No caller recovers from those
  codes; the errors that matter (no memory, timeouts, not owned, media I/O)
  come from the services themselves and are still returned.

Release, against SEDSnet main d58f5eb (slot A 465,920 B):

| Image | FLASH | Free |
| --- | --- | --- |
| flight (default) | 454,372 B (−3,760 B) with the API checks; about 3 KB less without them (to be measured) | 11,548 B |
| `--ground-test` (CSV replay and thrust source) | 462,680 B | 3,240 B |

## Pieces

| File | Role |
| --- | --- |
| `Core/Src/ground_test.c`, `Core/Inc/ground_test.h` | Mode, CSV validation and parsing, rings, interpolation, gate state |
| `Core/Src/sdpipeline.c` | Calls `igt_sd_service()`: the SD task owns every IGT FileX call. The SD read service runs in the same thread and serves `/IGT` read-only as directory 1; `sd_pipeline_media_remounted()` resets both (`igt_media_remounted()`) |
| `Core/Src/sensor_dma.c` | Replaces fresh IMU/baro samples while the replay runs; the real raw rows still go to SD |
| `Core/Src/sensor_thread.c` | Replayed GPS and the rail swap; `SIM_SAMPLE` for replayed IMU/baro; real values on the normal types |
| `Core/Src/estimator_thread.c` | `SIM_SAMPLE` for estimator outputs during the replay; Landed ends it |
| `Core/Src/control_thread.c` | `IGT_Enter`, `IGT_Exit` (compat 29, 32; 30 and 31 retired); replay start at Launch acceptance |
| `Core/Src/deployment_pulse.c` | Every Stop/reset path calls `igt_stop()`; the pulses drive the real outputs in a ground test too |
| `Core/Src/fc_watchdog_recovery.c` | No checkpoint while the mode is on, so a reset cannot resume a replayed flight |
| `Core/Src/board_health.c` | BOARD_HEALTH word 14 bits 4..15 (bit 7: this is the ground-test image, sent from boot); word 6 bit 29: SD read service present; bits 30..31: SD not ready / retry pending (both images) |
| `Core/Src/sensor_thread.c` (`update_launch_site`) | `LAUNCH_SITE`: the station sets the GPS acceptance centre on the pad and the FC echoes it (both images) |
| `FileX/App/app_filex.c`, `Core/Src/sdpipeline.c` | A failed mount waits for `FcSdRetry` (compat 33) instead of spinning; SD state bits |
| `Core/Src/ground_test_thrust.c`, `Core/Inc/ground_test_thrust.h` | Thrust source (GS doc section 13): the `GT_THRUST` upload and live batches, the point-mass flight, the synthetic IMU/baro/GPS, the fallback to the predicted curve, the real-motion drop, `GT_THRUST_STATUS` |
| `Core/Src/control_thread.c` (`IGT_Thrust`) | Compat 37 (`Actionable_Decrees + 26`): enter with the thrust source, same pad gates as `IGT_Enter` |
| `Core/Src/sensor_thread.c` (`SEDS_DT_GT_THRUST`) | Station-controller admission (as `LAUNCH_SITE`), then `igt_thrust_packet()`; ground-test image only |
| `Core/Src/board_health.c` (`igt_thrust_status_poll`) | `GT_THRUST_STATUS` from the telemetry task, every 200 ms on a change, else every second |

## SD card

The CSVs go in `/IGT/` (for example `IMU0.CSV`, `BARO0.CSV`, `GPS0.CSV`). The
schema is in the GS doc, section 4. To generate or convert the files, use
GroundStation26 `tools/igt_csv.py`.
Ready-made mock flights (a 6 in, 15 ft vehicle to 10,000 ft, plus stress
variants) are in GroundStation26 `test-data/igt/`, generated by
`tools/flight_profile/generate.py`.

## Host replay through the estimator

`tools/igt_replay_host.py <folder>` replays a CSV set through the real
`ground_test.c` validation and interpolation, `kalman.c` and `estimator_thread.c`
on the host (gcc -m32, ThreadX/HAL calls stubbed, deployments to a dry-run
stub). It prints the flight states the FC would reach, the drogue and main
decisions with the estimated altitude, and the estimator's apogee and peak
velocity. `--trace` writes the estimate every cycle. Use it to check a new
CSV set or an estimator change before a ground test:

```sh
python3 tools/igt_replay_host.py ../GroundStation26/test-data/igt/nominal_10k --trace /tmp/trace.csv
```

It runs the evaluator on the board's schedule (a baro conversion every 40 ms
from `Baro_ODR_25` in `control_thread.c`, the ascent predict on the IMU just after
it, `tx_thread_sleep()` honoured),
but it does not model CPU time, sensor faults or telemetry. Those need the
native SITL (`igt_flow`, FirmwareSimulator) or the board.

## Thrust source

The full design, wire format and procedure are in the GS doc, section 13.
In the FC:

- `IGT_Thrust` (compat 37) takes the mode to `Validating` with the thrust
  source selected (`src` in `ground_test.c`). `Ready` waits for two parts:
  the SD task validates and primes the CSVs (none on the card, or no card,
  is fine: the thrust flight then has no texture; a bad set faults), and the
  telemetry task stores the station's config and predicted curve
  (`gtt_packet`, only while `Validating`, or a new session in `Ready`, which
  goes back to `Validating`) until the curve is complete. Launch from `Ready` is a compare-exchange to `Sim`, so an upload
  that arrives at the same moment cannot change the config under the flight.
- In `Sim` the replay hooks call `gtt_accl`/`gtt_gyro`/`gtt_baro`/`gtt_gps`:
  the thrust flight gives the vertical acceleration, the barometer and the
  GPS height; the CSVs, when present, give the lateral acceleration, the
  gyro and the GPS ground track, played on the same delayed timeline. The
  integrator steps at 2 ms on that timeline (FC Launch − the station's
  playback delay, 2.0 s): thrust from the live table (128 batches,
  written once each by the telemetry task and published by an atomic bit),
  a missing batch filled from the predicted curve (64 batches) aligned on
  the live ignition and scaled to the last live sample, and the predicted
  curve for good after ten missing in a row (2 s). The live ignition is the
  stream's 5 % crossing; when the ignition batches were lost and the stream
  comes back above the threshold, it is placed where the predicted curve
  first reaches that level (taking the first sample back as the crossing
  put it up to the lost batches late, and a later gap on the ramp then
  filled at up to twice the motor's thrust); the propellant burns by the predicted total impulse;
  mass by impulse fraction; drag `0.5 ρ v|v| CdA` with the drogue and main
  areas once `Parachute_Deployed` / `Parachute_Expanded` are set; the pad
  holds the vehicle until thrust exceeds its weight. RAM: about 4 KB.
- Real motion (`Sim` only): a 0.5 s per-axis low-pass of the real
  accelerometer above 3 g for 0.3 s, or the real barometer above 100 m for
  0.5 s, ends the thrust flight at once: `Fault`, reason 9, real sensors from
  then on (BOARD_HEALTH bit 8, pyros live, stays set: the outputs follow the
  real flight).
- Stop/Abort (`igt_stop` also stops the thrust source), the watchdog
  checkpoint rules and `SIM_SAMPLE` publication are the CSV replay's.
- `tests/test_ground_test_thrust.py` compiles `ground_test.c` with
  `ground_test_thrust.c` on the host: upload gates, the vacuum flight against
  the closed form, landing under the canopies, the 1 s delay, batches lost
  mid-burn filled from the prediction, fallback for good when the stream is
  late or stops (apogee within 2 % of the live flight), the ignition batches
  lost on a 1 s ramp (apogee within 1 %), no fallback for
  losses before the predicted ignition, vibration
  that must not drop it, the real-motion drop, the hang-fire end, and the
  CSV texture (lateral acceleration, gyro, GPS track) with the thrust flight.
