# FC hardware watchdog and autonomous recovery

Build with `./build.py build --release`; the watchdog is enabled by default
(`-DENABLE_BOARD_WATCHDOG=ON` in CMake). Use `--no-watchdog` for diagnostics.
The build script explicitly configures ON/OFF to prevent stale cache settings. ThreadX still schedules the firmware; this feature is
board-owned and changes no SEDSnet code.

The independent IWDG has a nominal 16.384 second deadline (LSI / 256, reload
2047). A feed requires fresh progress from network service (when enabled), the
command worker, acquisition, and evaluation, plus at least 250 ms of scheduler
progress. Preflight acquisition checks in for the dormant evaluation task;
during descent evaluation runs in acquisition. An evaluation abort (break-up
detector) also exempts the dormant evaluator. SysTick never feeds the watchdog.

## Flight restart

Completed estimator cycles and initial flight entry commit an allocation-free,
two-slot CRC-checked RAM checkpoint. A temporary ThreadX preemption threshold
protects each write from task termination; CAN and pulse interrupts remain
enabled during CRC work. It holds internal flight phase/history,
confidence/statistics, quaternion and Kalman covariance/model arrays, runtime
configuration, launch pressure/altitude baseline, GPS rail origin, and timers.
It does not retain RTOS objects, locks, pending commands, pointers to transient
buffers, or sensor DMA state. Matrix pointers are rebound to static arrays.

A watchdog reset resumes autonomously only when the retained record matches
a CRC of this full firmware image, passes CRC/layout and semantic validation, and has a valid
deployment journal and a reset gap of at most 60 seconds. RAM is in a NOLOAD
section outside startup's BSS zeroing, with a dedicated noncacheable MPU
region so journal/checkpoint writes cannot remain in a write-back cache. Rebuilding firmware invalidates old records;
this is warm-reset recovery, not power-loss persistence. Power/brownout resets
start normally and do not restore flight records.

The board reserves RTC binary mode on LSI / 32 (nominal 1 kHz) to measure elapsed
time across reset. Existing non-LSI RTC ownership is refused rather than resetting
someone else's backup domain. Flight timer ages advance across the measured gap;
estimator sample timers restart after sensors initialize, successive-sample
confidence clears, and the FSM waits for an entire fresh state history. GPS is
marked unavailable until new reports arrive, so no stale IMU sample
is integrated across the outage. LSI tolerance applies to gap timing. Network UTC
is independent of this counter.

Recovered flight bypasses preflight/postinit and ignition requests. Barometer
initialization retains launch pressure. Deployment attempts are committed to a
separate two-slot journal before GPIO assertion, so a reset between an output
pulse and the next estimator checkpoint cannot replay it. Both outputs initialize
low; a partially completed pulse is not resumed. Deployment history advances the
restored flight phase when necessary. Repeated ordinary deployment commands do
not repeat a completed pulse; the explicit force/test path retains its prior role.

Missing/corrupt/stale records or a failed recovery clock inhibit launch and
actuation after a watchdog reset. Debug globals report rejection, resume, gap,
checkpoint count, reset flags, and missing progress bits. Recovery from that
inhibited condition requires inspection and a normal power restart; there is no
silent fallback to another ignition attempt.

## Power loss during a store write

During the boot phase (from `persistent_store_boot_begin` until
`persistent_store_runtime_start`, while MAIN is the only store user) every
`persistent_store_init()` first undoes a store write that a power loss cut off
(`launchcore_persist_repair_interrupted_strict` in `Core/Src/persistent_store.c`):
an interrupted provisioning, an interrupted compaction or a torn last record.
The first call is in `persistent_store_boot_begin`, before the boot identity
and the controls are checked; the boot-time callers after it
(`board_recovery_boot.c`, `board_recovery_floor.c`, `av_bay_underglow.c`,
`flight_buzzer.c`, `flight_state_cache.c`) run it again, which changes nothing
on a healthy store. After the boot phase `persistent_store_init()` only checks.
Every value a write reported as stored stays; the value being written is the
old or the new one; a store that was never provisioned starts as a new part
(boot identity 1), as before. Without this the FC refused every
FLIGHT_COMMAND after such a power loss until the store was erased.

A boot-time store write that fails without a power loss (a program or verify
error) can also leave a torn record. The failed write already turned the
controls off, so they stay off for that boot unless a later write of a
critical key succeeds and the full control checks pass again. The next
boot-phase `persistent_store_init()` (later in the same boot, or at the next
start) undoes the torn record.

Damage no interrupted write leaves (a damaged record followed by more data, a
damaged header, equal generations, read errors) is not changed and is still
refused: the controls stay off and `g_persistent_store_errors` counts it. The
reason is kept in RAM for the debugger and simulator probes:

- `g_persistent_store_boot_health` is the LaunchCore strict health after the
  repair of the LAST boot-phase `persistent_store_init()` (1 virgin, 2 healthy,
  3 corrupt, 4 ambiguous, 0 unknown/read error). A store that stays refused
  reads 3, 4 or 0; a repaired store reads 1 or 2.
- `g_persistent_store_repairs` is 1 when any boot-phase call this boot repaired
  the store; it is never cleared until the next restart.

Nothing reports these over the network yet.

One rollback is possible in theory: a record that was written completely but
later fails its CRC, with only erased flash after it, looks exactly like a
torn append, so the repair drops it and the key reads its previous value. On
the STM32H5 a changed flash word fails the ECC check instead of reading back
as a valid but wrong value, so this is practically unreachable.

Each boot-phase `persistent_store_init()` on a healthy store costs one strict
probe, as before; the repair writes only when it finds an interrupted write.
`tests/test_store_power_loss.py` runs the production store code over the
LaunchCore journal on a model of the 16-byte-programmed store, cutting power
at every program unit and erase. It does not model the flash ECC of a
half-programmed quadword; on the STM32H5 a read of one can raise NMI, which
still blinks forever in `NMI_Handler` before the watchdog starts.

- [ ] Bench, no gas, no igniter: remove all power (also USB and the debug
  probe) within the first second after power-up, 100 times at varied moments.
  After each, the FC must come up, answer on CAN and accept a FLIGHT_COMMAND.

## Installation and validation

Install the matching bootloader before enabling IWDG. It continues running across
a warm reset; the board bootloader services it during initialization, storage
operations, and application handoff. Use a wired factory image for bootloader
updates. An old bootloader may reset repeatedly before reaching the application.

Native tests exercise all resumable flight phases, CRC corruption, interrupted
checkpoint writes, deployment-before-checkpoint recovery, journal corruption,
wrong firmware, stale/missing records, semantic invalidity, RTC wrap/failure,
power reset, missing task progress, and frozen scheduler time. These tests and
successful builds do not qualify autonomous recovery for flight. Bench-test real
watchdog resets in each phase with outputs isolated, verify RTC and reset-cause
retention through LaunchCore, then test sensor reacquisition and pulse behavior.
A 16-second interruption can be material during flight even when state recovery
works; use measured hardware timing to choose a shorter deadline before flight.
