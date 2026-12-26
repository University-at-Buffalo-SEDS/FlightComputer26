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

Only an admitted flight writes checkpoints: one the station's Launch started,
or the verified resume of one (`fc_recovery_flight_is_admitted()`). An
operator Kalman start (the bench's HITL evaluation) or any other internal
Launch writes none, in every build, so a watchdog reset during or after one
resumes nothing and nothing fires on the bench.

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

A resume must also match the live sensors before it can act
(`Core/Inc/resume_check.h`). Until it does, the FSM and the 30 s drogue timer
are held and no checkpoint is written. The first 25 fresh barometer altitudes
after the boot (about 1 s, at least 600 ms), each with the accelerometer
sample when a fresh one arrived since the previous barometer sample (a
stopped IMU keeps its last value, which does not count), are fitted with a
quadratic. The live altitude `h_l` and
velocity `v_l` at the window's middle, `T` seconds after the checkpoint, are
compared with the restored newest altitude `h`, velocity `v` and phase, with
`T+ = 1.1 T + 0.5 s`:

- altitude: `h_l >= h + (the most it can fall in T+: gravity from min(v, 0),
  never faster than VMAX) - 30 m`; from Coast on also
  `h_l <= h + max(v, 0)^2 / 2g + 30 m` (no climb above the ballistic apogee);
- velocity: `v_l >= max(min(v, 0) - g T+, -VMAX) - 5 m/s`; from Coast on
  also `v_l <= max(v, 0) + 5 m/s`;
- VMAX, the fastest fall: from Coast on the drag-free speed the saved state's
  energy gives at the ground, `sqrt(v^2 + 2g (max(h, 0) + 30 m))`, so a
  nose-down fall after a failed drogue is never refused for its speed;
  before Coast (thrust possibly left) 420 m/s, the drag-free fall from 9 km,
  above any apogee this airframe reaches (a saved state with |v| above
  420 m/s or |h| above 9 km is refused outright, `RESUME_CHECK_FIT`);
- in the air (Launch to Reefing), the accelerometer is required (at least 10
  samples in the window) and the vehicle must not sit still: every magnitude
  within 0.1 g of 1 g with each axis within 0.1 g (max - min) is still, and
  before Apogee so is a mean magnitude within 0.25 g of 1 g (no canopy holds
  it there). A still IMU is excused only by `|v_l| >= 15 m/s`. And
  `|v_l| < 4 m/s` (only the apogee, in the air) needs a mean magnitude of at
  most 0.5 g (free fall). Armed, Landed and Recovery may sit still.

At a real watchdog gap (at least about 16 s, the IWDG deadline) the
altitude floor and the velocity floor allow a fall of thousands of metres;
they refuse mainly a live state far above the saved one or climbing after
Coast. Telling a still bench or pad from a flight is the accelerometer
condition's work, which does not weaken with the gap.

These pass a genuine reset at any phase with gaps up to 60 s, with the FC
dark through the gap (`tests/test_resume_check.py`, a modelled flight). A
still bench or pad at any live altitude offset, with barometer noise up to
2 m, gusts up to 5 m (60 Pa) and drift, never passes; neither does a vehicle
carried by hand with barometer noise up to 0.5 m. A resume under a main
with a steady, swing-free canopy may be refused; nothing is left to fire
then. No window within 3 s of the first evaluation pass, or any failed
condition, rejects the resume as if the boot had refused it: no automatic
deployment or checkpoint, the resumed evaluation stops, and the operator's
Deploy and Expand still work. The checkpoints are discarded, so a second
watchdog reset within the 60 s does not resume the refused flight. The
restored phase and state are left as they were (`g_fc_watchdog_resume_check`
reports why: `RESUME_CHECK_NO_BARO` when no fresh barometer sample arrived
at all, `RESUME_CHECK_TIMEOUT` when some did).

**A refused resume means no automatic pyro at all**, the 30 s backup drogue
timer included, whatever the reason (a mismatch, the timeout, or a dead or
stuck barometer, `RESUME_CHECK_NO_BARO`). This is Rylan's decision of
2026-12-26: the vehicle's independent backup altimeter covers a refused
resume, together with the operator's Deploy and Expand, while a timer
running on a state the sensors did not confirm might fire early, which is
catastrophic. No automatic fallback is to be added to `resume_decided()`.

**The airframe envelope (420 m/s, 9 km) must be revisited, or made a
per-airframe config, before these electronics fly on a higher-performance
vehicle.** The current motor cannot reach 9 km; a vehicle that can would
have genuine resumes refused, and so no automatic pyro
(`RESUME_CHECK_VMAX_POWERED_MPS` and `RESUME_CHECK_HMAX_M` in
`Core/Inc/resume_check.h`).

Recovered flight bypasses preflight/postinit and ignition requests. Barometer
initialization retains launch pressure. Deployment attempts are committed to a
separate two-slot journal before GPIO assertion, so a reset between an output
pulse and the next estimator checkpoint cannot replay it. Both outputs initialize
low; a partially completed pulse is not resumed. Deployment history advances the
restored flight phase when necessary. Repeated ordinary deployment commands do
not repeat a completed pulse; the explicit force/test path retains its prior role.

An accepted record resumes the flight and its automatic deployment whatever
the persistent store's state: a rejected, corrupt or not-yet-ready store does
not refuse it (`fc_recovery_restore_admitted_flight()`). A resume at Coast
that finds the rocket already falling goes to Apogee and fires the drogue
once. Only the explicit holds refuse a resume: a wired monitor session, a
commissioning marker, a manual Stop, a reset inhibit, or an operator Stop
seal in the retained RAM. Once admitted, a later store failure does not
inhibit deployment either, the same as after a station Launch. On a boot
without an admitted resume, the store still gates Postinit and Launch;
Kalman stop and OTA reset stay refused for any admitted flight.

A commissioning marker restored at boot still refuses the resume, even when
the store it came from is damaged. That choice is open; to flip it, build
with `-DFC_COMMISSIONING_MARKER_BLOCKS_RESUME=0`. The resume then drops the
hold that boot restored from a marker when the store is not recovery-ready.
A marker in a healthy store and every other hold still refuse.
`tests/test_resume_without_store.py` covers both settings.

Missing/corrupt/stale records or a failed recovery clock inhibit launch and
actuation after a watchdog reset. Debug globals report rejection, resume, gap,
checkpoint count, reset flags, and missing progress bits. Recovery from that
inhibited condition requires inspection and a normal power restart; there is no
silent fallback to another ignition attempt.

## Store compaction on the pad

A store write that finds the active 8 KiB bank full compacts first: it erases
the other bank and copies the live records there, and the erase stalls code
fetches from that flash bank. Before this, that could happen on any write,
including the flight-state writes after Launch. Now the telemetry thread (the
runtime store user) calls `pad_compact_on_state()` (`Core/Src/pad_compact.c`)
on every loop pass with the FC state and the network FLIGHT_STATE. On the
first pass that sees the FC enter Postinit, or the network state enter Fill
or Armed (each scrub back to Fill or Idle and each new Armed included), it
calls `persistent_store_reserve()` and so LaunchCore's
`launchcore_persist_reserve_strict()`: when fewer than
`PAD_COMPACT_BUDGET_BYTES` are free it compacts there, on the pad. The FC does
not re-enter Postinit on a scrub, so with the Postinit trigger alone the
flight-state and underglow writes of a few scrubs could use up the room and
move the next compaction into flight; the Fill and Armed triggers check again
before each new Armed. The budget is twice the store writes possible from
there on (the flight state for each of the nine states after Postinit, the
buzzer and underglow settings, the recovery floor and boot generation; 960 B),
so none of them compacts in flight. It never runs once the FC has been past
Armed, until the next reset: an operator Kalman stop that returns the FC to
Postinit in flight (`fc_recovery_control_kf_stopped`) does not run it. Only
the telemetry thread runs it; the control thread only changes the flight
state. A failure is counted (`g_pad_compact_failures`,
`g_pad_compact_status`) and sent as an error log message; it changes nothing
else: Postinit, Armed and Launch are neither blocked nor delayed. The
reserve's result does not change store readiness (`persistent_store_reserve`
does not go through `result()`). Taking and releasing the store mutex is the
same as for every store call (`persistent_store_enter`/`leave`): a call from an
interrupt or outside the runtime phase, or a mutex wait that is aborted or
fails, marks the store faulted or clears its readiness. The telemetry-thread
check runs first and the telemetry thread only runs in the runtime phase, so
that is not reachable from here. The
compaction is the journaled one every write uses (commit word last), so a
power cut in it is undone by the boot repair below. `tests/test_pad_compact.py`
runs the real module on the pinned LaunchCore store with the FC's geometry:
the flight's writes erase on a nearly full store without the reserve and
erase nothing after it; five scrubs after Postinit move a compaction into
flight with the Postinit trigger alone and not with the Fill/Armed triggers;
nothing runs after Launch. Release application with it: 456,736 B of 465,920
(bootloader unchanged).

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
old or the new one. Without this the FC refused every FLIGHT_COMMAND after
such a power loss until the store was erased.

A bank that holds no journal commit (an interrupted provisioning, or bytes an
older layout left there) is erased without being refused, as on the Valve and
Actuator boards. With no committed bank left the store is VIRGIN, and the boot
provisions boot identity 1 exactly like a new part: there is no stored value
to keep, and none is invented. Only `g_persistent_store_repairs` (1) shows
that it happened; the FC does not report it over the network.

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
at every program unit and erase.

### A half-programmed flash word (ECC)

A power loss while the H5 programs a 16-byte flash word can leave one whose
ECC no longer matches. Reading it sets `FLASH_ECCDETR.ECCD` and raises NMI.
`NMI_Handler` used to blink forever, and before the watchdog starts (and on a
cold start the IWDG is not running) nothing ended that: the FC was dead.

- Every store read in the application goes through
  `Bootloader/storage_internal_flash.c` one flash word at a time, with
  interrupts off for that word (well under a microsecond). It first reads
  another store word (so the word is not served from the flash read buffer),
  clears `ECCC`/`ECCD` (a new error is recorded only while both are clear),
  then reads the word. `NMI_Handler` first asks `storage_ecc_fault()`: a
  double error in user flash (`FLASH_ECCDETR` without the OTP, OBK, system or
  high-cycle data area bits) while a store word is read is cleared and the
  handler returns. The word then reads as zero, so LaunchCore sees damage: a
  torn record or an uncommitted bank is repaired as above, other damage is
  refused. The reported address is not required to match: if the silicon
  reported `ADDR_ECC` in another format than expected (bank 2 word index, as
  in `HAL_FLASHEx_GetEccInfo`), requiring it would turn a store fault into a
  reset loop at a cold start, or a 16 s IWDG loop after an in-flight reset
  that loses the resume. A double error at another address during the read
  (a code fetch in the window) is counted in `g_store_ecc_addr_mismatch` and
  also read as store damage; a lasting double error in code flash loops
  whatever the handler does, so this choice can only rescue the store case. A
  double error outside user flash, or one outside a store read, takes the
  normal NMI path below. The reader waits a bounded time for the NMI; a store
  double error it did not see taken is counted by the reader, and if its NMI
  arrives before that word's read ends it is recognised once (`store_late`)
  instead of being taken as foreign. The flag is cleared at the start and at
  the end of every store word read (after interrupts are unmasked again, when
  any NMI of that read has been taken), so it never outlives the read: a late
  NMI that never came cannot swallow a later foreign NMI (clock security, SRAM
  ECC) in flight. Every H5 NMI source is a flag that stays set,
  so a foreign NMI recognised by mistake comes again at once.
- An erased-looking word that the ECC corrected (one programmed bit,
  `FLASH_ECCCORR.ECCC` at that store word's address) cannot be programmed
  either; it also reads as zero, so the repair removes it instead of the next
  write failing. A correction at another address is ignored.
- The write readback uses the same read, so a word that fails the ECC check
  after programming is a verify error, not an NMI.
- The store (0x0807C000, 16 KiB) is non-cacheable (MPU region 3 in
  `MPU_Config`), so the ICACHE never serves a store word without the ECC check.
- The bootloader never reads the store; it is built without this code
  (`BOARD_STORE_ECC_READS` is set for the application only). A double error
  in the bootloader's own reads (LaunchCore metadata, trial counter, slots,
  staged images) is LaunchCore's: its `NMI_Handler` clears it, the read
  returns zeros, and the boot takes the damaged-content path (the other
  metadata page, the other slot, a rejected staged image); any other NMI in
  the bootloader resets. `Bootloader/startup.c` has its own core-exception
  table, so its NMI entry points at LaunchCore's `NMI_Handler` (it was `halt`,
  which hung the bootloader on such a word).
- Any other NMI while the IWDG is not running (`IWDG_SR.ONF` clear: a cold
  start before `board_watchdog_start()`, or a `--no-watchdog` build) now resets
  the board (`NVIC_SystemReset`) instead of blinking forever, since nothing
  else would end it. While the IWDG runs (`ONF` set) it still blinks until the
  IWDG resets the board, as before, so the reset is an IWDG reset and a flight
  resume can follow. This uses the hardware state, not `g_watchdog_started`:
  that stays 0 when the IWDG setup times out after `0xCCCC` already started
  the IWDG and the reset flags were already read and cleared, and a software
  reset then would lose the resume.
- A software reset early in the boot of an image that LaunchCore has not yet
  confirmed may count as a failed trial boot of that image.
- Diagnostics: `g_store_ecc_faults` counts words read as damaged (every read
  of one counts), `g_store_ecc_detection` holds `FLASH_ECCDETR` of the last
  double error taken as store damage, `g_store_ecc_addr_mismatch` counts those
  reported at another address than the word read, `g_store_ecc_foreign` counts
  double errors outside user flash that the reader cleared after its wait.

A store read is slower than before: each 16-byte word is an uncached flash
read plus a second one and a few flash register accesses. The store is read at
boot and when a store value is written; no sensor, estimator or control loop
reads it. In flight a store write happens on a new FLIGHT_STATE from the
station, in the Telemetry thread. That thread has the same priority (5) as the
Sensor and Estimator threads and no time slice, so the whole write blocks them:
about 1 ms longer than before for an ordinary write, and a write that compacts
the journal can now take tens of milliseconds. This branch does not change when
the FC writes the store in flight.

`tests/test_store_flash_ecc.py` compiles this driver, the production
`NMI_Handler` and the store boot over a model of the H5 flash ECC (flags that
record only while clear, a one-word read buffer, an NMI taken at once, later
or never or after the reader's wait, interrupts that set `ECCC` for code words,
system-flash errors during a store read, store errors reported at an address in
another format, an IWDG whose setup timed out). Its address model uses the same
formula as the code, so it cannot show the real `ADDR_ECC` format. It does not prove the real H5 timing,
register semantics or the MPU/ICACHE bypass; the bench checks below do.

- [ ] Bench, no gas, no igniter: remove all power (also USB and the debug
  probe) within the first second after power-up, 100 times at varied moments.
  After each, the FC must come up, answer on CAN and accept a FLIGHT_COMMAND.
- [ ] MUST PASS BEFORE FLIGHT. Bench, debugger attached, no gas, no igniter:
  start a store write and cut power during it (or interrupt a quadword program
  with a reset from the debugger) until a boot shows `g_store_ecc_faults`
  above 0. The FC must finish booting, `controls_ready` must be 1 after the
  repair, `g_store_ecc_detection` must show `ECCD`, `BK_ECC` and an
  `ADDR_ECC` that is the damaged store word's index in bank 2 (an address
  inside the store), and `g_store_ecc_addr_mismatch` must be 0. The store
  repair does not depend on that format, but the correction check (`ECCC`)
  does, and a mismatch means the address handling must be fixed.
- [ ] MUST PASS BEFORE FLIGHT. Bench, debugger, no gas, no igniter: read
  `IWDG->SR` at the first instruction of `main` after a cold power-up (all
  power removed for 10 s): `ONF` must be 0. Then force the IWDG setup timeout
  (debugger: hold the config wait in `board_watchdog_start` past 100 ms, so
  `g_watchdog_config_error` is 1): `ONF` must be 1, and an NMI forced then
  (set `SCB->ICSR.NMIPENDSET`) must end in an IWDG reset (`RCC_RSR.IWDGRSTF`
  on the next boot), not a software reset. If `ONF` reads 1 at cold power-up,
  check the option bytes (`IWDG_SW` = 0 selects the hardware watchdog): that is
  a configuration finding.
- [ ] Bench: with the debugger, read a store word twice in a row and check that
  a damaged word reads as zero both times (MPU non-cacheable store, ICACHE on).
- [ ] Bench: measure the boot time from reset to the first CAN frame before
  and after this change.

## Installation and validation

Install the matching bootloader before enabling IWDG. It continues running across
a warm reset; the board bootloader services it during initialization, storage
operations, and application handoff. Use a wired factory image for bootloader
updates. An old bootloader may reset repeatedly before reaching the application.

Native tests exercise all resumable flight phases, CRC corruption, interrupted
checkpoint writes, deployment-before-checkpoint recovery, journal corruption,
wrong firmware, stale/missing records, semantic invalidity, RTC wrap/failure,
power reset, missing task progress, and frozen scheduler time, and a resume
with the persistent store unready (one drogue after a Coast resume past
apogee) next to each explicit hold. These tests and
successful builds do not qualify autonomous recovery for flight. Bench-test real
watchdog resets in each phase with outputs isolated, verify RTC and reset-cause
retention through LaunchCore, then test sensor reacquisition and pulse behavior.
A 16-second interruption can be material during flight even when state recovery
works; use measured hardware timing to choose a shorter deadline before flight.
