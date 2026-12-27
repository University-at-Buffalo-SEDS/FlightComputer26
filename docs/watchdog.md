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
start normally and do not restore flight records; one in the air can turn
automatic deployment back on only by the rule in "Cold boot in the air".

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

A commissioning marker refuses the resume only when it came from a valid
store (decided 2026-12-24). The resume drops the hold that boot restored
from a marker when the store is not recovery-ready; a marker in a healthy
store and every other hold still refuse. The old behaviour, where any
restored marker refuses, is `-DFC_COMMISSIONING_MARKER_BLOCKS_RESUME=1`.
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
buzzer and underglow settings, the recovery floor and boot generation, and
the launch record's `LAUNCHED` and `ENDED`: 640 B once, 1280 B reserved),
so none of them compacts in flight. It never runs once the FC has been past
Armed, until the FC is back in Startup (a reset, or the operator's Startup
reset after a Stop, after which a new Launch may be admitted and the next
Postinit reserves again), and never while the vehicle may be in the air by
the launch record (`cold_ref_flight_open()`: a `LAUNCHED` record not yet
ended, a cold boot's check pending, a cold-resumed flight, and after any
refused cold boot, whose record is ended while the vehicle may still be in
the air: by the rule, a hold, the ABORT latch or the station's Aborted,
until the operator's Postinit or a landing), whatever the network state
restored from flash says after a reset in flight; an entry seen then is
kept for when that ends. A boot in the air with no stored `LAUNCHED`
record (none written, or the flight's record already ended) has no check,
so nothing marks the vehicle as maybe airborne and the reserve may run
there on the restored Fill or Armed. An operator Kalman stop that
returns the FC to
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

## Cold boot in the air

A power loss or brownout in flight restarts the FC in Startup with no RAM
record. Since 2026-12-26 (Rylan, msg451/msg453) it may turn automatic
deployment back on when the barometer shows the vehicle in the air above the
pad of a recent station Launch. Code: `Core/Inc/cold_boot_rule.h` (the
rule), `Core/Inc/cold_ref.h` and `Core/Src/cold_ref.c` (the record and the
glue).

### The launch record

Persistent-store key `FCRF` (0x46435246), 48 bytes, CRC-32; layout in
`cold_ref.h`. It holds the launch sequence, the network Unix time of the
admission, the pad pressure (the tracked barometer reference at the
admission; it freezes only at boost detection, about 1 Pa later), the pad's
locked GPS altitude and position, and a state:

- `LAUNCHED`: written once per flight the station's Launch admitted, a HITL
  Launch included, by the priority-6 store task within 0.1 s of the
  admission (up to 10 tries). The Launch path is not changed
  (`tests/test_cold_boot_launch_guard.py`). An operator Kalman start (the
  bench's HITL evaluation), FAKESTATION and every other internal Launch write
  nothing.
- `ENDED`: written at Landed..Recovery, at a Postinit request, when the
  operator's Stop/ABORT (manual stop) or a reset leaves the flight needing a
  new Launch, when a cold boot finds the operator's ABORT latch covering the
  record, and when a cold boot's check gives up. Each only ever removes an
  enable. A refused `ENDED` write is retried once a second until it lands
  or the next flight's `LAUNCHED` replaces it.

The write stalls Sensor and Estimator while bank 2 is busy (row 800;
re-checked on the 2026-12-26 map: bank 2 still holds `HAL_DMA_IRQHandler`,
the SPI DMA completion callbacks, the EXTI0/4/7 and FDCAN1_IT1 handlers,
memcpy/memset/memmove, `arm_mat_add/sub/trans_f32`, `baro_read_u8` and the
store code itself, about 197 KB of code; the GPDMA1 channel 0/1 handlers,
the sensor and estimator task loops, the FSM and the descent filter are in
bank 1 but call into bank 2): about
2 ms for a normal write on LaunchCore 4.2.0 (its one-scan strict history
reads about 10,000 flash words), about 10-20 ms when it compacts the store
(1-2 % of writes). These are typical STM32H5 figures, still to be measured on the
bench. The write lands about 0.1 s after the admission, almost always before
liftoff. A torn write reads back as the previous record or as no record.

The store task's stack is 6 KB (`COLD_REF_STACK_BYTES`). Measured at the LTO
link with `-fstack-usage -fcallgraph-info`: 2048 B on its deepest path (the
write's verify read), 1624 B through a compaction, `persistent_store_set`
alone 1736 B; with exception frames about 2.3 KB, so 6 KB is about 2.6x
(on LaunchCore 3d24b6c the write path is 1896 B static). The task never sends
a message (the router's send frames would not fit). It does query the router
twice under `telemetry_mu` for locked network time
(`telemetry_locked_unix_ms`: the time-sync status and, when locked, the
network time), about 1.5 KB from the call by the disassembly, under the write
path. The simulator never has locked time in its single-board stages, so its
probe does not cover that second query; a real Launch with locked time on the
bench does. Its
low-water mark is `g_cold_ref_stack_free_min`, checked by the simulator's
`cold_ref_stack_remaining` probe (at least 2048 B left). The simulated
station never admits a Launch, so simulator builds (`SEDS_FIRMWARE_SIM_TEST`)
write one `LAUNCHED` record and end it at once at boot, through the real
store path; the `cold_ref_writes` probe requires both writes (in the
firmware simulation and the memory profile; the short disconnected-CAN stage
only observes it), so the stack probe covers a write and its verify read
(4468 B left of 6144 in the memory profile).

The 6 KB came out of RAM: the ThreadX pool grew by 6152 B, so the main
(MSP, interrupt) stack's room between `_end` and `_estack` shrank from about
26.2 KB to about 20.0 KB (19,968 B). Interrupts use far less and the
simulator's stack probe passes; the real low-water mark is a bench check.

The record is ended at Landed, so these leave a `LAUNCHED` record behind
(armed for 24 h, still subject to the whole rule): a landing the FSM does not
call Landed (it needs the estimate at most `LANDED_MAX_ALT`, 60 m, above
the pad: a landing on higher ground), the power switched off before Landed,
and a pad scrub that ends with neither a Stop/ABORT nor a Postinit. After any
of them request Postinit (it ends the record) before the avionics travel.

### The ABORT latch

A power loss right after the operator's Stop/ABORT, before its `ENDED`
reaches flash, would leave the stopped flight's `LAUNCHED` record behind.
Two things close that gap: the Stop's `ENDED` is written at once (below),
and the Stop sets a latch in the backup domain, which no reset clears:

- TAMP backup registers 30 (`0x53544F50`, `STOP`) and 31 (the highest record
  sequence the Stop covers: the stored record's + 1, so a `LAUNCHED` write in
  progress for an admission before the Stop is covered too; never lowered).
  No other FC or LaunchCore code uses the TAMP backup registers; the RTC the
  watchdog resume clock uses shares the domain, not the registers, and
  nothing resets the backup domain.
- Set first in `fc_recovery_manual_stop_original_utc()`, under the IRQ mask,
  for every newly admitted Stop (a duplicate of the same Stop and a retired
  command set nothing new). Backup-domain write access (`PWR_DBPCR.DBP`) and
  the RTC/TAMP bus clock are switched on right before every access, so no
  earlier boot step is relied on. The owner's Stop handling and the frozen
  Launch functions are unchanged (`tests/test_cold_boot_launch_guard.py`).
- While it covers the stored record, the cold boot does not arm
  (`cold boot: operator ABORT latched; automatic deployment stays off`) and
  ends the record (`launch record ended: Stop or reset`); `enable()` refuses
  it too. A record with a higher sequence than the latch (a later flight) is
  not blocked by it.
- Cleared at one point only: the store task's `LAUNCHED` write for a newly
  admitted flight, and only when the owner epoch is the one the task saw
  with that admission and no Stop has required a new flight since. Every
  Stop advances the epoch and requires a new flight, so a Stop that arrives
  during that write keeps the latch (which covers the record being written).
  The estimator's own eval stop (`fc_recovery_request_eval_stop`) during the
  write ends the admission but is no operator Stop and does not advance the
  epoch, so the older flight's latch is still cleared and cannot refuse this
  flight's resume.
  Nothing else clears it: not Landed, not Postinit, not a cold check that
  gives up, not an `ENDED` write, not a Startup reset (it never deletes the
  record either), not a boot.

VBAT is not wired on the flight board (no battery or supercap), so the
backup domain lives only as long as VDD. The latch survives a system reset,
an IWDG reset, a brownout (BOR) reset and a dip that does not take VDD below
the backup domain's minimum; a full power loss, the usual cold boot, clears
it. The residual: after a full power loss only the flash path applies, the
`ENDED` record, if it landed before the power went. A tamper event would
also erase the latch (no tamper input is configured).

The Stop's `ENDED` is therefore written at once. After releasing the IRQ
mask, `fc_recovery_manual_stop_original_utc()` calls `cold_ref_stop_wake()`,
which only sets the store task's event flag (no flash work in the Stop's
context); the store task, which otherwise passes every 100 ms, wakes and
writes `ENDED` on that pass, its first try not held by an earlier refused
write's retry wait (a refused `ENDED` still retries once a second). The
remaining window from the Stop to `ENDED` in flash, estimated for the
250 MHz H523 (5 wait states) and still to be measured:

- wake latency: the store task (priority 6) runs as soon as the priority 4
  and 5 tasks (control, telemetry, sensor, estimator) next wait; typically
  well under 2 ms, at most about one of their cycles (about 10 ms);
- the write on LaunchCore 4.2.0 (3d24b6c's one-scan strict history): about
  10,000 flash reads, about 1-2 ms, plus programming four or five 16-byte
  words at about 50 µs each and the verify read, about 0.3 ms;
- so about 2-4 ms in all, up to about 25-30 ms when the write has to
  compact the store (1-2 % of writes); before, up to 100 ms more for the
  next pass;
- longer when the priority 4 and 5 tasks are slow to wait (the wake latency
  above, up to about 10 ms), when the telemetry task holds the store for
  its own write, and by up to about 1 s if the first `ENDED` write is
  refused and waits for its retry;
- on the pad only: a Stop during a pad compaction (the telemetry task holds
  the store while it runs) waits for that compaction to finish, about
  10-20 ms more (the latch is already set; fails safe).

`g_cold_ref_stop_end_ms` holds the measured Stop-to-`ENDED` time (ms, +1)
of the last Stop.

A third, network check: after the operator's ABORT the station publishes
`FLIGHT_STATE` Aborted (15). After a boot the FC already asks for the
managed `FLIGHT_STATE` once discovery is up (`flight_state_cache_poll`, no
new traffic), and the reply keeps the station's original stamp. The
registered callback (`station_update`, flight_state_cache.c) hands an
Aborted from the GS or the RRLS (the sender check the manual Stop uses) to
`cold_ref_station_aborted()` before it calls the frozen `persist_update`.
It takes no 15 s freshness gate: while the recovery floor is active,
`persist_update` drops a station write more than 15 s old, and the reply
keeps the original stamp, so an Aborted pressed more than 15 s before the
reply would never get there; the record-time binding below replaces
freshness for this refuse-only use. While the cold check is pending,
the telemetry task places that stamp by the locked network clock
(`telemetry_stamp_after`, through `seds_router_network_stamp_age_ms`, so
time steps are handled); an Aborted after the record's Launch time (less
2 s: the record's time trails the admission by up to 1 s) makes `enable()`
refuse (`cold boot: station shows the operator's ABORT after this Launch;
automatic deployment stays off`). It is refuse-only and never waited for:
no station, a station in any other state, an Aborted from before this
Launch, or a reply after the verdict changes nothing, and an Aborted that
arrives after an enable does not revoke it. The persisted `FLIGHT_STATE`
(key `FSTE`) is not used: it has no Launch-time binding.

In plain words, after the operator's ABORT a cold boot can still re-enable
automatic deployment only if all of these happen: the power is lost
completely (not just a brownout) within the few milliseconds (about 2-4 ms,
up to about 30 ms when the store compacts) before `ENDED` reaches flash;
and the station's Aborted does not reach the FC before the cold check's
verdict; and the vehicle passes the airborne rule. Be honest about the
second condition: the verdict often comes 1-3 s after the first barometer
sample, which can be before the FC has found the network, locked its time
and had the station's reply, so in practice the station check refuses only
when the verdict takes longer (a slow or noisy descent) or the network is
quick. The station check also needs the record's `COLD_REF_F_TIME` (network
time locked at the Launch), a time lock on the FC after the boot, and a
GS or RRLS that replies. A station restarted since the ABORT does not change the verdict:
the GS stores the retained Aborted with its original stamp and time-base
epoch, raises the network epoch to at least that epoch at boot, and
re-sends it with the original stamp. If the FC's time base has moved to a
newer epoch since, the older stamp counts as not after the Launch and the
refusal is missed, never applied falsely. The FC keeps the latest Aborted
stamp it has seen (a newer epoch wins), so an older replay cannot replace
a newer one. The first condition is the one that matters: a full
power loss inside a few milliseconds of the ABORT. The Renode H5 platform models no TAMP, so the latch is tested on
the host (`tests/test_cold_ref.py`: ABORT then power loss before `ENDED`,
ABORT with `ENDED`, a Stop during the `LAUNCHED` write, a new flight after an
old ABORT (also with an eval stop during its write), a stale latch, survival across resets and every non-clearing path,
and the Stop's `ENDED` written on the wake, not 100 ms later).

### Who is checked

Only a boot with no IWDG reset flag (a watchdog reset resumes or is refused by
its own path, and a refused resume gets nothing), no watchdog resume, actuation
allowed, a stored `LAUNCHED` record with a pad pressure, and no operator ABORT
latch covering that record. Everything else starts as before.

### The rule

Enable only when all of these hold:

- no explicit hold (Stop, commissioning, monitor, reset): checked at the
  admission (`fc_recovery_admit_cold_resume`). A commissioning marker refuses
  here even from a damaged store (only the warm resume drops that one; a
  damaged store also means no record);
- the record is from the last 24 h by locked network time (SEDSnet, error
  bound at most 10 s; at most 60 s ahead); no time, no enable;
- the barometer, in 1 s windows (at least 20 samples over 600 ms: 25 at
  25 Hz, so an output rate up to 20 % slow or 5 lost samples per window still
  counts; quadratic fit, height above the saved pad pressure), shows path Q
  or path D, with the
  newest window ending at least 30 m above the saved pad;
- no good GPS fix puts the vehicle on the ground at the pad (the GPS veto).

Path Q (moving): two consecutive windows, IMU present and not at rest in
either (at rest: 10 or more samples, |a| within 0.1 g of 1 g and spread
under 0.1 g; rising, a mean |a| within 0.25 g of 1 g also counts as at rest,
since nothing rises without thrust or coasting at under 1 g), the same sign,
at least 5 m/s in both, and either 15 m/s or more in both or a GPS
confirmation in both: 3D fix, 6 or more satellites, vAcc at most 8 m, hAcc at
most 10 m, fix at most 1.5 s old, within 3 km of the saved pad, at least
20 m + 3 vAcc above the saved ground, and a GPS vertical speed within 3 m/s
of the barometer's and at least 3 m/s (a fix without accuracy figures, as
from NMEA, never confirms). The 5 m/s GPS clause rests on an operating
assumption (Rylan, msg460): the avionics are powered only on the pad and in
flight, never in a car, and the record is `ENDED` at Landed, so any road
travel comes after it is closed.

Path D (under a canopy, falling only, no IMU needed): three consecutive
windows (decided about 3.3 s after the first barometer sample; msg457: a
boot near the main's height must not fall far past it), each at least
15 m/s down with an RMS residual of at most 2.5 m, neighbouring windows
within 6 m/s, at least 45 m lost in all (15 m/s for 3 s), agreeing within
25 % with the mean speed times the span. The residual and neighbour limits
are per window and per pair, so they do not change with the count.

GPS veto: a fix with the GPS confirmation's quality at either of the two
newest windows, within 200 m of the saved pad, at most 20 m + 3 vAcc above
the saved ground and with a vertical speed of at most 3 m/s blocks every
enable. It never needs GPS. A fix lagging up to 2 s in boost still reports the
climb, and near apogee (the only slow phase) the vehicle is hundreds of metres
above the ground, far beyond multipath errors (tested). A receiver that
reports no accuracy (NMEA: vAcc and hAcc unknown) never qualifies, so with
it the veto is off and the rule stands on the barometer alone.

The check gives up 30 s after its first barometer sample (35 s with none),
writes `ENDED` and leaves deployment off. A Postinit or Launch request
cancels it.

### On enable

The barometer reference becomes the saved pad pressure, frozen, with no
re-zero; the state history is seeded from the window; the FSM goes to Coast
(rising: the drogue at apogee) or Apogee (falling: descent detection fires
the drogue, then the main at its height). Falling at or below the main's
height (`REEF_TARGET_ALT`, 457.2 m above the saved pad) at the enable, also
when the vehicle reached it during the check, the evaluator's next cycle
fires the drogue and then the main at once, in that order (msg457;
`tests/test_cold_resume_deploy.py`, through `cold_ref.c`'s own check glue and
enable with only pressures in). Launch_Requested is set, the
barometric descent filter starts and the estimator resumes. Rising, the
filter predicts free fall in Coast with the drag as the input's error, not
the IMU's |a| - g (in coast the accelerometer reads only the drag, so that
would be off by twice the drag); from Apogee on it takes the IMU as in any
descent (`tests/test_cold_coast_replay.py`, the real estimator). The FC
reports `cold resume; flight mode` (not `ignition`). The estimator
waits for a full fresh state history before the FSM acts. The 30 s backup
drogue timer never runs after a cold boot (no launch time base), also after
a watchdog restart of that flight (`g_fc_cold_resumed` is checkpointed with
the evaluation). The flight writes no new record; Landed ends it.

### Margins

| Case | Worst real case | Passes only at | Margin |
| --- | --- | --- | --- |
| Pad, bench, handling, walking | under 1 m/s | 15 m/s | over 15x |
| Stairs | 1 m/s | 15 m/s | 15x |
| Fastest lifts (down) | 10 m/s | 15 m/s | 1.5x |
| Pressurised airliner cabin | about 4 m/s | 15 m/s | about 4x |
| Car on a steep road, no GPS | 5 m/s | 15 m/s | 3x |
| Car on a steep road, GPS above the pad (path Q) | 5 m/s | 5 m/s | about 1x (see Residuals) |
| HVAC / stack effect, IMU at rest (path D) | 100 Pa | 700 Pa ramp, with +120 m drift | 7x |
| Door slams | 100 Pa | never to 2000 Pa | over 20x |
| Gust, IMU at rest (path D) | 20 m/s | 45 m/s, with +120 m drift | 2.2x (5x in pressure) |
| Gust, handled (path Q) | 20 m/s | 28-30 m/s, with +80 m drift, no GPS | 1.4x (2x in pressure) |
| Weather (3 hPa/h, +-80 m of drift) | under 0.1 m/s | | never |
| Drogue (15.5-40 m/s) | | | falling at 2.3-3.3 s, IMU or not |
| Main (7 m/s) | | | only with a swinging IMU and GPS |
| Boost, coast, apogee | | | rising or falling at 2-5 s |

The path D margins were the same or larger for 4 and 5 windows except the
rest-like-IMU gust (none passed to 60 m/s) and the HVAC ramp (1000 Pa).

Barometer timing (review 2026-12-26): every case and the gust sweep were
re-run with a 38, 41.7 and 44 ms period, one lost sample per window (and one
in 10 or 5), 4 ms jitter, and 44 ms with drops and jitter together. No pad
margin changed (the HVAC ramp with drift +80 passed at 1000 Pa only at
exactly 40 ms; with the other timings never), and every flight case still
enables at 3.3-3.4 s. With the old 25-sample count a 41.7 ms period or one
lost sample in 30 gave up on a real descent (a mutant in the test).

`tests/test_cold_boot_rule.py` runs each case (three noise seeds) and a gust
sweep (10-50 m/s, 1-8 s ramps, both signs, -80 to +120 m of drift), before
and after the tightenings, plus a fail-first mutant for every gate.

### Residuals

- Without GPS: a pressure-up gust of about 28-30 m/s or more held on the
  static port, on top of a barometric drop of 8.5 hPa or more since the
  launch (within 24 h), can pass. Suction never passes. With a pad GPS fix
  the veto blocks every case.
- Path Q with GPS needs only 5 m/s: a car descending a steep road at 5 m/s
  or more, more than 20 m above and within 3 km of the pad, within 24 h of a
  `LAUNCHED` record (a flight that never reached Landed on this FC, or a HITL
  Launch without a Postinit), can pass. Procedure as below.
- Pressure changes of a real height change: a vacuum chamber, an
  unpressurised aircraft, a skydive with the avionics, within 24 h of a
  Launch record. Procedure: request Postinit (it ends the record) or
  disconnect the pyros first.
- HITL: a HITL Launch writes the record (msg453). A bench power cycle
  afterwards is safe only by the rule (still, under 30 m, 30 s): it gives up
  and ends the record (`tests/test_cold_ref.py`, H1).

### What the station sees

One ordered (critical) message each, sent by the telemetry task, so the
periodic traffic does not change (no BOARD_HEALTH field):

- at boot: `launch record at boot: none | ended | LAUNCHED` with the flags
  (`time`/`NO-TIME`, `baro`/`NO-BARO`, `gps`, `pad`) when `LAUNCHED`;
- per write: `launch record written:` and the flags, with the reason when
  this flight cannot be cold-resumed (`no locked network time` or `no pad
  pressure`);
- per end: `launch record ended:` `landed`, `Postinit`, `cold-boot check gave
  up` or `Stop or reset`;
- at a cold boot the operator's ABORT latch refuses: `cold boot: operator
  ABORT latched; automatic deployment stays off`; or the station's Aborted
  does: `cold boot: station shows the operator's ABORT after this Launch;
  automatic deployment stays off`;
- `launch record not written (store refused)` after the tenth failed try.

### Bench checks

Still to be measured on hardware:

- the store write's stall, normal and compacting (row 800/810);
- the store task's stack: `g_cold_ref_stack_free_min` after a run with a
  compaction and after a real Launch with locked network time (expect about
  3.7 KB left of 6 KB);
- time to a locked network time after a cold boot: it must lock well within
  the 30 s check (no time, no enable);
- the barometer's real output period (the rule counts 20 samples per 1 s);
- the Stop-to-`ENDED` window: `g_cold_ref_stop_end_ms` after a Stop with a
  `LAUNCHED` record stored (expect about 2-4 ms);
- the main (MSP) stack's low-water mark: fill `_end`..`_estack` at boot (or
  scan it with the debugger after a flight-like run with CAN, SD and sensor
  traffic); 20.0 KB is left for interrupts.

### Diagnostics

`g_cold_ref_state` (stored state), `g_cold_ref_check` (`COLD_BOOT_*` of this
boot), `g_cold_ref_why` (`COLD_WHY_*` of the last window pair),
`g_cold_ref_writes`, `g_cold_ref_errors`, `g_fc_cold_resumed`,
`g_cold_ref_stack_free_min`, `g_cold_ref_stop_end_ms` (Stop to `ENDED` in
flash, ms + 1).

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
