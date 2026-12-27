/* Core/Src/cold_ref.c: the launch record's writer and the cold-boot check's
 * glue (cold_ref.h, cold_boot_rule.h, docs/watchdog.md). */

#include "platform.h"
#include "fcapi.h"
#include "FC-Threads.h"
#include "cold_ref.h"
#include "cold_boot_rule.h"
#include "baro_reference.h"
#include "fc_recovery_owner.h"
#include "fc_watchdog_recovery.h"
#include "persistent_store.h"
#include "thread_comm.h"
#include "network_stamp.h"
#ifdef TELEMETRY_ENABLED
#include "telemetry.h"
#endif
#include <math.h>
#include <stdio.h>
#include <string.h>

#define id "CB "
#define COLD_REF_WRITE_TRIES 10U
#define COLD_REF_END_RETRY   10U  /* passes (1 s) between refused ENDED writes */

volatile uint32_t g_cold_ref_state __attribute__((used));
volatile uint32_t g_cold_ref_check __attribute__((used));
volatile uint32_t g_cold_ref_why __attribute__((used));
volatile uint32_t g_cold_ref_writes __attribute__((used));
volatile uint32_t g_cold_ref_errors __attribute__((used));
volatile uint32_t g_fc_cold_resumed __attribute__((used));
volatile uint32_t g_fc_cold_main_now __attribute__((used));
/* ms from the operator's Stop to its ENDED landing in flash, last one
 * (0: none yet). The bench measures the brownout window with it. */
volatile uint32_t g_cold_ref_stop_end_ms __attribute__((used));

/* The newest stored record, as read at boot and as written since. Only the
 * store task writes it after boot. */
static cold_ref_record stored;
/* The check (acquisition task only) and its hand-offs to the store task. */
static cold_boot_rule check;
static volatile bool check_recent;  /* store task -> acquisition */
static volatile bool give_up_end;   /* acquisition -> store task (E3) */
static volatile bool latched_end;   /* boot arm -> store task (E4 after a reset) */
/* This boot's cold check refused (or the ABORT latch did): the vehicle may
 * still be in the air with the record ended, so no pad reserve until the
 * operator's Postinit or a landing (cold_ref_flight_open). Set by the boot
 * arm and the acquisition task, cleared by the store task. */
static volatile bool refused_open;
static uint32_t last_fix_ms;
TX_THREAD cold_ref_thread;
/* The operator's Stop wakes the store task at once (cold_ref_stop_wake), so
 * its ENDED write does not wait for the next 100 ms pass. */
static TX_EVENT_FLAGS_GROUP wake;
static volatile bool wake_ready, stop_kick, stop_timed;
static volatile uint32_t stop_ms;
/* The station's Aborted (cold_ref_station_aborted): the newest stamp, until
 * the telemetry task can place it by the locked network clock, then whether
 * it is after this record's Launch. Only the latest stamp is kept (a newer
 * time base wins), so an older replay cannot replace it. aborted_key and
 * aborted_pending are written and read by the telemetry task only (the
 * FLIGHT_STATE callback and cold_ref_report), so they need no guard;
 * station_aborted is also read by enable() on the acquisition task. */
static uint64_t aborted_key; /* network_stamp_key(): later epoch, then later ms */
static bool aborted_pending;
static volatile bool station_aborted;

void control_keep_baro_reference(void);

/* Station-visible notes (docs/watchdog.md, "Cold boot in the air"): one
 * critical message at boot, per record write and per end, sent from the
 * telemetry task (cold_ref_report(); never from the store task, whose stack
 * has no room for the router). Single producer (boot, then the store task),
 * single consumer; a full ring drops the newest. */
enum { NOTE_BOOT = 1, NOTE_WRITTEN, NOTE_ENDED, NOTE_FAILED, NOTE_LATCHED };
enum { END_LANDED = 1, END_POSTINIT, END_GAVE_UP, END_STOP };
#define NOTE_RING 4U
static volatile uint32_t notes[NOTE_RING];
static volatile uint32_t note_head, note_tail;

static void post_note(uint32_t kind, uint32_t reason)
{
  if ((uint32_t)(note_head - note_tail) >= NOTE_RING) return;
  notes[note_head % NOTE_RING] = (kind << 24) | (reason << 16) |
                                 ((uint32_t)stored.state << 8) | stored.flags;
  __asm volatile("" ::: "memory");
  ++note_head;
}

static void set_stored(const cold_ref_record *r)
{
  stored = *r;
  g_cold_ref_state = r->state;
}

/* The operator's ABORT latch (docs/watchdog.md, "The ABORT latch"): TAMP
 * backup registers 30 (STOP_MAGIC) and 31 (the highest record sequence the
 * Stop covers). The backup domain keeps them through a system, watchdog or
 * brownout reset while VDD or VBAT holds it, so a Stop whose ENDED never
 * reached flash still refuses a cold resume. No other FC or LaunchCore code
 * uses the TAMP backup registers. Write access (DBP) and the RTC/TAMP bus
 * clock are switched on here before every access, whatever ran before. */
#define STOP_MAGIC UINT32_C(0x53544F50) /* 'STOP' */

static inline void backup_access(void)
{
  PWR->DBPCR |= PWR_DBPCR_DBP;
  RCC->APB3ENR |= RCC_APB3ENR_RTCAPBEN;
  (void)RCC->APB3ENR;
  __DSB();
}

/* fc_recovery_manual_stop_original_utc(), under the IRQ mask, at once: the
 * Stop covers the stored record and the next one (an admission before this
 * Stop whose LAUNCHED write may still be in progress). Never lowered. */
void cold_ref_stop_latch_locked(void)
{
  backup_access();
  uint32_t cover = stored.seq + 1U;
  if (TAMP->BKP30R == STOP_MAGIC && TAMP->BKP31R > cover) cover = TAMP->BKP31R;
  TAMP->BKP31R = cover;
  __DSB();
  TAMP->BKP30R = STOP_MAGIC;
  __DSB();
}

/* fc_recovery_manual_stop_original_utc(), after it released the IRQ mask:
 * no flash work here, only the wake. The store task's next pass writes
 * ENDED (E4) at once, its first try not held by an earlier retry wait. */
void cold_ref_stop_wake(void)
{
  stop_ms = now_ms();
  stop_timed = true;
  stop_kick = true;
  if (wake_ready) (void)tx_event_flags_set(&wake, 1U, TX_OR);
}

/* A record the latch covers: no cold resume of it. */
static bool stop_latched(const cold_ref_record *r)
{
  backup_access();
  return TAMP->BKP30R == STOP_MAGIC && r->seq <= TAMP->BKP31R;
}

/* The only clear: a new flight's LAUNCHED record was written for an
 * admission the store task saw at owner epoch admitted_epoch. Every Stop
 * advances the epoch and requires a new flight, so a Stop after that
 * admission (during the write) keeps the latch, which already covers this
 * record. Anything else that ended the admission meanwhile (the estimator's
 * own eval stop) did not come from the operator: the latch is an older
 * flight's and is cleared, or it would refuse this flight's resume. */
static void stop_latch_new_flight(uint32_t admitted_epoch)
{
  const uint32_t mask = __get_PRIMASK(); __disable_irq();
  if (fc_recovery_epoch() == admitted_epoch && !fc_recovery_requires_new_flight()) {
    backup_access();
    TAMP->BKP30R = 0U;
    __DSB();
    TAMP->BKP31R = 0U;
  }
  __set_PRIMASK(mask);
}

void cold_ref_boot_read(void)
{
  uint8_t raw[COLD_REF_SIZE];
  size_t size = sizeof raw;
  cold_ref_record r;
  memset(&r, 0, sizeof r);
  const launchcore_persist_status_t status = persistent_store_get(COLD_REF_KEY, raw, &size);
  if (status == LAUNCHCORE_PERSIST_OK) {
    if (!cold_ref_decode(raw, size, &r)) { memset(&r, 0, sizeof r); ++g_cold_ref_errors; }
  } else if (status != LAUNCHCORE_PERSIST_NOT_FOUND) {
    ++g_cold_ref_errors; /* damaged or unreadable: no record, no enable */
  }
  set_stored(&r);
  post_note(NOTE_BOOT, 0U);
}

void cold_ref_boot_arm(uint32_t reset_flags)
{
  g_cold_ref_check = COLD_BOOT_NONE;
  /* A watchdog reset resumes or is refused by its own checkpoint path: a
   * refused resume never gets automatic deployment (2026-12-26). */
  if (reset_flags & RCC_RSR_IWDGRSTF) return;
  if (g_fc_watchdog_resumed || !fc_watchdog_can_actuate() || !cold_ref_enabling(&stored)) return;
  if (stop_latched(&stored)) {
    /* The operator stopped this flight before the reset: end it in flash too. */
    latched_end = true;
    refused_open = true;
    post_note(NOTE_LATCHED, 0U);
    return;
  }
  const cold_boot_ref ref = {
    .p0_pa = stored.p0_pa,
    .gps_ground_m = stored.gps_ground_m,
    .pad_lat = stored.pad_lat, .pad_lon = stored.pad_lon,
    .gps_ground_ok = (stored.flags & COLD_REF_F_GPS) != 0U,
    .pad_ok = (stored.flags & COLD_REF_F_PAD) != 0U,
  };
  cold_boot_begin(&check, &ref, now_ms());
  g_cold_ref_check = check.state;
}

bool cold_ref_check_pending(void) { return cold_boot_pending(&check); }

/* The verdict: a rising or falling vehicle. Under the estimator guard (no
 * command in between) and the IRQ owner, as a station Launch would be. */
static bool enable(uint8_t verdict)
{
  thread_comm_estimator_enter();
  const uint32_t mask = __get_PRIMASK(); __disable_irq();
  const fu32 conf = load(&g_conf, Acq);
  const bool idle = current() == Startup &&
                    !(conf & (option(Launch_Requested) | option(Postinit_Requested)));
  if (!idle || !fc_watchdog_can_actuate() || stop_latched(&stored) || station_aborted ||
      !fc_recovery_admit_cold_resume()) {
    __set_PRIMASK(mask);
    thread_comm_estimator_leave();
    return false;
  }
  fc_recovery_ota_reset_retire_locked();
  /* Heights from here on are above the pad the record saved. */
  baro_ref.ref = baro_ref.zero = stored.p0_pa;
  baro_ref.frozen = 1.0f;
  for (unsigned k = 0; k < STATE_HISTORY; ++k) {
    sv[k].alt = check.h;
    sv[k].vel = check.v;
  }
  sm.idx = 0;
  sm.confidence = 0;
  sm.kf_deviations = 0;
  /* Rising: the drogue at apogee. Falling: Apogee's descent detection
   * fires the drogue, then the main at REEF_TARGET_ALT (at once when already
   * at or below it). Never the drogue
   * timer (backup_deployments) and nothing else of a Launch. */
  store(&sm.flight, verdict == COLD_BOOT_RISING ? Coast : Apogee, Rel);
  /* Falling at or below the main's height (msg457): drogue and main now,
   * not after the descent and reefing detections. */
  g_fc_cold_main_now = verdict == COLD_BOOT_FALLING && check.h <= REEF_TARGET_ALT;
  g_fc_cold_resumed = 1U;
  fetch_or(&g_conf, option(Launch_Requested), Rel);
  __set_PRIMASK(mask);
  control_keep_baro_reference(); /* no re-zero in flight */
  descent_initialize(load(&g_conf, Acq)); /* the barometric descent filter */
  timer_update(AscentKF);
  timer_update(DescentKF);
  thread_comm_estimator_leave();
  tx_thread_resume(&estimator_thread);
  return true;
}

void cold_ref_check_gps(uint32_t fix_ms, float alt_m, float lat, float lon)
{
  if (!cold_boot_pending(&check) || fix_ms == last_fix_ms) return;
  last_fix_ms = fix_ms;
  const gps_nav nav = *(const gps_nav *)&g_gps_nav;
  const cold_boot_gps g = {
    .fix_ms = fix_ms, .alt_m = alt_m, .lat = lat, .lon = lon, .vel_d = nav.vel_d,
    .h_acc = nav.h_acc, .v_acc = nav.v_acc, .fix_type = nav.fix_type, .num_sv = nav.num_sv,
  };
  cold_boot_gps_fix(&check, &g);
}

void cold_ref_check_step(const float *accel, float pressure_pa)
{
  if (!cold_boot_pending(&check)) return;
  const fu32 conf = load(&g_conf, Acq);
  /* The operator is working the vehicle (Postinit, Launch): no cold resume;
   * Postinit ends the record, a Launch writes the next one. */
  if (current() != Startup || (conf & (option(Launch_Requested) | option(Postinit_Requested)))) {
    cold_boot_cancel(&check);
    g_cold_ref_check = COLD_BOOT_NONE;
    return;
  }
  const uint32_t t = now_ms();
  cold_boot_time(&check, check_recent);
  if (accel) cold_boot_accel(&check, accel);
  uint8_t verdict = COLD_BOOT_PENDING;
  if (pressure_pa >= COLD_REF_P_MIN_PA && pressure_pa <= COLD_REF_P_MAX_PA)
    verdict = cold_boot_baro(&check, t, pressure_pa);
  if (verdict == COLD_BOOT_PENDING) verdict = cold_boot_poll(&check, t);
  g_cold_ref_why = check.why;
  if (verdict == COLD_BOOT_PENDING) return;
  g_cold_ref_check = verdict;
  if (verdict == COLD_BOOT_GIVE_UP) {
    refused_open = true;
    give_up_end = true;
    message(id "cold boot: not airborne by the rule; automatic deployment stays off", true);
    return;
  }
  if (enable(verdict)) {
    message(verdict == COLD_BOOT_RISING
                ? id "cold boot in flight: rising; automatic deployment on (drogue at apogee)"
                : id "cold boot in flight: falling; automatic deployment on (drogue now)", true);
  } else {
    g_cold_ref_check = COLD_BOOT_GIVE_UP;
    refused_open = true;
    give_up_end = true;
    message(stop_latched(&stored)
                ? id "cold boot: operator ABORT latched; automatic deployment stays off"
            : station_aborted
                ? id "cold boot: station shows the operator's ABORT after this Launch; automatic deployment stays off"
                : id "cold boot: airborne but a hold refused it; automatic deployment stays off",
            true);
  }
}

void cold_ref_station_aborted(uint16_t time_epoch, uint64_t stamp_ms)
{
  const uint64_t key = network_stamp_key(time_epoch, stamp_ms);
  if (key <= aborted_key) return; /* none, or not later than one already seen */
  aborted_key = key;
  aborted_pending = true; /* last: the stamp is complete when this is seen */
}

bool cold_ref_flight_open(void)
{
  return stored.state == COLD_REF_LAUNCHED || cold_boot_pending(&check) || g_fc_cold_resumed != 0U ||
         refused_open;
}

/* Telemetry task: send the pending notes as critical messages. */
void cold_ref_report(void)
{
#ifdef TELEMETRY_ENABLED
  /* Only while the check is pending, and only a stamp after this record's
   * Launch (less the slack the record's own time trails the admission by). */
  if (aborted_pending && cold_boot_pending(&check) && (stored.flags & COLD_REF_F_TIME)) {
    const int after = telemetry_stamp_after(network_stamp_epoch(aborted_key),
                                            network_stamp_ms(aborted_key),
                                            stored.unix_ms - COLD_REF_ABORT_SLACK_MS,
                                            COLD_REF_TIME_ERR_US);
    if (after >= 0) aborted_pending = false;
    if (after > 0) station_aborted = true;
  }
#endif
  while (note_tail != note_head) {
    const uint32_t n = notes[note_tail % NOTE_RING];
    __asm volatile("" ::: "memory");
    ++note_tail;
    const uint32_t kind = n >> 24, reason = (n >> 16) & 0xffU, state = (n >> 8) & 0xffU,
                   flags = n & 0xffU;
    char flag_text[32];
    snprintf(flag_text, sizeof flag_text, "%s%s%s%s",
             (flags & COLD_REF_F_TIME) ? " time" : " NO-TIME",
             (flags & COLD_REF_F_BARO) ? " baro" : " NO-BARO",
             (flags & COLD_REF_F_GPS) ? " gps" : "", (flags & COLD_REF_F_PAD) ? " pad" : "");
    char text[112];
    if (kind == NOTE_BOOT) {
      snprintf(text, sizeof text, id "launch record at boot: %s%s",
               state == COLD_REF_LAUNCHED ? "LAUNCHED" : state == COLD_REF_ENDED ? "ended" : "none",
               state == COLD_REF_LAUNCHED ? flag_text : "");
    } else if (kind == NOTE_WRITTEN) {
      snprintf(text, sizeof text, id "launch record written:%s%s", flag_text,
               !(flags & COLD_REF_F_TIME) ? " (no locked network time: no cold resume this flight)"
               : !(flags & COLD_REF_F_BARO) ? " (no pad pressure: no cold resume this flight)" : "");
    } else if (kind == NOTE_ENDED) {
      snprintf(text, sizeof text, id "launch record ended: %s",
               reason == END_LANDED ? "landed" : reason == END_POSTINIT ? "Postinit"
               : reason == END_GAVE_UP ? "cold-boot check gave up" : "Stop or reset");
    } else if (kind == NOTE_LATCHED) {
      snprintf(text, sizeof text, id "cold boot: operator ABORT latched; automatic deployment stays off");
    } else {
      snprintf(text, sizeof text, id "launch record not written (store refused): no cold resume this flight");
    }
    message(text, true);
  }
}

/* Store task */

static uint64_t locked_unix_ms(void)
{
#ifdef TELEMETRY_ENABLED
  return telemetry_locked_unix_ms(COLD_REF_TIME_ERR_US);
#else
  return 0ULL;
#endif
}

static bool write_record(const cold_ref_record *r)
{
  uint8_t raw[COLD_REF_SIZE];
  cold_ref_encode(r, raw);
  if (persistent_store_set(COLD_REF_KEY, raw, sizeof raw) != LAUNCHCORE_PERSIST_OK) {
    ++g_cold_ref_errors;
    return false;
  }
  ++g_cold_ref_writes;
  set_stored(r);
  return true;
}

/* The values of the admitted flight's pad, at its admission (the reference
 * still tracks then; it freezes only at boost detection, at most about 1 Pa
 * later: docs/watchdog.md). */
static void capture(cold_ref_record *r)
{
  memset(r, 0, sizeof *r);
  r->state = COLD_REF_LAUNCHED;
  r->seq = stored.seq + 1U;
  r->epoch = fc_recovery_epoch();
  r->unix_ms = locked_unix_ms();
  if (r->unix_ms) r->flags |= COLD_REF_F_TIME;
  const float p0 = baro_ref.ref;
  if (p0 >= COLD_REF_P_MIN_PA && p0 <= COLD_REF_P_MAX_PA) {
    r->p0_pa = p0;
    r->p0_alt_m = baro_isa_height(p0, 101325.0f);
    r->flags |= COLD_REF_F_BARO;
  }
  if (baro_gps.state == BARO_GPS_LOCKED) {
    r->gps_ground_m = baro_gps.alt;
    r->flags |= COLD_REF_F_GPS;
  }
  if (fc_gps_rail(&r->pad_lat, &r->pad_lon)) r->flags |= COLD_REF_F_PAD;
}

/* The store task's state (its stack in all but name). */
static bool written, postinit_seen, cold_seen, service_started;
static unsigned tries, end_wait;
static uint32_t end_reason; /* END_*: an ENDED is due (0: none) */

/* ENDED is due: retried every COLD_REF_END_RETRY passes while the store
 * refuses it, until it lands or a new flight's LAUNCHED supersedes it. */
static void end_record(void)
{
  if (stored.state != COLD_REF_LAUNCHED) { end_reason = 0U; return; }
  if (end_wait) { --end_wait; return; }
  cold_ref_record r = stored;
  r.state = COLD_REF_ENDED;
  if (write_record(&r)) {
    if (end_reason == END_STOP && stop_timed) {
      stop_timed = false;
      g_cold_ref_stop_end_ms = now_ms() - stop_ms + 1U; /* +1: never 0 */
    }
    post_note(NOTE_ENDED, end_reason);
    end_reason = 0U;
  } else {
    end_wait = COLD_REF_END_RETRY;
  }
}

static void end_due(uint32_t reason)
{
  if (!end_reason && stored.state == COLD_REF_LAUNCHED) end_reason = reason;
}

/* One pass of the store task, every 100 ms. */
void cold_ref_service(void)
{
  if (!service_started) {
    service_started = true;
    /* A watchdog-resumed flight already wrote its record (or writes it now
     * from the restored, frozen reference). */
    written = stored.state == COLD_REF_LAUNCHED && g_fc_watchdog_resumed;
  }
  if (cold_boot_pending(&check))
    check_recent = cold_ref_recent(&stored, locked_unix_ms());
  /* A cold resume continues the flight its record describes. */
  const bool cold = g_fc_cold_resumed != 0U;
  if (cold && !cold_seen) written = true;
  cold_seen = cold;

  /* The epoch and the admission in one snapshot: an admission between two
   * separate reads would leave the latch uncleared by this flight's write. */
  const uint32_t mask = __get_PRIMASK(); __disable_irq();
  const uint32_t admitted_epoch = fc_recovery_epoch();
  const bool admitted = fc_recovery_flight_is_admitted();
  __set_PRIMASK(mask);
  if (!admitted) { written = false; tries = 0U; }
  else if (!written && tries < COLD_REF_WRITE_TRIES) {
    cold_ref_record r;
    capture(&r);
    ++tries;
    written = write_record(&r);
    if (written) {
      end_reason = 0U; /* the new flight's record supersedes any due end */
      end_wait = 0U;
      latched_end = false;
      stop_timed = false; /* a Stop of an earlier flight is not this one's */
      stop_latch_new_flight(admitted_epoch);
      post_note(NOTE_WRITTEN, 0U);
    } else if (tries == COLD_REF_WRITE_TRIES) {
      post_note(NOTE_FAILED, 0U);
    }
  }

  /* E1-E4: each only removes an enable. */
  const fu32 conf = load(&g_conf, Acq);
  const bool postinit = (conf & option(Postinit_Requested)) != 0U;
  if (current() >= Landed && current() <= Recovery) end_due(END_LANDED);       /* E1 */
  if (postinit || (current() >= Landed && current() <= Recovery)) refused_open = false;
  if (postinit && !postinit_seen) end_due(END_POSTINIT);                       /* E2 */
  postinit_seen = postinit;
  if (give_up_end) { give_up_end = false; end_due(END_GAVE_UP); }              /* E3 */
  /* E4: the operator's Stop/ABORT (or a reset) ended the flight; a later
   * brownout must not re-enable deployment against it. */
  if (stop_kick) { stop_kick = false; end_wait = 0U; } /* a new Stop: try now */
  if (fc_recovery_abort_latched() || fc_recovery_requires_new_flight() || latched_end)
    end_due(END_STOP);
  if (end_reason) end_record();
}

#ifdef SEDS_FIRMWARE_SIM_TEST
/* Simulator builds only: the simulated station never admits a Launch, so
 * write one LAUNCHED record and end it at once, through the real store
 * path (a compaction included when due, and the verify read), so the stack
 * low-water probe (cold_ref_stack_remaining) and g_cold_ref_writes cover
 * the write. Never with a LAUNCHED record already stored. */
static void sim_exercise_write(void)
{
  static unsigned sim_tries;
  if (stored.state == COLD_REF_LAUNCHED || sim_tries >= COLD_REF_WRITE_TRIES) return;
  ++sim_tries;
  cold_ref_record r;
  capture(&r);
  if (!write_record(&r)) return;
  r.state = COLD_REF_ENDED;
  while (!write_record(&r) && sim_tries++ < COLD_REF_WRITE_TRIES) tx_thread_sleep(1U);
}
#endif

/* 100 ms, or less when the operator's Stop wakes the task. */
static void wait_pass(void)
{
  ULONG got;
  if (wake_ready)
    (void)tx_event_flags_get(&wake, 1U, TX_OR_CLEAR, &got, TX_TIMER_TICKS_PER_SECOND / 10U);
  else
    tx_thread_sleep(TX_TIMER_TICKS_PER_SECOND / 10U);
}

static void cold_ref_thread_entry(ULONG input)
{
  (void)input;
#ifdef SEDS_FIRMWARE_SIM_TEST
  bool exercised = false;
#endif
  for (;;) {
    wait_pass();
#ifdef SEDS_FIRMWARE_SIM_TEST
    if (!exercised && stored.state != COLD_REF_LAUNCHED && current() == Startup) {
      sim_exercise_write();
      exercised = g_cold_ref_writes >= 2U;
    }
#endif
    cold_ref_service();
  }
}

unsigned int create_cold_ref_thread(void *byte_pool)
{
  CHAR *stack;
  wake_ready = tx_event_flags_create(&wake, "ColdRefWake") == TX_SUCCESS;
  if (tx_byte_allocate((TX_BYTE_POOL *)byte_pool, (VOID **)&stack, COLD_REF_STACK_BYTES,
                       TX_NO_WAIT) != TX_SUCCESS)
    return TX_NO_MEMORY;
  return tx_thread_create(&cold_ref_thread, "ColdRef", cold_ref_thread_entry, 0U, stack,
                          COLD_REF_STACK_BYTES, COLD_REF_PRIORITY, COLD_REF_PRIORITY,
                          TX_NO_TIME_SLICE, TX_AUTO_START);
}
