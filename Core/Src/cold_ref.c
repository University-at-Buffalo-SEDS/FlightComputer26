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
#ifdef TELEMETRY_ENABLED
#include "telemetry.h"
#endif
#include <math.h>
#include <string.h>

#define id "CB "
#define COLD_REF_WRITE_TRIES 10U

volatile uint32_t g_cold_ref_state __attribute__((used));
volatile uint32_t g_cold_ref_check __attribute__((used));
volatile uint32_t g_cold_ref_why __attribute__((used));
volatile uint32_t g_cold_ref_writes __attribute__((used));
volatile uint32_t g_cold_ref_errors __attribute__((used));
volatile uint32_t g_fc_cold_resumed __attribute__((used));
volatile uint32_t g_fc_cold_main_now __attribute__((used));

/* The newest stored record, as read at boot and as written since. Only the
 * store task writes it after boot. */
static cold_ref_record stored;
/* The check (acquisition task only) and its hand-offs to the store task. */
static cold_boot_rule check;
static volatile bool check_recent;  /* store task -> acquisition */
static volatile bool give_up_end;   /* acquisition -> store task (E3) */
static uint32_t last_fix_ms;
static TX_THREAD cold_ref_thread;

void control_keep_baro_reference(void);

static void set_stored(const cold_ref_record *r)
{
  stored = *r;
  g_cold_ref_state = r->state;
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
}

void cold_ref_boot_arm(uint32_t reset_flags)
{
  g_cold_ref_check = COLD_BOOT_NONE;
  /* A watchdog reset resumes or is refused by its own checkpoint path: a
   * refused resume never gets automatic deployment (2026-12-26). */
  if (reset_flags & RCC_RSR_IWDGRSTF) return;
  if (g_fc_watchdog_resumed || !fc_watchdog_can_actuate() || !cold_ref_enabling(&stored)) return;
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
  if (!idle || !fc_watchdog_can_actuate() || !fc_recovery_admit_cold_resume()) {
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
    give_up_end = true;
    message(id "cold boot: airborne but a hold refused it; automatic deployment stays off", true);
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

static void end_record(void)
{
  if (stored.state != COLD_REF_LAUNCHED) return;
  cold_ref_record r = stored;
  r.state = COLD_REF_ENDED;
  (void)write_record(&r);
}

/* The store task's state (its stack in all but name). */
static bool written, postinit_seen, cold_seen, service_started;
static unsigned tries;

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

  const bool admitted = fc_recovery_flight_is_admitted();
  if (!admitted) { written = false; tries = 0U; }
  else if (!written && tries < COLD_REF_WRITE_TRIES) {
    cold_ref_record r;
    capture(&r);
    ++tries;
    written = write_record(&r);
  }

  /* E1-E3: each only removes an enable. */
  const fu32 conf = load(&g_conf, Acq);
  const bool postinit = (conf & option(Postinit_Requested)) != 0U;
  if (current() >= Landed && current() <= Recovery) end_record();
  if (postinit && !postinit_seen) end_record();
  postinit_seen = postinit;
  if (give_up_end) { give_up_end = false; end_record(); }
}

static void cold_ref_thread_entry(ULONG input)
{
  (void)input;
  for (;;) {
    tx_thread_sleep(TX_TIMER_TICKS_PER_SECOND / 10U);
    cold_ref_service();
  }
}

unsigned int create_cold_ref_thread(void *byte_pool)
{
  CHAR *stack;
  if (tx_byte_allocate((TX_BYTE_POOL *)byte_pool, (VOID **)&stack, COLD_REF_STACK_BYTES,
                       TX_NO_WAIT) != TX_SUCCESS)
    return TX_NO_MEMORY;
  return tx_thread_create(&cold_ref_thread, "ColdRef", cold_ref_thread_entry, 0U, stack,
                          COLD_REF_STACK_BYTES, COLD_REF_PRIORITY, COLD_REF_PRIORITY,
                          TX_NO_TIME_SLICE, TX_AUTO_START);
}
