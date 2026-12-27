/* The real cold_ref.c (record writer, boot arm, check glue, enable) on the
 * host, one boot per process, the store kept in a file across boots
 * (tests/test_cold_ref.py). Usage: glue <store-file> <case> [key=value...] */
#include "glue_stub.h"
#include "cold_ref.h"
#include "cold_boot_rule.h"
#include "baro_reference.h"
#include "fc_recovery_owner.h"
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

state_vec sv[STATE_HISTORY];
state_machine sm;
volatile fu32 g_conf;
volatile gps_nav g_gps_nav;
TX_THREAD estimator_thread;
uint32_t stub_now_ms;
uint64_t stub_unix_ms;
bool stub_admitted, stub_can_actuate = true, stub_admit_refuses, stub_store_fails, stub_stopped;
uint32_t stub_resumed;
int stub_admit_calls, stub_descent_calls, stub_resume_calls, stub_keep_calls, stub_retire_calls,
    stub_irq_depth;
static const char *store_path;
static char bkp_path[512];
stub_pwr_t stub_pwr;
stub_rcc_t stub_rcc;
stub_tamp_t stub_tamp;
static int stop_in_write; /* the operator's Stop arrives during this store write */
static int eval_in_write; /* the estimator's eval stop ends the admission during this write */
static int fail_sets; /* this many store writes fail first (-1: all) */
static int sets;

/* The firmware's latch setter (cold_ref.c); weak here only so this glue
 * still builds against a cold_ref.c without it (the fail-first check). */
__attribute__((weak)) void cold_ref_stop_latch_locked(void) {}
__attribute__((weak)) void cold_ref_stop_wake(void) {}
__attribute__((weak)) volatile uint32_t g_cold_ref_stop_end_ms;
__attribute__((weak)) void cold_ref_station_aborted(uint16_t time_epoch, uint64_t stamp_ms)
{
  (void)time_epoch; (void)stamp_ms;
}
/* The station's Aborted, as flight_state_cache.c's persist_update hands it
 * over (authorized, in order): stamp in network Unix ms, epoch 0; delivered
 * at aborted_at s into a fly. */
static uint64_t aborted_stamp, aborted_stamp2;
static double aborted_at = -1.0;
/* The store task's own loop, run for a bounded number of waits. */
static void (*thread_entry)(ULONG);
static jmp_buf loop_exit;
static int loop_waits = -1; /* waits left before the loop is left (-1: not running) */
static uint32_t last_set_ms;
static void loop_wait(ULONG ticks, bool woken)
{
  if (loop_waits >= 0 && loop_waits-- == 0) longjmp(loop_exit, 1);
  if (!woken) stub_now_ms += (uint32_t)ticks; /* TX_TIMER_TICKS_PER_SECOND is 1000 */
}
static void run_task(int waits)
{
  loop_waits = waits;
  if (!setjmp(loop_exit)) thread_entry(0U);
  loop_waits = -1;
}
static void stub_stop(void);

uint32_t now_ms(void) { return stub_now_ms; }
void message(const char *text, bool important) { (void)important; fprintf(stderr, "%s\n", text); }
void descent_initialize(fu32 conf) { (void)conf; ++stub_descent_calls; }
void timer_update(int which) { (void)which; }
UINT tx_thread_resume(TX_THREAD *t) { if (t == &estimator_thread) ++stub_resume_calls; return 0; }
UINT tx_thread_sleep(ULONG ticks) { loop_wait(ticks, false); return 0; }
UINT tx_event_flags_create(TX_EVENT_FLAGS_GROUP *g, CHAR *name) { (void)name; g->flags = 0U; return TX_SUCCESS; }
UINT tx_event_flags_set(TX_EVENT_FLAGS_GROUP *g, ULONG flags, UINT option)
{
  (void)option; g->flags |= (unsigned)flags; return TX_SUCCESS;
}
UINT tx_event_flags_get(TX_EVENT_FLAGS_GROUP *g, ULONG requested, UINT option, ULONG *actual,
                        ULONG wait)
{
  const bool set = (g->flags & requested) != 0U;
  *actual = g->flags;
  if (set && option == TX_OR_CLEAR) g->flags &= ~(unsigned)requested;
  loop_wait(wait, set);
  return set ? TX_SUCCESS : TX_NO_EVENTS;
}
UINT tx_byte_allocate(TX_BYTE_POOL *pool, VOID **p, ULONG size, ULONG wait)
{
  (void)pool; (void)wait; *p = malloc(size); return *p ? TX_SUCCESS : TX_NO_MEMORY;
}
UINT tx_thread_create(TX_THREAD *t, CHAR *name, void (*entry)(ULONG), ULONG input, VOID *stack,
                      ULONG size, UINT prio, UINT preempt, ULONG slice, UINT start)
{
  (void)t; (void)name; (void)input;
  thread_entry = entry; (void)size; (void)preempt; (void)slice; (void)start;
  free(stack);
  return prio == 6U ? TX_SUCCESS : 1U;
}
static uint32_t primask;
uint32_t __get_PRIMASK(void) { return primask; }
void __disable_irq(void) { primask = 1U; ++stub_irq_depth; }
void __set_PRIMASK(uint32_t mask) { primask = mask; }
static int estimator_guard;
void thread_comm_estimator_enter(void) { ++estimator_guard; }
void thread_comm_estimator_leave(void) { --estimator_guard; }
bool fc_watchdog_can_actuate(void) { return stub_can_actuate; }
uint64_t telemetry_locked_unix_ms(uint32_t max_error_us)
{
  return max_error_us == COLD_REF_TIME_ERR_US ? stub_unix_ms : 0ULL;
}
/* One time base (epoch 0) and no steps: the stamp is network Unix ms. */
int telemetry_stamp_after(uint16_t time_epoch, uint64_t stamp_ms, uint64_t since_unix_ms,
                          uint32_t max_error_us)
{
  if (!telemetry_locked_unix_ms(max_error_us) || time_epoch != 0U) return -1;
  return stamp_ms > since_unix_ms ? 1 : 0;
}

launchcore_persist_status_t persistent_store_get(uint32_t key, void *value, size_t *value_size)
{
  if (key != COLD_REF_KEY) return LAUNCHCORE_PERSIST_NOT_FOUND;
  FILE *f = fopen(store_path, "rb");
  if (!f) return LAUNCHCORE_PERSIST_NOT_FOUND;
  uint8_t raw[64];
  const size_t n = fread(raw, 1, sizeof raw, f);
  fclose(f);
  if (n == 1U && raw[0] == 'X') return LAUNCHCORE_PERSIST_CORRUPT; /* damaged store */
  if (n > *value_size) return LAUNCHCORE_PERSIST_IO;
  memcpy(value, raw, n);
  *value_size = n;
  return LAUNCHCORE_PERSIST_OK;
}

launchcore_persist_status_t persistent_store_set(uint32_t key, const void *value, size_t value_size)
{
  if (key != COLD_REF_KEY || primask) return LAUNCHCORE_PERSIST_IO; /* never under the IRQ mask */
  ++sets;
  if (stop_in_write && sets > stop_in_write) return LAUNCHCORE_PERSIST_IO; /* ENDED never lands */
  if (stop_in_write && sets == stop_in_write) stub_stop();
  if (eval_in_write && sets == eval_in_write) stub_admitted = false; /* no epoch change */
  if (fail_sets < 0 || sets <= fail_sets) return LAUNCHCORE_PERSIST_IO;
  FILE *f = fopen(store_path, "wb");
  if (!f) return LAUNCHCORE_PERSIST_IO;
  fwrite(value, 1, value_size, f);
  fclose(f);
  last_set_ms = stub_now_ms;
  return LAUNCHCORE_PERSIST_OK;
}

/* fc_recovery_owner.c boundaries */
static uint32_t epoch = 7U;
/* A station Launch admitted by a higher-priority task the first time the
 * store task reads the epoch outside the IRQ mask (it cannot run inside). */
static bool preempt_launch;
static void admit_launch(void) { preempt_launch = false; ++epoch; stub_admitted = true; }
uint32_t fc_recovery_epoch(void)
{
  const uint32_t e = epoch;
  if (preempt_launch && !primask && !stub_admitted) admit_launch();
  return e;
}
bool fc_recovery_flight_is_admitted(void) { return stub_admitted; }
bool fc_recovery_admit_cold_resume(void)
{
  ++stub_admit_calls;
  if (!primask || estimator_guard != 1 || stub_admit_refuses) return false;
  stub_admitted = true;
  return true;
}
void fc_recovery_ota_reset_retire_locked(void) { ++stub_retire_calls; }
/* An operator Stop/ABORT latches manual_stop and requires a new flight. */
bool fc_recovery_abort_latched(void) { return stub_stopped; }
/* fc_recovery_manual_stop_original_utc(): under the IRQ mask, the epoch
 * advances, the admission ends, and the backup-domain latch is set. */
static void stub_stop(void)
{
  const uint32_t mask = __get_PRIMASK(); __disable_irq();
  ++epoch;
  stub_admitted = false;
  stub_stopped = true;
  cold_ref_stop_latch_locked();
  __set_PRIMASK(mask);
  cold_ref_stop_wake(); /* after the mask, as the owner does */
}
bool fc_recovery_requires_new_flight(void) { return stub_stopped; }
void control_keep_baro_reference(void) { ++stub_keep_calls; }
bool fc_gps_rail(float *lat, float *lon) { *lat = 43.0f; *lon = -78.8f; return true; }

#define P0 91000.0
static double pressure_at(double h)
{
  const double t_pad = 288.15 * pow(P0 / 101325.0, 0.190263);
  return P0 * pow(1.0 - 0.0065 * h / t_pad, 5.25588);
}

static uint32_t seed = 1U;
static double noise(void)
{
  seed = seed * 1103515245U + 12345U;
  return ((double)((seed >> 8) & 0xffffU) / 65535.0 - 0.5) * 2.0;
}

/* Run the acquisition (25 Hz baro, 100 Hz accel) and the store task (10 Hz)
 * for dur s of a profile. */
static void fly(const char *profile, double dur, const char *postinit_at)
{
  const double t_postinit = postinit_at ? atof(postinit_at) : -1.0;
  for (uint32_t ms = 0; ms <= (uint32_t)(dur * 1000.0); ms += 10U) {
    stub_now_ms = 1000U + ms;
    const double t = ms / 1000.0;
    if (t_postinit >= 0.0 && t >= t_postinit) g_conf |= option(Postinit_Requested);
    if (aborted_at >= 0.0 && t >= aborted_at) {
      cold_ref_station_aborted(0U, aborted_stamp);
      if (aborted_stamp2) cold_ref_station_aborted(0U, aborted_stamp2); /* same pass */
      aborted_at = -1.0;
    }
    double h = 0.0, g = 1.0;
    if (!strcmp(profile, "drogue")) h = 900.0 - 25.0 * t;
    else if (!strcmp(profile, "low")) h = 440.0 - 25.0 * t;    /* below the main */
    else if (!strcmp(profile, "reach")) h = 520.0 - 25.0 * t;  /* reaches it in the check */
    else if (!strcmp(profile, "above")) h = 560.0 - 25.0 * t;  /* still above it */
    else if (!strcmp(profile, "boost")) { h = 100.0 + 50.0 * t + 25.0 * t * t; g = 6.0; }
    float a[3] = { (float)(0.02 * noise()), (float)(0.02 * noise()), (float)(9.80665 * g) };
    float p = NAN;
    if (ms % 40U == 0U) p = (float)(pressure_at(h) + 2.0 * noise());
    if (cold_ref_check_pending()) cold_ref_check_step(a, p);
    if (ms % 100U == 0U) cold_ref_service();
    if (ms % 20U == 0U) cold_ref_report(); /* the telemetry task's loop */
  }
}

static void report(void)
{
  printf("check=%u why=%u state=%u writes=%u errors=%u flight=%u conf=%u cold=%u "
         "admit=%d descent=%d resume=%d keep=%d retire=%d ref=%.1f zero=%.1f frozen=%.0f "
         "admitted=%d alt=%.1f vel=%.1f mainnow=%u\n",
         (unsigned)g_cold_ref_check, (unsigned)g_cold_ref_why, (unsigned)g_cold_ref_state,
         (unsigned)g_cold_ref_writes, (unsigned)g_cold_ref_errors, (unsigned)sm.flight,
         (unsigned)g_conf, (unsigned)g_fc_cold_resumed, stub_admit_calls, stub_descent_calls,
         stub_resume_calls, stub_keep_calls, stub_retire_calls, baro_ref.ref, baro_ref.zero,
         baro_ref.frozen, stub_admitted, sv[0].alt, sv[0].vel, (unsigned)g_fc_cold_main_now);
  printf("check=%u open=%d\n", (unsigned)g_cold_ref_check, (int)cold_ref_flight_open());
  printf("check=%u latch=%u cover=%u\n", (unsigned)g_cold_ref_check,
         stub_tamp.BKP30R == UINT32_C(0x53544F50) ? 1U : stub_tamp.BKP30R ? 9U : 0U,
         (unsigned)stub_tamp.BKP31R);
  uint8_t raw[COLD_REF_SIZE];
  size_t size = sizeof raw;
  cold_ref_record r;
  if (persistent_store_get(COLD_REF_KEY, raw, &size) == LAUNCHCORE_PERSIST_OK &&
      cold_ref_decode(raw, size, &r))
    printf("record state=%u flags=%u seq=%u epoch=%u unix=%llu p0=%.1f ground=%.1f lat=%.2f\n",
           r.state, r.flags, (unsigned)r.seq, (unsigned)r.epoch, (unsigned long long)r.unix_ms,
           r.p0_pa, r.gps_ground_m, r.pad_lat);
  else
    printf("record none\n");
}

int main(int argc, char **argv)
{
  if (argc < 3) return 2;
  store_path = argv[1];
  snprintf(bkp_path, sizeof bkp_path, "%s.bkp", store_path);
  FILE *bf = fopen(bkp_path, "rb");
  if (bf) { uint32_t b[2] = { 0, 0 }; if (fread(b, sizeof b, 1, bf) == 1) { stub_tamp.BKP30R = b[0]; stub_tamp.BKP31R = b[1]; } fclose(bf); }
  const char *c = argv[2];
  uint32_t reset_flags = 0U;
  const char *profile = "pad", *postinit_at = NULL;
  double dur = 36.0;
  stub_unix_ms = 1767000000000ULL;
  for (int i = 3; i < argc; ++i) {
    const char *kv = argv[i], *v = strchr(kv, '=');
    if (!v) return 2;
    ++v;
    if (!strncmp(kv, "reset=", 6)) reset_flags = !strcmp(v, "iwdg") ? RCC_RSR_IWDGRSTF : 0U;
    else if (!strncmp(kv, "resumed=", 8)) stub_resumed = (uint32_t)atoi(v);
    else if (!strncmp(kv, "actuate=", 8)) stub_can_actuate = atoi(v) != 0;
    else if (!strncmp(kv, "unix=", 5)) stub_unix_ms = strtoull(v, NULL, 10);
    else if (!strncmp(kv, "refuse=", 7)) stub_admit_refuses = atoi(v) != 0;
    else if (!strncmp(kv, "fail=", 5)) fail_sets = atoi(v);
    else if (!strncmp(kv, "profile=", 8)) profile = v;
    else if (!strncmp(kv, "dur=", 4)) dur = atof(v);
    else if (!strncmp(kv, "postinit=", 9)) postinit_at = v;
    else if (!strncmp(kv, "admitted=", 9)) stub_admitted = atoi(v) != 0;
    else if (!strncmp(kv, "latch=", 6)) { stub_tamp.BKP30R = UINT32_C(0x53544F50); stub_tamp.BKP31R = (uint32_t)atoi(v); }
    else if (!strncmp(kv, "aborted=", 8)) aborted_stamp = strtoull(v, NULL, 10);
    else if (!strncmp(kv, "aborted_at=", 11)) aborted_at = atof(v);
    else if (!strncmp(kv, "aborted2=", 9)) aborted_stamp2 = strtoull(v, NULL, 10);
    else if (!strncmp(kv, "vbat=", 5)) { if (!atoi(v)) stub_tamp.BKP30R = stub_tamp.BKP31R = 0U; }
    else return 2;
  }
  baro_ref.ref = (float)P0;
  baro_gps.state = BARO_GPS_LOCKED;
  baro_gps.alt = 180.0f;
  sm.flight = Startup;

  /* main.c order: read the record, then the watchdog boot, then arm. */
  cold_ref_boot_read();
  cold_ref_boot_arm(reset_flags);
  if (create_cold_ref_thread(&(TX_BYTE_POOL){ 0 }) != TX_SUCCESS) return 3;

  if (!strcmp(c, "launch")) {
    /* A station-admitted Launch (HITL or flight): the owner admits it, the
     * FSM moves on; the store task writes within its next passes. */
    stub_admitted = true;
    sm.flight = Launch;
    for (int k = 0; k < 20; ++k) { stub_now_ms += 100U; cold_ref_service(); }
  } else if (!strcmp(c, "launch_eval")) {
    /* A Launch whose admission the estimator's eval stop ends (no operator
     * Stop, no epoch change) while its LAUNCHED write is in progress. */
    eval_in_write = sets + 1;
    stub_admitted = true;
    sm.flight = Launch;
    for (int k = 0; k < 20; ++k) { stub_now_ms += 100U; cold_ref_service(); }
  } else if (!strcmp(c, "new_flight")) {
    /* Launch, reset to Startup (owner drops admission), Launch again. */
    for (int round = 0; round < 2; ++round) {
      stub_admitted = true;
      for (int k = 0; k < 5; ++k) cold_ref_service();
      stub_admitted = false;
      for (int k = 0; k < 5; ++k) cold_ref_service();
    }
  } else if (!strcmp(c, "kalman_start")) {
    /* Operator Kalman start, FAKESTATION or internal Launch: no admission. */
    sm.flight = Launch;
    for (int k = 0; k < 50; ++k) cold_ref_service();
  } else if (!strcmp(c, "landed")) {
    stub_admitted = true;
    for (int k = 0; k < 5; ++k) cold_ref_service();
    sm.flight = Landed;
    for (int k = 0; k < 5; ++k) cold_ref_service();
  } else if (!strcmp(c, "abort")) {
    /* Launch, then the operator's ABORT (manual stop) in flight. */
    stub_admitted = true;
    sm.flight = Launch;
    for (int k = 0; k < 5; ++k) cold_ref_service();
    stub_stop();
    for (int k = 0; k < 5; ++k) cold_ref_service();
  } else if (!strcmp(c, "abort_unwritten")) {
    /* The ABORT, then power is lost before ENDED reaches flash: modelled by
     * a store that refuses every write after the LAUNCHED one. */
    stub_admitted = true;
    sm.flight = Launch;
    for (int k = 0; k < 5; ++k) cold_ref_service();
    fail_sets = -1;
    stub_stop();
    for (int k = 0; k < 30; ++k) cold_ref_service();
  } else if (!strcmp(c, "abort_in_write")) {
    /* The ABORT arrives while the admitted flight's LAUNCHED write is in
     * progress (after the store task saw the admission); ENDED never lands. */
    stop_in_write = 1;
    stub_admitted = true;
    sm.flight = Launch;
    for (int k = 0; k < 30; ++k) cold_ref_service();
  } else if (!strcmp(c, "abort_wake") || !strcmp(c, "abort_wake_retry")) {
    /* The store task's own loop: Launch, then the operator's Stop; how long
     * after the Stop does ENDED land? abort_wake_retry: an earlier ENDED
     * (Landed) is in its 1 s retry wait when the Stop comes. */
    stub_admitted = true;
    sm.flight = Launch;
    run_task(5);
    if (c[10] == '_') {
      sm.flight = Landed;
      fail_sets = sets + 1;
      run_task(2);
      sm.flight = Launch;
    }
    const uint32_t stop_at = stub_now_ms;
    stub_stop();
    run_task(3);
    printf("check=%u ended_after=%d stop_end=%u\n", (unsigned)g_cold_ref_check,
           (int)(last_set_ms - stop_at), (unsigned)g_cold_ref_stop_end_ms);
  } else if (!strcmp(c, "stale_stop")) {
    /* A Stop with no record (nothing to end); later a new flight's record,
     * ended by a reset (requires a new flight, no Stop wake). */
    stub_stop();
    for (int k = 0; k < 3; ++k) cold_ref_service();
    stub_stopped = false;
    stub_tamp.BKP30R = stub_tamp.BKP31R = 0U;
    stub_admitted = true;
    sm.flight = Launch;
    for (int k = 0; k < 3; ++k) cold_ref_service();
    stub_now_ms += 5000U;
    stub_admitted = false;
    stub_stopped = true; /* the reset's new-flight requirement */
    for (int k = 0; k < 3; ++k) cold_ref_service();
    printf("check=%u stop_end=%u\n", (unsigned)g_cold_ref_check, (unsigned)g_cold_ref_stop_end_ms);
  } else if (!strcmp(c, "launch_preempt")) {
    /* A new flight after an old ABORT, its admission landing between the
     * store task's epoch and admission reads if they are not one snapshot. */
    preempt_launch = true;
    sm.flight = Launch;
    for (int k = 0; k < 5; ++k) {
      cold_ref_service();
      if (preempt_launch) admit_launch(); /* between passes instead */
    }
  } else if (!strcmp(c, "landed_only") || !strcmp(c, "postinit_only")) {
    /* No admission this boot: Landed, or the operator's Postinit. */
    if (c[0] == 'l') sm.flight = Landed;
    else g_conf |= option(Postinit_Requested);
    for (int k = 0; k < 30; ++k) cold_ref_service();
  } else if (!strcmp(c, "end_retry")) {
    /* Landed while the store refuses: ENDED is retried every
     * COLD_REF_END_RETRY passes, not every pass. */
    stub_admitted = true;
    for (int k = 0; k < 5; ++k) cold_ref_service();
    fail_sets = sets + 1000;
    sm.flight = Landed;
    for (int k = 0; k < 55; ++k) cold_ref_service();
    printf("sets=%d\n", sets);
    fail_sets = 0;
    for (int k = 0; k < 11; ++k) cold_ref_service();
  } else if (!strcmp(c, "postinit")) {
    stub_admitted = true;
    for (int k = 0; k < 5; ++k) cold_ref_service();
    g_conf |= option(Postinit_Requested);
    for (int k = 0; k < 5; ++k) cold_ref_service();
  } else if (!strcmp(c, "fly")) {
    fly(profile, dur, postinit_at);
    if (g_fc_cold_resumed) {
      /* The flight lands: E1 ends the record. */
      sm.flight = Landed;
      cold_ref_service();
    }
  } else if (!strcmp(c, "fly_only")) {
    fly(profile, dur, postinit_at);
  } else if (strcmp(c, "boot")) {
    return 2;
  }
  cold_ref_report(); /* the telemetry task's notes, to stderr */
  report();
  bf = fopen(bkp_path, "wb");
  if (bf) { const uint32_t b[2] = { stub_tamp.BKP30R, stub_tamp.BKP31R }; fwrite(b, sizeof b, 1, bf); fclose(bf); }
  return 0;
}
