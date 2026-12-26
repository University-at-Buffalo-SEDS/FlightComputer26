/* Core/Src/estimator_thread.c */

#include "platform.h"
#include "board_watchdog.h"
#include "fc_watchdog_recovery.h"
#include "fc_recovery_owner.h"
#include "fctypes.h"
#include "fcstructs.h"
#include "FC-Threads.h"
#include "fccommon.h"
#include "fcapi.h"
#include "fcconfig.h"
#include "sweetbench.h"
#include "fc_estimator_status.h"
#include "ground_test.h"
#include "thread_comm.h"
#include "rud_detect.h"
#include "sensor_plausibility.h"
#include "deploy_backup.h"
#include "cold_ref.h"

#define id "EV "


TX_THREAD estimator_thread;
TX_EVENT_FLAGS_GROUP eval_stage;

void cm_align *kfpool_buf = NULL;

kf_svec sv[STATE_HISTORY] = {0};
sv_meta sm = {Startup, G_Startup, 0, 0, 0};

static stats extremes = {0};

/* The drogue timer arms only once a measured altitude has shown flight
 * (BACKUP_ARM_ALT): a false Launch detection on the pad, after a misfire,
 * must never fire a chute there. Kept across a watchdog restart. */
static uint8_t backup_armed;

#if BOARD_WATCHDOG_ENABLE
const fc_resume_region fc_resume_evaluation[] = {
  FC_RESUME_REGION(sv),
  FC_RESUME_REGION(sm),
  FC_RESUME_REGION(extremes),
  FC_RESUME_REGION(backup_armed),
  /* A watchdog restart of a cold-resumed flight stays one (cold_ref.h): no
   * drogue timer, no IMU input in its Coast. */
  FC_RESUME_REGION(g_fc_cold_resumed),
  { NULL, 0U }
};
#endif


#ifndef NDEBUG
uncached volatile float kalt, kvel;
#endif


/* Break-up (RUD) detector, rud_detect.h: armed from Launch until Apogee,
 * while the ascent filter (and so the IMU) runs. On a detection the
 * estimator stops itself (fc_recovery_request_eval_stop): no
 * automatic drogue or main after it; the operator's manual Deploy/Expand
 * stay available. */
static rud_state rud;
volatile uint32_t g_fc_rud_aborts __attribute__((used, externally_visible));

/* One faulty sensor must not cost the chutes (sensor_plausibility.h), and
 * neither must two (deploy_backup.h, docs/rud-abort.md section 6). */
static plaus_state plaus;
static backup_dr dr;
volatile uint8_t g_fc_sensor_fallback __attribute__((used, externally_visible));
volatile uint32_t g_fc_backup_drogues __attribute__((used, externally_visible));
/* GPS vertical velocity measurements taken / refused by the gate. */
volatile uint32_t g_fc_gps_vel_used __attribute__((used, externally_visible));
/* Descent steps predicted with the IMU, ascent GPS altitude updates used, and
 * IMU-silent climb steps that took a GPS fix (host replay, diagnostics). */
volatile uint32_t g_fc_desc_imu_steps __attribute__((used, externally_visible));
volatile uint32_t g_fc_gps_alt_used __attribute__((used, externally_visible));
volatile uint32_t g_fc_gps_climb_steps __attribute__((used, externally_visible));
volatile uint32_t g_fc_gps_vel_gated __attribute__((used, externally_visible));
#define GPS_FRESH_MS 2000U
/* A GPS altitude that has not moved for this long is a held, stale fix. */
#define GPS_STUCK_MS 2000U
/* The estimator wakes at least once per barometer period (Baro_ODR_25); a
 * sensor that delivers nothing for EST_SILENT_MS is silent. */
#define EST_STEP_MS   40U
#define EST_SILENT_MS 200U

static uint32_t last_imu_ms, last_baro_ms, last_step_ms;
static float dt;   /* the last filter step's */
/* The ascent filter carried forward from its last clean barometer step by
 * the IMU alone: where it re-seats when the barometer turns implausible. */
static struct { float alt, vel; bool have, baro_was_ok; } imu_track;
static struct { float sea; uint32_t moved_ms; bool seen; } gps_watch;
static struct {
  uint32_t fix_ms; bool seen;
  bool distrusted; uint8_t streak;                 /* the barometer cross-check */
  uint32_t gps_t[16]; float gps_v[16]; uint8_t gps_head, gps_n;
  uint32_t baro_t[32]; float baro_h[32]; uint8_t baro_head, baro_n;
} gps_vel;
/* Descent: the IMU's specific force magnitude, averaged between steps. */
static struct { float sum, last_a; uint16_t n; uint32_t last_ms; bool have; } desc_imu;
/* The last fix the climb's GPS altitude update and IMU-silent steps used. */
static struct { uint32_t alt_ms, step_ms, desc_ms; bool alt_seen, step_seen, desc_seen; } gps_use;

/* A fresh barometer sample, with the accelerometer sample when a fresh one
 * arrived since the last barometer sample (else none: a stopped IMU keeps
 * its last value, which must not count as live), for the resume's
 * live-sensor check (resume_check.h); nothing once it decided. */
static inline void resume_note(uint32_t t)
{
#if BOARD_WATCHDOG_ENABLE
  static uint32_t seen;
  if (!fc_watchdog_resume_unverified()) return;
  fc_lock(&meas_locks[IMU]);
  const uint32_t n = g_accl_samples;
  const float a[3] = { meas.accl.x, meas.accl.y, meas.accl.z };
  fc_unlock(&meas_locks[IMU]);
  const bool fresh = n != seen;
  seen = n;
  fc_watchdog_resume_baro(t, meas.baro.alt, fresh ? a : NULL);
#else
  (void)t;
#endif
}

static inline bool ekf_velocity_trusted(void) { return plaus_imu_ok(&plaus); }
static inline bool barometer_trusted(void) { return plaus_baro_ok(&plaus); }
/* IMU and barometer both silent, the climb stepping on GPS fixes
 * (estimator_ascent_baro_only): a fix used within GPS_FRESH_MS. */
static inline bool gps_climb_active(void)
{
  return plaus.imu_silent && !barometer_trusted() && gps_use.step_seen &&
         (uint32_t)(now_ms() - gps_use.step_ms) < GPS_FRESH_MS;
}
/* With none, nothing can find Apogee: the drogue timer does. On the IMU
 * alone, not before the last clean barometer state could have reached it. */
static inline bool apogee_source_trusted(void)
{
  return barometer_trusted() ||
         (ekf_velocity_trusted() && backup_apogee_possible(&dr, now_ms())) ||
         gps_climb_active();
}

static inline void note_fallback(void)
{
  g_fc_sensor_fallback = (uint8_t)((plaus_baro_ok(&plaus) ? 0U : 1U) |
                                   (plaus_velocity_ok(&plaus) ? 0U : 2U) |
                                   (plaus.imu_stuck || plaus.imu_silent ? 4U : 0U) |
                                   (dr.active ? 8U : 0U));
}

static inline void sensor_verdicts_reset(void)
{
  plaus_reset(&plaus);
  backup_armed = 0U;
  backup_dr_reset(&dr);
  last_imu_ms = last_baro_ms = last_step_ms = now_ms();
  gps_watch.seen = false;
  memset(&gps_vel, 0, sizeof gps_vel);
  memset(&desc_imu, 0, sizeof desc_imu);
  memset(&gps_use, 0, sizeof gps_use);
  imu_track.have = false;
  imu_track.baro_was_ok = true;
}

/* A fresh GPS fix whose altitude still moves: GPS_FRESH_MS since the last
 * packet, and it changed within GPS_STUCK_MS (a receiver without a solution
 * that repeats its last fix is stale too). */
static inline bool gps_trusted(uint32_t t)
{
  if (!gps_watch.seen) { gps_watch.seen = true; gps_watch.sea = meas.gps.sea; gps_watch.moved_ms = t - GPS_STUCK_MS; }
  else if (meas.gps.sea != gps_watch.sea) { gps_watch.sea = meas.gps.sea; gps_watch.moved_ms = t; }
  /* Fresh: the receiver read it within GPS_FRESH_MS (the RF board's stamp;
   * arrival without network time). Only an absurd reported vertical accuracy
   * is refused (the update weights the rest by it; unknown, NMEA: passes). */
  const bool accurate = g_gps_nav.v_acc < 0.0f || g_gps_nav.v_acc <= GPS_MAX_VACC_M;
  return (uint32_t)(now_ms() - g_gps_fix_ms) < GPS_FRESH_MS && accurate &&
         (uint32_t)(t - gps_watch.moved_ms) < GPS_STUCK_MS;
}

/* A new GPS_NAV fix's vertical velocity as a measurement (fcconfig.h
 * GPS_VEL_*): each fix once, fresh within the state history, with a usable
 * reported speed accuracy. The innovation is taken against the filter's own
 * velocity at the fix time (interpolated in the history, which holds the
 * steps before this one), and the correction applied to the current state:
 * a delayed fix compares like with like, so a deployment or apogee between
 * the fix and now does not read as an error. */
/* A trusted barometer sample, for the GPS velocity cross-check. */
static void gps_vel_note_baro(uint32_t t, float alt)
{
  gps_vel.baro_t[gps_vel.baro_head] = t;
  gps_vel.baro_h[gps_vel.baro_head] = alt;
  gps_vel.baro_head = (uint8_t)((gps_vel.baro_head + 1U) % 32U);
  if (gps_vel.baro_n < 32U) ++gps_vel.baro_n;
}

/* The barometer's altitude trend (least squares, m/s) and the mean GPS
 * velocity over the GPS_VEL_WINDOW_MS ending at the newest fix; false if
 * either has too few samples there. */
static bool gps_vel_window(float *baro_v, float *gps_v)
{
  if (!gps_vel.gps_n) return false;
  const uint32_t end = gps_vel.gps_t[(gps_vel.gps_head + 15U) % 16U];
  const uint32_t start = end - GPS_VEL_WINDOW_MS;
  float sg = 0.0f; unsigned ng = 0;
  for (unsigned i = 0; i < gps_vel.gps_n; ++i)
    if ((uint32_t)(gps_vel.gps_t[i] - start) <= GPS_VEL_WINDOW_MS) { sg += gps_vel.gps_v[i]; ++ng; }
  float st = 0.0f, sh = 0.0f, stt = 0.0f, sth = 0.0f; unsigned nb = 0;
  for (unsigned i = 0; i < gps_vel.baro_n; ++i)
  {
    const uint32_t rel = gps_vel.baro_t[i] - start;
    if (rel > GPS_VEL_WINDOW_MS) continue;
    const float x = (float)rel * 0.001f, y = gps_vel.baro_h[i];
    st += x; sh += y; stt += x * x; sth += x * y; ++nb;
  }
  if (ng < 5U || nb < 12U) return false;
  const float den = (float)nb * stt - st * st;
  if (!(den > 1e-6f)) return false;
  *baro_v = ((float)nb * sth - st * sh) / den;
  *gps_v = sg / (float)ng;
  return true;
}

/* The filter's velocity (vel) or altitude at a GPS fix's epoch: its
 * arrival on the FC (fix_ms) less GPS_VEL_LATENCY_MS, interpolated in the
 * state history. False: older than the history. */
static bool history_at(uint32_t fix_ms, bool vel, float *out)
{
  const float step_ms = dt > 0.0f ? dt * 1000.0f : (float)EST_STEP_MS;
  const float back = (float)(uint32_t)(now_ms() - fix_ms + GPS_VEL_LATENCY_MS) / step_ms;
  if (!(back >= 0.0f) || back > (float)(STATE_HISTORY - 1)) return false;
  const unsigned k = (unsigned)back;
  const float f = back - (float)k;
  const float a = vel ? svec(k).vel : svec(k).alt;
  const float b = k + 1U < STATE_HISTORY ? (vel ? svec(k + 1U).vel : svec(k + 1U).alt) : a;
  *out = a * (1.0f - f) + b * f;
  return true;
}

/* A GPS_NAV fix's vertical velocity (up positive) and its variance, when the
 * receiver reports it usable and the barometer cross-check has not refused
 * it. */
static bool gps_vertical_velocity(float *v, float *var)
{
  const gps_nav nav = *(const gps_nav *)&g_gps_nav;
  if (gps_vel.distrusted) return false;
  if (!(nav.s_acc > 0.0f && nav.s_acc <= GPS_VEL_MAX_SACC_MPS) || nav.fix_type < 3U || nav.fix_type > 4U)
    return false;
  const float sigma = maxd(nav.s_acc, GPS_VEL_MIN_SIGMA_MPS);
  *v = -nav.vel_d;
  *var = sigma * sigma;
  return true;
}

/* A fresh fix's altitude above the launch site and its variance (sigma: the
 * reported vertical accuracy, never under GPS_ALT_MIN_SIGMA_M; unknown, NMEA:
 * GPS_ALT_UNKNOWN_SIGMA_M). */
static bool gps_altitude(uint32_t t, float *alt, float *var)
{
  if (!gps_trusted(t)) return false;
  const float a = meas.gps.sea - LAUNCH_SITE_SEA;
  if (!(a == a)) return false;
  const float v_acc = g_gps_nav.v_acc;
  const float sigma = v_acc > 0.0f ? maxd(v_acc, GPS_ALT_MIN_SIGMA_M) : GPS_ALT_UNKNOWN_SIGMA_M;
  *alt = a;
  *var = sigma * sigma;
  return true;
}

/* The climb with the barometer out: each fresh fix's altitude, against the
 * filter's at the fix time, bounds the IMU's dead reckoning. */
static void gps_altitude_update(uint32_t t)
{
  const uint32_t fix_ms = g_gps_rx_ms;
  if (gps_use.alt_seen && fix_ms == gps_use.alt_ms) return;
  float alt, var, then;
  if (!gps_altitude(t, &alt, &var)) return;
  gps_use.alt_seen = true;
  gps_use.alt_ms = fix_ms;
  if (!history_at(fix_ms, false, &then)) return;
  if (ascent_update_altitude(alt - then, var)) ++g_fc_gps_alt_used;
}

static void gps_velocity_update(bool ascent)
{
  /* Not on the final approach or the ground: Landed wants |v| <= 1 m/s at
   * rest, and a receiver's velocity error there buys nothing (host replay: a
   * 2 m/s bias, inside the cross-check, held Landed 34 s late). */
  if (!ascent && current() >= Reefing && svec(0).alt <= GPS_VEL_MIN_ALT_M) return;
  /* Timed from the fix's arrival on the FC's own clock (not the network
   * stamp, which carries any clock offset between the boards). */
  const uint32_t fix_ms = g_gps_rx_ms;
  const gps_nav nav = *(const gps_nav *)&g_gps_nav;
  if (fix_ms != g_gps_rx_ms) return;             /* torn: the next step has it */
  if (gps_vel.seen && fix_ms == gps_vel.fix_ms) return;
  if (!(nav.s_acc > 0.0f && nav.s_acc <= GPS_VEL_MAX_SACC_MPS) || nav.fix_type < 3U || nav.fix_type > 4U)
    return;
  gps_vel.seen = true;
  gps_vel.fix_ms = fix_ms;
  gps_vel.gps_t[gps_vel.gps_head] = fix_ms;
  gps_vel.gps_v[gps_vel.gps_head] = -nav.vel_d;
  gps_vel.gps_head = (uint8_t)((gps_vel.gps_head + 1U) % 16U);
  if (gps_vel.gps_n < 16U) ++gps_vel.gps_n;
  /* With a trusted barometer, the receiver must agree with its trend; with
   * the barometer out, the last verdict stands (GPS is then all there is). */
  float baro_v, gps_v;
  if (barometer_trusted() && gps_vel_window(&baro_v, &gps_v))
  {
    const float accel = dt > 0.0f ? fabsf(svec(0).vel - svec(STATE_HISTORY - 1).vel) / (dt * (float)(STATE_HISTORY - 1)) : 0.0f;
    const bool agree = fabsf(gps_v - baro_v) <= GPS_VEL_AGREE_MPS + GPS_VEL_AGREE_TIMING_S * accel;
    if (agree == gps_vel.distrusted) ++gps_vel.streak; else gps_vel.streak = 0U;
    if (gps_vel.distrusted ? gps_vel.streak >= GPS_VEL_REAGREE_FIXES : gps_vel.streak >= GPS_VEL_DISAGREE_FIXES)
    {
      gps_vel.distrusted = !gps_vel.distrusted;
      gps_vel.streak = 0U;
      message(gps_vel.distrusted ? id "GPS velocity disagrees with the barometer: not used"
                                 : id "GPS velocity agrees with the barometer again", false);
      log_metric(id "GPS vel minus baro trend dm/s", (fi32)((gps_v - baro_v) * 10.0f), false);
    }
  }
  if (gps_vel.distrusted) { ++g_fc_gps_vel_gated; return; }
  float then;
  if (!history_at(fix_ms, true, &then)) return;   /* too old for the history */
  const float sigma = maxd(nav.s_acc, GPS_VEL_MIN_SIGMA_MPS);
  const float innovation = -nav.vel_d - then;     /* vel_d is down-positive */
  const bool used = ascent ? ascent_update_velocity(innovation, sigma * sigma)
                           : descent_update_velocity(innovation, sigma * sigma);
  if (used) ++g_fc_gps_vel_used; else ++g_fc_gps_vel_gated;
}

static inline void note_chutes(uint32_t t)
{
  const fu32 c = load(&g_conf, Acq);
  backup_dr_chutes(&dr, t, c & option(Parachute_Deployed), c & option(Parachute_Expanded));
}

/* The ascent filter's velocity against the trend of its own altitude. It
 * needs the barometer: while that is implausible (the filter dead-reckons
 * on the IMU, so its altitude follows its velocity) the verdict keeps its
 * last value, and with a silent IMU there is no filter velocity. */
static inline void watch_velocity(fu32 conf, float dt)
{
  if (!(conf & option(Using_Ascent_KF)) || dt <= 0.0f) return;
  if (!barometer_trusted() || plaus.imu_silent) return;
  const float trend = (svec(0).alt - svec(STATE_HISTORY - 1).alt) /
                      (dt * (float)(STATE_HISTORY - 1));
  plaus_velocity(&plaus, svec(0).vel, trend);
  note_fallback();
}

static inline void watch_for_breakup(fu32 conf, state curr)
{
  const rud_input in = {
    .t_ms = now_ms(),
    .armed = curr >= Launch && curr <= Coast && (conf & option(Using_Ascent_KF)),
    .gyro = { meas.gyro.x, meas.gyro.y, meas.gyro.z },
    .accel = { meas.accl.x, meas.accl.y, meas.accl.z },
    .baro_alt = meas.baro.alt,
  };
  if (rud_step(&rud, &in))
  {
    /* Stop first: telling the station waits on the telemetry lock and the
     * SD queue, and the stop must never wait on either. */
    fc_recovery_request_eval_stop();
    ++g_fc_rud_aborts;
    message(id RUD_NOTICE, true);
  }
}

/* Estimator status (fc_estimator_status.h) */

volatile uint8_t g_fc_est_phase;
volatile uint32_t g_fc_est_cycles, g_fc_est_start;
static uint32_t est_run;

static inline void estimator_cycle(float probe)
{
  /* -ffast-math folds isfinite(); test the exponent bits instead. */
  union { float value; uint32_t bits; } cast = {.value = probe};
  ++g_fc_est_cycles;
  if (!g_fc_est_start) { g_fc_est_start = now_ms() | 1U; est_run = 0; }
  g_fc_est_phase = (cast.bits & 0x7f800000U) == 0x7f800000U ||
                   sm.kf_deviations > KF_FLUC_THRES ? FC_EST_DIVERGED
                 : ++est_run >= FC_EST_CONVERGE_CYCLES ? FC_EST_CONVERGED
                 : FC_EST_RUNNING;
}


/* FSM helpers */

/* A transition check: unless 'cond' holds, the sample is spurious for this
 * check (handle_spurious, with the condition's text) and the caller returns. */
#define RETURN_UNLESS(mode, cond)             \
  do {                                        \
    if (!(cond)) {                            \
      handle_spurious((mode), #cond);         \
      return;                                 \
    }                                         \
  } while (0)

static inline void handle_spurious(fu32 mode, const char *cond)
{
  if (sm.confidence >= SPURIOUS_THRESHOLD)
  {
    ++sm.kf_deviations;

    char buf[MAX_SPURIOUS_REPORT_SIZE];
    snprintf(buf, sizeof buf, id "fluc: %u, failed %s",
                                      current(), cond);
    message(buf, false);
  }

  /* (The retired Eval_Successive option, off by default, zeroed it.) */
  if (sm.confidence > 0)
  {
    sm.confidence -= mind(sm.confidence, SPURIOUS_PENALTY);
  }
}

static inline void flight_advance(state promotion)
{
  sm.confidence = 0;

  const uint32_t reset_mask = __get_PRIMASK(); __disable_irq();
  fc_recovery_ota_reset_retire_locked();
  const bool wrong_sequence = fetch_add(&sm.flight, 1, AcqRel) != promotion - 1;
  if (wrong_sequence) store(&sm.flight, promotion, Rel);
  __set_PRIMASK(reset_mask);
  if (wrong_sequence) message(id "enter vigilant mode", false);

  if (promotion == Launch) { timer_update(LaunchClock); fc_sd_capture_event(FC_LOG_LAUNCH_DETECTED, false); }
  if (promotion == Landed) sd_launch_landed(now_ms());
#if FC_GROUND_TEST
  if (promotion == Landed) igt_landed();
#endif
  log_metric(id "new flight state", promotion, true);
  log_flight_state(to_global_state(promotion));
}


/* State transitions */

static inline void detect_boost(fu32 mode)
{
  if (mode & option(Velocity_Checks))
  {
    RETURN_UNLESS(mode, fabsf(svec(0).vel) >= LAUNCH_MIN_VEL);
    RETURN_UNLESS(mode, fabsf(svec(0).vel) > fabsf(svec(2).vel));
    RETURN_UNLESS(mode, fabsf(svec(2).vel) > fabsf(svec(4).vel));
  }
  else
  {
    RETURN_UNLESS(mode, svec(0).alt >= LAUNCH_MIN_ALT);
    RETURN_UNLESS(mode, svec(0).alt > svec(2).alt);
    RETURN_UNLESS(mode, svec(2).alt > svec(4).alt);
  }

  sm.confidence += 1;

  if (sm.confidence >= MIN_SAMP_LAUNCH)
  {
    flight_advance(Launch);
    timer_update(Auxiliary);
    extremes.max_vel = svec(0).vel;
    thread_comm_estimator_sleep(LAUNCH_CONFIRM_DELAY);
  }
}

static inline void detect_ascent(fu32 mode)
{
  if (mode & option(Velocity_Checks))
  {
    RETURN_UNLESS(mode, fabsf(svec(0).vel) >= ASCENT_MIN_VEL);
    RETURN_UNLESS(mode, fabsf(svec(0).vel) > fabsf(svec(3).vel));
  }
  else
  {
    float dh_0_3 = svec(0).alt - svec(3).alt;
    float dh_4_7 = svec(4).alt - svec(7).alt;
    RETURN_UNLESS(mode, dh_0_3 > dh_4_7);
  }

  RETURN_UNLESS(mode, svec(0).alt > svec(3).alt);
  RETURN_UNLESS(mode, svec(3).alt > svec(6).alt);

  sm.confidence += 1;

  if (sm.confidence >= MIN_SAMP_ASCENT)
  {
    flight_advance(Ascent);
    extremes.max_vel = maxd(svec(0).vel, extremes.max_vel);
  }
}

static inline void detect_coast(fu32 mode)
{
  extremes.max_vel = maxd(svec(0).vel, extremes.max_vel);

  if (mode & option(Velocity_Checks))
  {
    RETURN_UNLESS(mode, svec(0).vel < svec(6).vel);
    sm.confidence += 1;
  }

  if (timer_fetch(Auxiliary) >= MOTOR_BURN_TIME &&
      (!(mode & option(Velocity_Checks)) || sm.confidence >= MIN_SAMP_COAST))
  {
    flight_advance(Coast);
    log_metric(id "maxvel guess", (fi32) extremes.max_vel, false);
  }
}

static inline void detect_apogee(fu32 mode)
{
  if (mode & option(Velocity_Checks))
  {
    RETURN_UNLESS(mode, within(svec(2).vel, APOGEE_MAX_VEL));
    RETURN_UNLESS(mode, within(svec(0).vel, APOGEE_MAX_VEL));
  }
  else
  {
    RETURN_UNLESS(mode, svec(0).alt > VIGILANT_MIN_APG);

    float dh_0_2 = svec(0).alt - svec(2).alt;
    float dh_2_4 = svec(2).alt - svec(4).alt;

    RETURN_UNLESS(mode, within(dh_0_2, APOGEE_ALT_TLR));
    RETURN_UNLESS(mode, within(dh_2_4, APOGEE_ALT_TLR));
  }

  sm.confidence += 1;

  if (sm.confidence >= MIN_SAMP_APOGEE)
  {
    descent_initialize(mode);
    flight_advance(Apogee);
    extremes.max_alt = svec(0).alt;
    thread_comm_estimator_sleep(APOGEE_CONFIRM_DELAY);
  }
}

static inline void detect_descent(fu32 mode)
{
  if (mode & option(Velocity_Checks))
  {
    RETURN_UNLESS(mode, svec(0).vel <= -DESCENT_MIN_VEL);
    RETURN_UNLESS(mode, svec(0).alt < svec(2).alt);
  }
  else
  {
    float dh_3_0 = svec(3).alt - svec(0).alt;
    float dh_6_3 = svec(6).alt - svec(3).alt;
    RETURN_UNLESS(mode, fabsf(dh_3_0) > fabsf(dh_6_3));
  }

  RETURN_UNLESS(mode, svec(1).alt < svec(5).alt);
  RETURN_UNLESS(mode, svec(4).alt < svec(7).alt);

  sm.confidence += 1;

  if (sm.confidence == 1)
  {
    extremes.max_alt = maxd(svec(4).alt, extremes.max_alt);
  }

  if (sm.confidence >= MIN_SAMP_DESCENT)
  {
    release_parachute(false, false);
    flight_advance(Descent);

    log_metric(id "apogee guess", (fi32) extremes.max_alt, false);
  }
}

static inline void detect_reefing(fu32 mode)
{
  RETURN_UNLESS(mode, svec(0).alt <= REEF_TARGET_ALT);
  RETURN_UNLESS(mode, svec(0).alt < svec(2).alt);
  RETURN_UNLESS(mode, svec(2).alt < svec(4).alt);

  sm.confidence += 1;

  if (sm.confidence >= MIN_SAMP_REEF)
  {
    expand_parachute(false, false);
    flight_advance(Reefing);
  }
}

static uint32_t landed_ms;

static inline void detect_landed(fu32 mode)
{
  float dh_1 = svec(0).alt - svec(1).alt;
  float dv_1 = svec(0).vel - svec(1).vel;
  float dh_4 = svec(2).alt - svec(6).alt;
  float dv_4 = svec(2).vel - svec(6).vel;

  /* Steady descent under the main also has near-constant altitude steps and
   * velocity; only a resting vehicle near the pad baseline is on the ground. */
  RETURN_UNLESS(mode, svec(0).alt <= LANDED_MAX_ALT);
  RETURN_UNLESS(mode, within(svec(0).vel, LANDED_MAX_VEL));
  RETURN_UNLESS(mode, within(svec(4).vel, LANDED_MAX_VEL));
  RETURN_UNLESS(mode, within(dh_1, ALT_TOLER));
  RETURN_UNLESS(mode, within(dh_4, ALT_TOLER));
  RETURN_UNLESS(mode, within(dv_1, VEL_TOLER));
  RETURN_UNLESS(mode, within(dv_4, VEL_TOLER));

  sm.confidence += 1;

  if (sm.confidence >= MIN_SAMP_LANDED)
  {
    flight_advance(Landed);
    landed_ms = now_ms();
  }
}

/* Wait out the announce delay without sleeping the estimator, so the descent
 * filter keeps stepping on every barometer sample. The SD writer keeps
 * logging through Landed and Recovery (sdpipeline.c). */
static inline void announce_recovery(fu32 mode)
{
  if ((uint32_t)(now_ms() - landed_ms) < RECOVERY_ANNOUNCE_DELAY) return;
  flight_advance(Recovery);
  message(id "recovery announced", true);
}

static inline void report_lowpass_gps(fu32 mode)
{
#ifdef GPS_AVAILABLE

  if (mode & option(GPS_Available))
  {
    f_xyz lowpass = {
      svec(0).gps.lat, svec(0).gps.lon, meas.gps.sea - LAUNCH_SITE_SEA
    };

    log_f32(SEDS_DT_GPS_DATA, 3, &lowpass);
  }

  thread_comm_estimator_sleep(RECOVERY_ANNOUNCE_DELAY / 1000);

#endif
}


/* Vigilant mode */

static inline conditional bool maybe_force(fu32 mode, float alt, state now)
{
  return now <= Armed && alt >= FLYING_ALTITUDE
                      && !within(alt - svec(3).alt, ALT_TOLER);
}

static inline bool falling(float alt, float vel, float dt, fu8 degree)
{
  bool insufficient_vel = vel > -VIGILANT_MIN_VEL;
  bool gained_altitude = alt > svec(degree).alt + SVHIST_ALT_TREND;
  bool mid_gained_alt = alt > svec(degree / 2).alt;

  return !(insufficient_vel || gained_altitude || mid_gained_alt);
}

static inline bool
false_positive_risk(float alt, float vel, float dt, state now, fu32 mode)
{
  bool insufficient_alt = alt < FLYING_ALTITUDE;

  if (now >= Apogee)
  {
    return insufficient_alt;
  }

  float avg_new_alt = (alt + svec(1).alt + svec(2).alt + svec(3).alt) / 4.0f;
  float avg_old_alt = (svec(4).alt + svec(5).alt + svec(6).alt + svec(7).alt) / 4.0f;

  bool gained_altitude = avg_new_alt > (avg_old_alt - SVHIST_ALT_TREND);

  fu8 ascent_samples = 0;
  float avg_vel = 0.0f;

  for (fu8 k = 1; k < STATE_HISTORY; ++k)
  {
    float frame_vel = (mode & option(Velocity_Checks)) && ekf_velocity_trusted()
                    ? svec(k - 1).vel
                    : (svec(k - 1).alt - svec(k).alt) / dt;

    avg_vel += frame_vel;

    if (frame_vel > -VEL_TOLER)
    {
      ++ascent_samples;
    }
  }

  avg_vel /= (float)(STATE_HISTORY - 1);

  bool high_velocity = avg_vel > -DESCENT_MIN_VEL || ascent_samples >= 2;

  return insufficient_alt || high_velocity || gained_altitude;
}

static inline void vigilant_watchdog(fu32 mode, state now, float dt)
{
  /* An untrusted filter velocity (a bad IMU) hands over to the barometer,
   * unless the barometer is the implausible one. */
  bool trust_kf = sm.kf_deviations <= KF_FLUC_THRES
                  && svec(0).alt <= VIGILANT_MAX_ALT
                  && svec(0).alt >= VIGILANT_MIN_ALT
                  && (ekf_velocity_trusted() || !barometer_trusted());

  float alt = trust_kf ? svec(0).alt : meas.baro.alt;
  float vel = trust_kf ? svec(0).vel : (alt - svec(7).alt) /
                                       (dt * (float)(STATE_HISTORY));

  if (false_positive_risk(alt, vel, dt, now, mode))
  {
    return;
  }

  /* State correction only: hand over to detect_descent and detect_reefing,
   * which own the drogue and main deployments. Advancing past Apogee here
   * would skip both of them. */
  if (now < Apogee && falling(alt, vel, dt, STATE_HISTORY - 1))
  {
    descent_initialize(mode);
    flight_advance(Apogee);
    extremes.max_alt = maxd(alt, extremes.max_alt);
  }
}


/* FSM */

static inline void propel_kalman_state(fu32 conf)
{
  conditional fu16 kind_sd, kind_gnd, elements;
  float tmp[MAX_STATE];

  if (conf & option(Using_Ascent_KF))
  {
    *((quat *)tmp) = qv;
    tmp[4] = svec(0).alt;
    tmp[5] = svec(0).vel;
    kind_sd = SEDS_DT_ASCENT_LOCAL;
    kind_gnd = SEDS_DT_ASCENT_STATE;
    elements = EKF_STATE;
  }
  else
  {
    tmp[0] = svec(0).gps.lon;
    tmp[1] = svec(0).gps.lat;
    tmp[2] = svec(0).alt;
    tmp[3] = svec(0).vel;
    kind_sd = SEDS_DT_DESCENT_LOCAL;
    kind_gnd = SEDS_DT_DESCENT_STATE;
    elements = DKF_REPORTED;
  }

#if FC_GROUND_TEST
  /* Outputs computed from replayed inputs go out only as SIM_SAMPLE. */
  if (igt_sim_running())
  {
    igt_publish(conf & option(Using_Ascent_KF) ? IGT_KIND_ASCENT : IGT_KIND_DESCENT,
                tmp, elements, now_ms());
  }
  else
#endif
  {
#ifdef SD_AVAILABLE
    /* Preserve each completed filter output independently of radio/report
     * throttling; the bounded SD path accounts for any storage refusal. */
    sd_append_f32(kind_sd, tmp, elements);
#endif

    if (timer_probe_ground(KFRemote, rates.gnd))
    {
      log_periodic_f32(kind_gnd, elements, tmp);
    }
  }

  estimator_cycle(svec(0).alt + svec(0).vel);
  sm.idx = (sm.idx + 1) & STATE_HISTORY_MASK;
}

void evaluate_rocket_state(fu32 conf, float dt)
{
#ifndef NDEBUG
  kalt = svec(0).alt;
  kvel = svec(0).vel;
#endif

#if BOARD_WATCHDOG_ENABLE
  static uint8_t resume_history;
  /* Fill the complete history with fresh sensor cycles before the FSM can
   * act on comparisons or successive-sample confidence after an outage, and
   * hold it until the resume matched the live barometer (resume_check.h). */
  if (g_fc_watchdog_resumed &&
      (resume_history < STATE_HISTORY || fc_watchdog_resume_poll(now_ms()) ||
       g_fc_watchdog_resume_rejected)) {
    if (resume_history < STATE_HISTORY) ++resume_history;
    goto publish;
  }
#endif
  /* A cold boot resumed falling at or below the main's height (cold_ref.h):
   * drogue, then main, at once, in the FSM's order (2026-12-26, msg457). */
  if (g_fc_cold_main_now) {
    g_fc_cold_main_now = 0U;
    if (current() == Apogee && release_parachute(false, false)) {
      flight_advance(Descent);
      if (expand_parachute(false, false)) flight_advance(Reefing);
    }
  }
  /* A cold boot resumed in flight (cold_ref.h) seeded the history from one
   * window fit: fill it with fresh cycles before the FSM compares them. */
  static uint8_t cold_history;
  if (g_fc_cold_resumed && cold_history < STATE_HISTORY) {
    ++cold_history;
    goto publish;
  }

  state curr = current();

  watch_for_breakup(conf, curr);

  switch (curr)
  {
    case Armed:     detect_boost(conf);         break;
    case Launch:    detect_ascent(conf);        break;
    case Ascent:    detect_coast(conf);         break;
    case Coast:     if (apogee_source_trusted()) detect_apogee(conf); break;
    case Apogee:    detect_descent(conf);       break;
    case Descent:   detect_reefing(conf);       break;
    case Reefing:   detect_landed(conf);        break;
    case Landed:    announce_recovery(conf);    break;
    case Recovery:  report_lowpass_gps(conf);   break;
    default:
      log_metric(id "state not evaluable", curr, true);
      return;
  }

  watch_velocity(conf, dt);

  /* Vigilant mode, and in any case while the filter velocity is untrusted:
   * then the barometer alone can still find Apogee. With neither trusted
   * the drogue timer does (backup_deployments). */
  if (curr < Reefing && ((conf & option(Vigilant_Mode)) || !ekf_velocity_trusted()) &&
      apogee_source_trusted())
  {
    vigilant_watchdog(conf, curr, dt);
  }

publish:
  propel_kalman_state(conf);
  fc_watchdog_checkpoint();
  board_watchdog_progress(BOARD_WATCHDOG_SAFETY);
}

static inline void enter_flight_mode(fu32 conf)
{
  static bool restored_entry;
  g_fc_est_phase = FC_EST_INIT;
  g_fc_est_start = 0;
  if (g_fc_watchdog_resumed && !restored_entry) { restored_entry = true; return; }
  sensor_verdicts_reset();

  if (conf & option(Launch_Requested))
  {
    sm.idx = (sm.idx - 1) & STATE_HISTORY_MASK;
    message(id "flight resumed", true);
  }
  else
  {
    ascent_initialize(conf);
    message(id "launch received", true);
    fetch_or(&g_conf, option(Launch_Requested), Rel);
    distribution_wake();

#ifdef DESCENT_TEST
    descent_initialize(conf);
{
      const uint32_t reset_mask = __get_PRIMASK(); __disable_irq();
      fc_recovery_ota_reset_retire_locked();
      store(&sm.flight, Apogee, Rel);
      __set_PRIMASK(reset_mask);
    }
#endif
  }
}


/* The ascent update: the barometer, or IMU dead reckoning while the
 * barometer is implausible or silent ('fresh' false: no sample for
 * EST_SILENT_MS). Also run by the IGT host replay. */
void estimator_ascent_update(bool fresh)
{
  const uint32_t t = now_ms();
  bool usable = false;
  if (fresh)
  {
    usable = plaus_baro(&plaus, t, meas.baro.alt);
    last_baro_ms = t;
    resume_note(t);
  }
  else plaus_baro_missing(&plaus);
  if (usable && plaus_baro_suspect(&plaus))
  {
    const float innovation = meas.baro.alt - imedsv.alt;
    usable = innovation <= PLAUS_BARO_GATE_M && innovation >= -PLAUS_BARO_GATE_M;
  }
  if (usable && plaus_baro_repeat(&plaus) && fabsf(imedsv.vel) >= PLAUS_BARO_REPEAT_MPS) usable = false;
  const float imu[6] = { meas.accl.x, meas.accl.y, meas.accl.z,
                         meas.gyro.x, meas.gyro.y, meas.gyro.z };
  plaus_imu(&plaus, imu);
  /* The IMU's own velocity change this step, from the prediction. */
  const float imu_dv = imedsv.vel - svec(1).vel;
  if (usable) ascent_update();
  else ascent_hold();
  if (imu_track.have)
  {
    imu_track.vel += imu_dv;
    imu_track.alt += imu_track.vel * dt;
  }
  /* The barometer just turned implausible: the samples it gave before the
   * verdict (up to 12 steps of a wild one) may have thrown the filter, so it
   * re-seats on the last clean step carried forward by the IMU. */
  const bool baro_ok = barometer_trusted();
  if (imu_track.baro_was_ok && !baro_ok && imu_track.have)
  {
    svec(0).alt = imedsv.alt = imu_track.alt;
    svec(0).vel = imedsv.vel = imu_track.vel;
  }
  imu_track.baro_was_ok = baro_ok;
  /* Late in the climb, slow: the GPS velocity sharpens the one Apogee is
   * judged on (and bounds dead reckoning if the barometer is out). */
  if (current() == Coast && fabsf(svec(0).vel) <= GPS_ASCENT_VEL_MAX_MPS)
  {
    gps_velocity_update(true);
    /* The barometer out: the receiver's altitude bounds the dead reckoning. */
    if (!usable && !baro_ok) gps_altitude_update(t);
  }
  /* A trustworthy altitude: a clean barometer, or the IMU's dead reckoning
   * while the barometer is out and the IMU is not suspect (capped). */
  if (usable && plaus_baro_clean(&plaus))
  {
    gps_vel_note_baro(t, meas.baro.alt);
    backup_dr_trust(&dr, t, svec(0).alt, svec(0).vel, true);
    if (svec(0).alt >= BACKUP_ARM_ALT) backup_armed = 1U;
    imu_track.alt = svec(0).alt;
    imu_track.vel = svec(0).vel;
    imu_track.have = true;
  }
  else if (!usable && !barometer_trusted() && ekf_velocity_trusted())
    backup_dr_trust(&dr, t, svec(0).alt, svec(0).vel, false);
  note_fallback();
}

/* The IMU is silent: a step on the barometer alone ('fresh': a new sample;
 * false, a GPS fix with the barometer silent). The velocity is the altitude
 * trend over the history; the filter velocity is untrusted, so Apogee is the
 * Vigilant check's on the barometer. GPS: with the barometer, its velocity
 * blends into the trend late in the climb (Coast, slow); without it, each new
 * fix sets the velocity and altitude (anything beats extrapolating), and the
 * steps between fixes carry them forward. */
static void estimator_ascent_baro_only(float *dt, bool fresh)
{
  const uint32_t t = now_ms();
  *dt = fsec(timer_exchange(AscentKF));
  bool usable = false;
  if (fresh)
  {
    usable = plaus_baro(&plaus, t, meas.baro.alt) &&
             !(plaus_baro_repeat(&plaus) && fabsf(svec(1).vel) >= PLAUS_BARO_REPEAT_MPS);
    last_baro_ms = t;
    resume_note(t);
  }
  else plaus_baro_missing(&plaus);
  kf_svec next = svec(1);
  const float span = *dt * (float)(STATE_HISTORY - 1);
  if (usable)
  {
    next.alt = meas.baro.alt;
    if (span > 0.0f) next.vel = (next.alt - svec(STATE_HISTORY - 1).alt) / span;
  }
  else next.alt += next.vel * *dt;
  const uint32_t fix_ms = g_gps_rx_ms;
  float gv, gvar;
  if (!(gps_use.step_seen && fix_ms == gps_use.step_ms) && gps_vertical_velocity(&gv, &gvar))
  {
    gps_use.step_seen = true;
    gps_use.step_ms = fix_ms;
    const float age = (float)(uint32_t)(t - fix_ms + GPS_VEL_LATENCY_MS) * 0.001f;
    if (usable)
    {
      /* The trend's variance: two altitude samples span apart. */
      const float tvar = span > 0.0f ? 2.0f * EKF_BARO_VARIANCE / (span * span) : 0.0f;
      if (tvar > 0.0f && current() == Coast && fabsf(next.vel) <= GPS_ASCENT_VEL_MAX_MPS)
        next.vel = (next.vel * gvar + gv * tvar) / (gvar + tvar);
    }
    else
    {
      float galt, avar;
      next.vel = gv;
      if (gps_altitude(t, &galt, &avar) && age >= 0.0f && age < 1.0f) next.alt = galt + gv * age;
      ++g_fc_gps_climb_steps;
    }
  }
  svec(0) = next;
  imedsv = next;
  if (usable && plaus_baro_clean(&plaus))
  {
    backup_dr_trust(&dr, t, next.alt, next.vel, true);
    if (next.alt >= BACKUP_ARM_ALT) backup_armed = 1U;
  }
  note_fallback();
}

/* Descent: an IMU sample's specific force magnitude, for the next step. */
static void desc_imu_note(uint32_t t)
{
  fc_lock(&meas_locks[IMU]);
  const f_xyz a = meas.accl;
  fc_unlock(&meas_locks[IMU]);
  const float m = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
  if (!(m <= DESC_IMU_MAX_MPS2)) return;          /* NaN too */
  desc_imu.sum += m;
  ++desc_imu.n;
  desc_imu.last_ms = t;
}

/* The vertical acceleration for this descent step: the mean magnitude since
 * the last step less g (the last one while the IMU is slower than the
 * steps). False: no IMU sample within DESC_IMU_FRESH_MS. */
static bool desc_imu_take(uint32_t t, float *a)
{
  if (desc_imu.n)
  {
    desc_imu.last_a = desc_imu.sum / (float)desc_imu.n - GRAVITY_SI;
    desc_imu.sum = 0.0f;
    desc_imu.n = 0U;
    desc_imu.have = true;
  }
  if (!desc_imu.have || (uint32_t)(t - desc_imu.last_ms) >= DESC_IMU_FRESH_MS) return false;
  *a = desc_imu.last_a;
  return true;
}

/* No trustworthy altitude: the prediction descends from the last
 * trustworthy one at the fast-biased rate (deploy_backup.h). */
/* Not the IMU's prediction: integrated alone for minutes, the residual of
 * its bias (learned in the seconds of barometer or GPS before) grows with the
 * square of time (host replay: a 0.1 m/s^2 residual, the main 44 s early and
 * never Landed). The IMU drives the prediction only while the barometer or
 * GPS bounds it, and between GPS fixes. */
static void descent_dead_reckon(uint32_t t)
{
  descent_hold();
  float vel;
  svec(0).alt = backup_dr_step(&dr, t, svec(0).alt, &vel);
  svec(0).vel = vel;
}

/* One descent step: predict, then the barometer; GPS altitude while the
 * barometer is implausible or silent and a fix is fresh and moving; else
 * the dead-reckoned prediction. Then the state machine. Also run by the
 * IGT host replay. */
/* A cold-resumed climb (cold_ref.h), before Apogee. */
static inline bool cold_coast(void)
{
  return g_fc_cold_resumed && current() < Apogee;
}

void estimator_descent_step(fu32 conf, float dt, est_input in)
{
  const uint32_t t = now_ms();
  /* Descent takes every sample of a plausible barometer, ejection pulses
   * included, as it always did: the low-order descent filter absorbs single
   * steps, and the drogue timing depends on it. A GPS-only step brings no
   * barometer sample. */
  if (in == EST_BARO) { (void)plaus_baro(&plaus, t, meas.baro.alt); last_baro_ms = t; resume_note(t); }
  else if (in == EST_SILENT) plaus_baro_missing(&plaus);
  note_chutes(t);
  /* Watched on every step, so a fix held since long ago is never new. */
  const bool gps_ok = gps_trusted(t);
  /* The IMU's vertical acceleration drives the prediction, except on the
   * final approach (under the main below GPS_VEL_MIN_ALT_M) and on the
   * ground: the landing impact would hold Landed's |v| <= 1 m/s off. */
  float a_imu = 0.0f;
  const bool final_approach = current() >= Reefing && svec(1).alt <= GPS_VEL_MIN_ALT_M;
  const bool imu_in = desc_imu_take(t, &a_imu) && current() < Landed && !final_approach;
  if (cold_coast())
  {
    /* A cold boot resumed rising (cold_ref.h): no attitude, and |f| - g reads
     * drag - g in coast, off by twice the drag. Predict free fall, the drag
     * as the input's error, until Apogee. */
    descent_predict_accel(dt, -GRAVITY_SI, COLD_COAST_SIGMA_MPS2 * COLD_COAST_SIGMA_MPS2);
  }
  else if (imu_in)
  {
    descent_predict_accel(dt, a_imu, DESC_IMU_SIGMA_MPS2 * DESC_IMU_SIGMA_MPS2);
    ++g_fc_desc_imu_steps;
  }
  else descent_predict(dt);
  /* On the ground (Landed on) every deployment is done and a resting
   * barometer may repeat itself: always take it, as before. */
  if (current() >= Landed)
  {
    if (in != EST_SILENT) descent_update();
    else descent_hold();
  }
  else if (in != EST_SILENT && plaus_baro_ok(&plaus))
  {
    descent_update();
    if (in == EST_BARO) gps_vel_note_baro(t, meas.baro.alt);
    gps_velocity_update(false);
    if (plaus_baro_clean(&plaus)) backup_dr_trust(&dr, t, svec(0).alt, svec(0).vel, true);
  }
  else if (gps_ok)
  {
    /* Each fix once: the steps between fixes (the 40 ms timeouts while the
     * barometer is silent) keep the prediction, not the same fix again. */
    const uint32_t fix_ms = g_gps_rx_ms;
    if (!(gps_use.desc_seen && fix_ms == gps_use.desc_ms))
    {
      gps_use.desc_seen = true;
      gps_use.desc_ms = fix_ms;
      const float z[3] = { meas.gps.lon, meas.gps.lat, meas.gps.sea - LAUNCH_SITE_SEA };
      const float v_acc = g_gps_nav.v_acc;
      descent_update_gps(z, v_acc > 0.0f ? v_acc * v_acc : 0.0f);
    }
    else descent_hold();
    gps_velocity_update(false);
    backup_dr_trust(&dr, t, svec(0).alt, svec(0).vel, true);
  }
  else
  {
    descent_dead_reckon(t);
  }
  note_fallback();
  evaluate_rocket_state(conf, dt);
}

/* The drogue timer (deploy_backup.h): from Launch to Apogee, if nothing
 * has fired the drogue BACKUP_DROGUE_MS after Launch, it fires now, held
 * while a trustworthy barometer still climbs. Runs on every pass, and on
 * every wake without a sample, so a silent sensor cannot stop it. */
static void backup_deployments(void)
{
  const state s = current();
  /* Not before a resume matched the live sensors (resume_check.h). After a
   * refused resume it never fires either: no automatic pyro then, by
   * decision (fc_watchdog_recovery.c resume_decided, docs/watchdog.md). */
  if (fc_watchdog_resume_unverified()) return;
  /* Never after a cold boot (cold_ref.h): it has no launch time base, and
   * a refused or cold resume gets no timer (2026-12-26). */
  if (g_fc_cold_resumed) return;
  if (s < Launch || s > Apogee || !backup_armed ||
      (load(&g_conf, Acq) & option(Parachute_Deployed))) return;
  const uint32_t t = now_ms();
  const bool climbing = barometer_trusted() && (uint32_t)(t - last_baro_ms) < EST_SILENT_MS &&
                        svec(1).alt > svec(STATE_HISTORY - 1).alt + SVHIST_ALT_TREND;
  if (!backup_drogue_due(timer_fetch(LaunchClock), climbing)) return;

  ++g_fc_backup_drogues;
  message(id "backup: no drogue by the apogee timer; firing it", true);
  thread_comm_ascent_stage(false);
  const fu32 conf = load(&g_conf, Acq);
  if (conf & option(Using_Ascent_KF)) descent_initialize(conf);
  backup_dr_measured_only(&dr);
  if (s < Apogee)
  {
    flight_advance(Apogee);
    extremes.max_alt = maxd(svec(1).alt, extremes.max_alt);
  }
  release_parachute(false, false);
  flight_advance(Descent);
}

/* The estimator's loop state: shared by its thread and the IGT host
 * replay, which plays the same events (dt: above). */
static fu8 accum;

/* The eval_stage events the next pass waits for. */
ULONG estimator_request(bool ascent)
{
  if (!ascent) return Baro_Mask | EVAL_STAGE_GPS | Accl_Mask;
  if (accum & EVALUATION_STAGED) return Baro_Mask;
  /* A silent IMU: the barometer alone drives the steps. */
  return plaus.imu_silent ? Gyro_Mask | Accl_Mask | Baro_Mask | EVAL_STAGE_GPS : Gyro_Mask | Accl_Mask;
}

/* A manual Deploy/Expand switched to the descent filter between passes:
 * samples offered to the ascent filter are not descent steps. */
void estimator_left_ascent(void)
{
  accum = 0;
}

/* One pass on the events got; 'done' 0: the wait timed out (EST_STEP_MS).
 * Ascent: an IMU pair stages a prediction, the next barometer sample the
 * update and the state machine; a silent barometer (EST_SILENT_MS) an
 * update without it, a silent IMU a step on the barometer alone. Descent:
 * each fresh barometer sample, a GPS fix outside Vigilant mode, or a silent
 * barometer's period runs one step. Then the drogue timer. */
void estimator_pass(bool ascent, ULONG done)
{
  const uint32_t t = now_ms();
  fu32 conf;

  if (!ascent)
  {
    /* A GPS fix while the barometer is silent is a step without it: the
     * barometer's last sample is not taken again. */
    const bool baro_silent = (uint32_t)(t - last_baro_ms) >= EST_SILENT_MS;
    if (done & Accl_Mask) desc_imu_note(t);
    const est_input in = (done & Baro_Mask) ? EST_BARO
                       : baro_silent && ((done & EVAL_STAGE_GPS) ||
                                         (uint32_t)(t - last_step_ms) >= EST_STEP_MS) ? EST_SILENT
                       : (done & EVAL_STAGE_GPS) ? EST_GPS
                       : EST_NONE;
    if (in != EST_NONE)
    {
      conf = load(&g_conf, Acq);
      dt = fsec(timer_exchange(DescentKF));
      estimator_descent_step(conf, dt, in);
      last_step_ms = t;
    }
  }
  else
  {
    accum |= (fu8)(done & (Baro_Mask | Gyro_Mask | Accl_Mask));
    const bool baro_silent = (uint32_t)(t - last_baro_ms) >= EST_SILENT_MS &&
                             (uint32_t)(t - last_step_ms) >= EST_STEP_MS;

    if ((accum & EVALUATION_STAGED) && ((accum & Baro_Mask) || baro_silent))
    {
      const bool fresh = accum & Baro_Mask;
      accum &= ~(EVALUATION_STAGED | Baro_Mask);

      estimator_ascent_update(fresh);

      thread_comm_ascent_stage(false);
      conf = load(&g_conf, Acq);
      distribution_wake(); /* it waits for the stage to clear */

      sweetbench_catch(3);
      evaluate_rocket_state(conf, dt);
      sweetbench_start(3, 50, true);
      last_step_ms = t;
    }
    else if ((accum & (Gyro_Mask | Accl_Mask)) == (Gyro_Mask | Accl_Mask))
    {
      accum |= EVALUATION_STAGED;
      accum &= ~(Gyro_Mask | Accl_Mask);
      last_imu_ms = t;
      plaus_imu_silent(&plaus, false);

      thread_comm_ascent_stage(true);
      conf = load(&g_conf, Acq);

      dt = fsec(timer_exchange(AscentKF));
      ascent_predict(dt, conf);
    }
    else if (plaus.imu_silent && (accum & Baro_Mask))
    {
      accum &= ~Baro_Mask;
      conf = load(&g_conf, Acq);
      estimator_ascent_baro_only(&dt, true);
      evaluate_rocket_state(conf, dt);
      last_step_ms = t;
    }
    else if (plaus.imu_silent && (done & EVAL_STAGE_GPS) &&
             (uint32_t)(t - last_baro_ms) >= EST_SILENT_MS)
    {
      /* IMU and barometer both silent: each GPS fix is a step. */
      conf = load(&g_conf, Acq);
      estimator_ascent_baro_only(&dt, false);
      evaluate_rocket_state(conf, dt);
      last_step_ms = t;
    }
    else if (!(accum & EVALUATION_STAGED) && (uint32_t)(t - last_imu_ms) >= EST_SILENT_MS)
    {
      plaus_imu_silent(&plaus, true);
      note_fallback();
    }
  }

  backup_deployments();
}

/* The reset to Startup cancels the evaluation (it replaced the operator's
 * Evaluation Abort): nothing the previous flight's estimator learned survives
 * into the next one, exactly as after a boot. Called by the recovery owner's
 * fc_recovery_control_finalize_startup with the evaluator quiesced (its
 * thread suspended and reset) and IRQs masked, so it only clears memory.
 * Kept: the barometer reference and the IMU biases (calibration), and the
 * cumulative diagnostic counters. Launch reinitializes the filter itself
 * (ascent_initialize) and Postinit re-seeds the attitude. */
void estimator_cancel_evaluation(void)
{
  sensor_verdicts_reset();
  /* A fired break-up detector stays fired for the rest of its flight only. */
  rud_reset(&rud);
  memset(&extremes, 0, sizeof extremes);
  for (unsigned k = 0; k < STATE_HISTORY; ++k)
  {
    memset(&sv[k].gps, 0, sizeof sv[k].gps);
    sv[k].alt = sv[k].vel = 0.0f;
  }
  sm.idx = 0;
  accum = 0;
  dt = 0.0f;
  est_run = 0;
  g_fc_sensor_fallback = 0U;
  g_fc_cold_resumed = 0U; /* the next flight is a station Launch's */
  g_fc_cold_main_now = 0U;
  thread_comm_ascent_stage(false);
}

/* Task */

static void evaluation_control_barrier(void)
{
  while (fc_recovery_eval_pause_requested()) {
    g_fc_est_phase = FC_EST_PAUSED;
    fc_recovery_evaluation_quiescent();
    /* A failed or prematurely lifted suspend cannot consume synthetic wake
     * flags as a measurement, nor spin and starve the telemetry commit. */
    if (fc_recovery_eval_pause_requested()) tx_thread_sleep(1U);
  }
  fc_recovery_evaluation_running();
}

/* The estimator: the ascent EKF and the descent filter and, on every
 * filter step, the flight state machine. Ascent: an IMU pair stages a
 * prediction, the next barometer sample the update and the state machine
 * (the distribution thread offers them in that order through eval_stage).
 * Descent: each fresh barometer sample, or GPS fix outside Vigilant mode,
 * runs one predict/update and the state machine. */
void estimator_thread_entry(ULONG _)
{
  fu32 conf = load(&g_conf, Acq);
  bool was_ascent;

  evaluation_control_barrier();
  thread_comm_estimator_enter();
  enter_flight_mode(conf);
  fc_watchdog_checkpoint();
  was_ascent = load(&g_conf, Acq) & option(Using_Ascent_KF);
  /* A restarted thread (sensor restart, reset to Startup) starts its loop
   * afresh, as when these were its locals, and so does the stage: the
   * sensor thread offers an IMU pair first. */
  accum = 0;
  dt = 0.0f;
  thread_comm_ascent_stage(false);
  last_imu_ms = last_baro_ms = last_step_ms = now_ms();
  thread_comm_estimator_leave();

  while (!(conf & option(Eval_Abort_Flag)))
  {
    evaluation_control_barrier();
    const bool ascent = load(&g_conf, Acq) & option(Using_Ascent_KF);
    if (was_ascent && !ascent)
    {
      /* A manual Deploy/Expand switched to the descent filter between
       * passes: samples offered to the ascent filter are not descent steps. */
      estimator_left_ascent();
      (void)tx_event_flags_set(&eval_stage,
                               ~(ULONG)(Baro_Mask | Gyro_Mask | Accl_Mask | EVAL_STAGE_GPS),
                               TX_AND);
    }
    was_ascent = ascent;

    const ULONG request = estimator_request(ascent);
    ULONG done = 0;

    /* At least once per barometer period, so a silent sensor still gets
     * its steps and the drogue timer its checks. */
    const UINT got = tx_event_flags_get(&eval_stage, request | EVAL_STAGE_WAKE,
                                        TX_OR_CLEAR, &done, EST_STEP_MS);
    if (got == TX_NO_EVENTS) done = 0;
    else if (got != TX_SUCCESS) continue;

    evaluation_control_barrier();
    /* One pass (a predict, or an update and the state machine) never
     * interleaves a recovery command such as a manual Deploy/Expand. */
    thread_comm_estimator_enter();
    if (ascent != (bool)(load(&g_conf, Acq) & option(Using_Ascent_KF)))
    {
      /* The filter changed while this thread waited for the guard: decide
       * again on the current mode. */
      thread_comm_estimator_leave();
      continue;
    }

    estimator_pass(ascent, done & request);

    /* A switch made by this pass (Apogee) keeps the samples offered since. */
    was_ascent = load(&g_conf, Acq) & option(Using_Ascent_KF);
    conf = load(&g_conf, Acq);
    thread_comm_estimator_leave();
  }
}

UINT create_estimator_thread(TX_BYTE_POOL *byte_pool)
{
  UINT st;
  CHAR *pointer;

  const char *critical = "creation failure:";

  st = tx_byte_allocate(byte_pool, (VOID **)&pointer,
                        ESTIMATOR_STACK_BYTES, TX_NO_WAIT);

  if (st != TX_SUCCESS)
  {
    log_err(id "stack %s %u", critical, st);
    return FC_INIT_FAILED;
  }

  st = tx_thread_create(&estimator_thread,
                        "Estimator",
                        estimator_thread_entry,
                        ESTIMATOR_INPUT,
                        pointer,
                        ESTIMATOR_STACK_BYTES,
                        ESTIMATOR_PRIORITY,
                        /* No preemption threshold: thread_comm's estimator
                         * guard keeps recovery out of a pass. */
                        ESTIMATOR_PRIORITY,
                        TX_NO_TIME_SLICE,
                        TX_DONT_START);

  if (st != TX_SUCCESS)
  {
    log_err(id "task %s %u", critical, st);
    return FC_INIT_FAILED;
  }

  st = tx_event_flags_create(&eval_stage, id "E");

  if (st != TX_SUCCESS)
  {
    log_err(id "evflags %s %u", critical, st);
    return FC_INIT_FAILED;
  }

  kfpool_buf = _sbrk(16 + KF_POOL_SIZE);

  if (kfpool_buf == (void *)-1)
  {
    log_err(id "poolbuf %s %u", critical, st);
    return FC_INIT_FAILED;
  }

  return TX_SUCCESS;
}