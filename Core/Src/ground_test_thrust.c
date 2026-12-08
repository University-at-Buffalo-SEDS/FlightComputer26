/* Core/Src/ground_test_thrust.c
 *
 * Integrated ground test, thrust source: a point-mass flight driven by the
 * stand's measured thrust (ground_test_thrust.h, GroundStation26
 * docs/integrated-ground-test.md section 13).
 *
 * Threads: the telemetry task stores GT_THRUST payloads (config, predicted
 * curve, live batches) and builds GT_THRUST_STATUS; the distribution task
 * integrates and synthesises the samples; the recovery task enters, stops
 * and launches. The config and the predicted curve are written only before
 * Ready and read only after it (the Ready -> Sim step is a compare-exchange
 * in ground_test.c); a live batch is written once and published by its bit
 * (release), read after the bit (acquire). No allocation, no I/O on the
 * sensor path; ~4 KB of RAM. */

#include "ground_test_thrust.h"
#include "ground_test.h"

#if FC_GROUND_TEST

#include <math.h> /* fabsf only: no libm call */
#include <stdatomic.h>
#include <string.h>

#ifdef IGT_HOST_TEST
#include "ground_test_thrust_host_port.h"
#else
#include "platform.h"
#include "fctypes.h"
#include "fcstructs.h"
#include "fccommon.h"
#include "fcapi.h"
#include "fcconfig.h"

static unsigned gtt_port_chutes(void)
{
  const uint32_t conf = (uint32_t)load(&g_conf, Acq);
  return ((conf & option(Parachute_Deployed)) ? 1U : 0U) |
         ((conf & option(Parachute_Expanded)) ? 2U : 0U);
}
static void gtt_port_message(const char *text) { message(text, true); }
#endif

#define G0               9.80665f
#define STEP_MS          2U       /* integrator step */
#define MOTION_ACC       (3.0f * G0)  /* low-passed |a| of a real flight */
#define MOTION_ACC_MS    300U
#define MOTION_TAU_S     0.5f
#define MOTION_ALT       100.0f   /* real barometer climb (m) */
#define MOTION_ALT_MS    500U
#define END_HOLD_MS      30000U
#define IGN_FRACTION     0.05f    /* ignition: 5 % of the predicted peak */
#define MIN_IGN_N        50.0f

/* Uploaded before Ready (telemetry task); read-only afterwards. The config
 * payload as it is on the wire (little-endian, as this board). */
typedef struct __attribute__((packed)) {
  uint8_t kind, session;
  uint16_t n_pred, delay_ms, reserved;
  uint32_t stream_start_ms, pred_ign_ms;
  float dry_kg, prop_kg, cda, drogue_cda, main_cda, scale;
  uint8_t spare[6];
} gtt_config;
_Static_assert(sizeof(gtt_config) == GTT_FRAME_BYTES, "GT_THRUST config layout");
static gtt_config cfg;
static uint8_t cfg_ok;
static int16_t pred_tab[GTT_PRED_MAX][GTT_BATCH];
static uint32_t pred_have[GTT_PRED_MAX / 32U];
static uint16_t pred_next;
/* Derived when the curve completes. */
static float pred_impulse, ign_thr, pred_cross_ms;

/* Live stream: written once per batch by the telemetry task. */
static int16_t live_tab[GTT_LIVE_MAX][GTT_BATCH];
static _Atomic uint32_t live_have[GTT_LIVE_MAX / 32U];
static _Atomic uint16_t live_end;  /* the last batch's seq, or GTT_NO_SEQ */
static uint16_t live_next, live_high;
static volatile uint8_t dirty;

/* Distribution task */
static uint32_t t0, tp;      /* FC T0; integrator time (ms after T0 - delay) */
static float alt, vel, mass, f_spec, p_pad, t_pad_k, rho_pad;
static bool started, lifted, flown, ignited, fallback, thrust_done;
static bool live_below;  /* the last sample played was live and below ign_thr */
static float ign_ref_ms, last_live, gap_k = 1.0f;
static uint32_t last_live_t;
static uint8_t motion;
static uint16_t last_missing, miss_run;
static volatile uint16_t patched;  /* batches filled from the prediction */
static uint32_t ground_ms, acc_hi_ms, alt_hi_ms, last_acc_ms;
static float lp[3];
static volatile uint8_t gstate, ign_seen;
static volatile int16_t thrust_now;
static volatile uint16_t play_seq = GTT_NO_SEQ;

/* Status (telemetry task) */
static uint32_t status_last;

static void say(const char *text) { gtt_port_message(text); }

static uint16_t u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void put16(uint8_t *p, uint16_t x) { p[0] = (uint8_t)x; p[1] = (uint8_t)(x >> 8); }

static bool bit(const uint32_t *set, unsigned i) { return (set[i >> 5] >> (i & 31U)) & 1U; }
static bool live_bit(unsigned i)
{
  return (atomic_load_explicit(&live_have[i >> 5], memory_order_acquire) >> (i & 31U)) & 1U;
}

void gtt_enter(void)
{
  memset(&cfg, 0, sizeof cfg);
  cfg_ok = 0U;
  memset(pred_have, 0, sizeof pred_have);
  for (unsigned i = 0U; i < GTT_LIVE_MAX / 32U; ++i) atomic_store(&live_have[i], 0U);
  atomic_store(&live_end, (uint16_t)GTT_NO_SEQ);
  pred_next = live_next = live_high = 0U;
  started = fallback = false;
  thrust_now = 0;
  ign_seen = 0U;
  play_seq = GTT_NO_SEQ;
  gstate = GTT_S_LOADING;
  dirty = 1U;
}

void gtt_stop(void)
{
  /* No I/O: callers may hold the pyro IRQ guard. */
  if (gstate != GTT_S_OFF && gstate != GTT_S_DROPPED) gstate = GTT_S_STOPPED;
  dirty = 1U;
}

static bool config_valid(void)
{
  const bool f = cfg.dry_kg > 1.0f && cfg.dry_kg < 1000.0f &&
                 cfg.prop_kg >= 0.0f && cfg.prop_kg < 200.0f &&
                 cfg.cda > 0.0f && cfg.cda < 2.0f &&
                 cfg.drogue_cda >= 0.0f && cfg.drogue_cda < 200.0f &&
                 cfg.main_cda >= 0.0f && cfg.main_cda < 500.0f &&
                 cfg.scale > 0.0f && cfg.scale <= 10.0f;
  return f && cfg.n_pred >= 1U && cfg.n_pred <= GTT_PRED_MAX &&
         cfg.delay_ms >= 200U && cfg.delay_ms <= 5000U &&
         cfg.pred_ign_ms <= 60000U && cfg.stream_start_ms <= cfg.pred_ign_ms;
}

static void curve_complete(void)
{
  float peak = 0.0f, sum = 0.0f;
  const unsigned n = cfg.n_pred * GTT_BATCH;
  for (unsigned k = 0U; k < n; ++k) {
    const float f = (float)pred_tab[k / GTT_BATCH][k % GTT_BATCH] * cfg.scale;
    sum += f > 0.0f ? f : 0.0f;
    if (f > peak) peak = f;
  }
  pred_impulse = sum * (GTT_SAMPLE_MS * 0.001f);
  ign_thr = peak * IGN_FRACTION > MIN_IGN_N ? peak * IGN_FRACTION : MIN_IGN_N;
  pred_cross_ms = 0.0f;
  for (unsigned k = 0U; k < n; ++k) {
    if ((float)pred_tab[k / GTT_BATCH][k % GTT_BATCH] * cfg.scale > ign_thr) {
      pred_cross_ms = (float)(k * GTT_SAMPLE_MS);
      break;
    }
  }
}

static bool take_config(const uint8_t *p)
{
  uint8_t m_now = igt_mode_now();
  const uint8_t session = p[1];
  if (m_now == IGT_READY) {
    if (session == cfg.session && cfg_ok) return true; /* a repeat */
    if (!igt_mode_cas(IGT_READY, IGT_VALIDATING)) return false;
    igt_part_clear(2U);
    m_now = IGT_VALIDATING;
  }
  if (m_now != IGT_VALIDATING) return false;
  if (session != cfg.session || !cfg_ok) {
    memcpy(&cfg, p, sizeof cfg);
    memset(pred_have, 0, sizeof pred_have);
    pred_next = 0U;
    cfg_ok = config_valid();
    if (!cfg_ok) {
      igt_fail(IGT_E_RANGE, "IGT thrust config bad");
      return false;
    }
  }
  return true;
}

static void store_pred(uint16_t seq, const uint8_t *data)
{
  if (seq >= cfg.n_pred || bit(pred_have, seq)) return;
  memcpy(pred_tab[seq], data, sizeof pred_tab[seq]);
  pred_have[seq >> 5] |= 1U << (seq & 31U);
  while (pred_next < cfg.n_pred && bit(pred_have, pred_next)) ++pred_next;
}

static void store_live(uint16_t seq, const uint8_t *data, bool end)
{
  if (seq >= GTT_LIVE_MAX) return;
  if (end) atomic_store_explicit(&live_end, seq, memory_order_release);
  if (live_bit(seq)) return;
  memcpy(live_tab[seq], data, sizeof live_tab[seq]);
  atomic_fetch_or_explicit(&live_have[seq >> 5], 1U << (seq & 31U), memory_order_release);
  if (seq + 1U > live_high) live_high = (uint16_t)(seq + 1U);
  while (live_next < GTT_LIVE_MAX && live_bit(live_next)) ++live_next;
}

bool gtt_packet(const uint8_t *p, size_t len)
{
  if (p == NULL || len != GTT_FRAME_BYTES || gstate == GTT_S_OFF ||
      gstate == GTT_S_STOPPED || gstate == GTT_S_DROPPED) return false;
  const unsigned kind = p[0] & 3U;
  const uint8_t m_now = igt_mode_now();
  if (m_now != IGT_VALIDATING && m_now != IGT_READY && m_now != IGT_SIM) return false;
  dirty = 1U;
  if (kind == GTT_KIND_CONFIG) return take_config(p);
  if (!cfg_ok || p[1] != cfg.session) return false;
  const uint16_t a = u16(p + 2), b = u16(p + 4);
  const bool has_b = (p[0] & GTT_F_HAS_B) != 0U;
  if (kind == GTT_KIND_PRED) {
    if (m_now != IGT_VALIDATING) return m_now == IGT_READY; /* a late repeat */
    store_pred(a, p + 6);
    if (has_b) store_pred(b, p + 26);
    if (pred_next == cfg.n_pred) {
      curve_complete();
      gstate = GTT_S_READY;
      igt_part_done(2U);
    }
    return true;
  }
  if (kind != GTT_KIND_LIVE || m_now == IGT_VALIDATING) return false;
  store_live(a, p + 6, (p[0] & GTT_F_END_A) != 0U);
  if (has_b) store_live(b, p + 26, (p[0] & GTT_F_END_B) != 0U);
  return true;
}


/* Distribution task: thrust at integrator time t (ms after T0 - delay) */

/* The predicted curve at bt ms after its start; -1 past its end. */
static float pred_value(float bt)
{
  if (bt < 0.0f) return 0.0f;
  const float x = bt / (float)GTT_SAMPLE_MS;
  const unsigned k = (unsigned)x, n = cfg.n_pred * GTT_BATCH;
  if (k + 1U >= n) return -1.0f;
  const float a = pred_tab[k / GTT_BATCH][k % GTT_BATCH], b = pred_tab[(k + 1U) / GTT_BATCH][(k + 1U) % GTT_BATCH];
  return (a + (b - a) * (x - (float)k)) * cfg.scale;
}

/* The predicted curve where the live stream is missing, aligned on the live
 * ignition and scaled to the last live sample (the prediction's level may
 * differ from the motor's, e.g. a curve scaled for another fill). */
static float pred_at(float bt)
{
  const float f = pred_value(bt);
  if (f < 0.0f) { thrust_done = true; return 0.0f; }
  return f * gap_k;
}

/* Where the predicted curve first reaches f (ms after its start), or its
 * peak: the ignition reference when the stream comes back above the
 * threshold without showing the crossing (the ignition batches lost). */
static float pred_level_ms(float f)
{
  const unsigned n = cfg.n_pred * GTT_BATCH;
  unsigned top = 0U;
  float peak = -1.0f;
  for (unsigned k = 0U; k < n; ++k) {
    const float p = (float)pred_tab[k / GTT_BATCH][k % GTT_BATCH] * cfg.scale;
    if (p >= f) return (float)(k * GTT_SAMPLE_MS);
    if (p > peak) { peak = p; top = k; }
  }
  return (float)(top * GTT_SAMPLE_MS);
}

static float thrust_at(uint32_t t)
{
  if (fallback) return pred_at((float)t - ign_ref_ms);
  if (t < cfg.stream_start_ms) return 0.0f;
  const uint32_t s = t - cfg.stream_start_ms;
  const unsigned k = s / GTT_SAMPLE_MS, b = k / GTT_BATCH, b2 = (k + 1U) / GTT_BATCH;
  const uint16_t end = atomic_load_explicit(&live_end, memory_order_acquire);
  play_seq = (uint16_t)b;
  if (end != GTT_NO_SEQ && b > end) {
    gstate = GTT_S_ENDED;
    thrust_done = true;
    return 0.0f;
  }
  if (b < GTT_LIVE_MAX && live_bit(b)) {
    miss_run = 0U;
    const float fa = live_tab[b][k % GTT_BATCH];
    const float fb = (b2 < GTT_LIVE_MAX && (b2 == b || live_bit(b2))) ? (float)live_tab[b2][(k + 1U) % GTT_BATCH] : fa;
    const float f = (fa + (fb - fa) * (float)(s % GTT_SAMPLE_MS) / (float)GTT_SAMPLE_MS) * cfg.scale;
    if (!ignited && f > ign_thr) {
      ignited = true;
      ign_seen = 1U;
      /* The crossing itself (the sample before was live, below), else the
       * level's place on the predicted curve: taking this late sample as
       * the crossing put the reference up to the lost batches late, and a
       * later gap then filled at up to 2x the motor's thrust. */
      ign_ref_ms = (float)t - (live_below ? pred_cross_ms : pred_level_ms(f));
    }
    live_below = f <= ign_thr;
    last_live = f;
    last_live_t = t;
    gstate = GTT_S_LIVE;
    return f;
  }
  /* Before the predicted ignition (and no live one seen) a missing batch is
   * the quiet pad: zero, and the stream may still catch up. */
  live_below = false;
  if (!ignited && t < cfg.pred_ign_ms) return 0.0f;
  if (!ignited) ign_ref_ms = (float)cfg.pred_ign_ms;
  /* The batch due now is missing: its 200 ms come from the predicted curve,
   * aligned on the live ignition when one was seen. GTT_STOP_BATCHES in a row
   * missing means the stream stopped or lags past the delay: the predicted
   * curve from here on. */
  if (b != last_missing) {
    if (miss_run == 0U) {
      /* A new gap: the live/predicted ratio at the last live sample. */
      const float p = ignited ? pred_value((float)last_live_t - ign_ref_ms) : 0.0f;
      gap_k = p > ign_thr ? last_live / p : 1.0f;
      if (gap_k < 0.5f) gap_k = 0.5f;
      if (gap_k > 2.0f) gap_k = 2.0f;
    }
    last_missing = (uint16_t)b;
    ++patched;
    if (++miss_run >= GTT_STOP_BATCHES) {
      fallback = true;
      gstate = GTT_S_FALLBACK;
      say("IGT thrust: stream stopped, prediction");
    }
    dirty = 1U;
  }
  return pred_at((float)t - ign_ref_ms);
}

/* (1 - x)^n for 0 <= x <= 0.3 without libm (powf linked 2.2 KB): ln(1 - x)
 * to x^5, then exp as (Taylor of y/8)^8; relative error below 2e-6 at the
 * 4.6 km ceiling (x = 0.1). */
static float isa_pow(float x, float n)
{
  if (x < 0.0f) x = 0.0f;
  if (x > 0.3f) x = 0.3f;
  const float y = -n * x * (1.0f + x * (0.5f + x * (0.33333333f + x * (0.25f + x * 0.2f)))) * 0.125f;
  float e = 1.0f + y * (1.0f + y * (0.5f + y * (0.16666667f + y * 0.041666668f)));
  e *= e;
  e *= e;
  return e * e;
}

/* ISA troposphere from the pad's measured state: T = T_pad - L h,
 * p = p_pad (T / T_pad)^5.2559, rho = rho_pad (T / T_pad)^4.2559. */
static float isa_x(float alt) { return 0.0065f * alt / t_pad_k; }
static float density(float alt) { return rho_pad * isa_pow(isa_x(alt), 4.2559f); }

static void step(float thrust, unsigned chutes)
{
  const float dt = STEP_MS * 0.001f;
  if (pred_impulse > 0.0f && thrust > 0.0f) {
    mass -= cfg.prop_kg * thrust * dt / pred_impulse;
    if (mass < cfg.dry_kg) mass = cfg.dry_kg;
  }
  if (!lifted) {
    if (thrust <= mass * G0) { vel = 0.0f; f_spec = G0; return; }
    lifted = flown = true;
  }
  const float cda = cfg.cda + ((chutes & 1U) ? cfg.drogue_cda : 0.0f) +
                    ((chutes & 2U) ? cfg.main_cda : 0.0f);
  const float drag = 0.5f * density(alt) * cda * vel * fabsf(vel);
  const float a = (thrust - drag) / mass - G0;
  vel += a * dt;
  alt += vel * dt;
  f_spec = a + G0;
  if (alt <= 0.0f && vel < 0.0f) { alt = 0.0f; vel = 0.0f; lifted = false; f_spec = G0; }
}

static void advance(uint32_t now)
{
  if (!started) return;
  const int32_t p = (int32_t)(now - t0) - (int32_t)cfg.delay_ms;
  if (p < 0) return;
  const unsigned chutes = gtt_port_chutes();
  while ((int32_t)(tp + STEP_MS) <= p) {
    tp += STEP_MS;
    const float f = thrust_at(tp);
    thrust_now = (int16_t)(f > 32767.0f ? 32767.0f : f);
    step(f, chutes);
    ground_ms = (lifted || !thrust_done || f > 0.0f) ? 0U : ground_ms + STEP_MS;
  }
}

void gtt_launch(uint32_t now)
{
  t0 = now;
  tp = 0U;
  alt = vel = 0.0f;
  mass = cfg.dry_kg + cfg.prop_kg;
  f_spec = G0;
  p_pad = 0.0f;
  t_pad_k = 288.15f;
  rho_pad = 1.225f;
  lifted = flown = ignited = fallback = thrust_done = live_below = false;
  ign_ref_ms = (float)cfg.pred_ign_ms;
  last_live = 0.0f;
  last_live_t = 0U;
  gap_k = 1.0f;
  ground_ms = acc_hi_ms = alt_hi_ms = 0U;
  last_acc_ms = now;
  lp[0] = lp[1] = 0.0f;
  lp[2] = G0;
  play_seq = GTT_NO_SEQ;
  motion = 0U;
  last_missing = GTT_NO_SEQ;
  miss_run = patched = 0U;
  started = true;
  gstate = GTT_S_READY;
  dirty = 1U;
}

/* Real motion: the stand holds the vehicle, so a sustained real acceleration
 * well above 1 g, or a real climb, means it is flying. Vibration averages out
 * of the per-axis low-pass; a plume's pressure transient is short and small. */
static bool real_accl_moving(const float real[3], uint32_t now)
{
  const uint32_t dt_ms = now - last_acc_ms;
  last_acc_ms = now;
  float k = (float)dt_ms * 0.001f / MOTION_TAU_S;
  if (k > 1.0f) k = 1.0f;
  for (unsigned i = 0U; i < 3U; ++i) lp[i] += (real[i] - lp[i]) * k;
  const float n2 = lp[0] * lp[0] + lp[1] * lp[1] + lp[2] * lp[2];
  acc_hi_ms = n2 > MOTION_ACC * MOTION_ACC ? acc_hi_ms + dt_ms : 0U;
  return acc_hi_ms >= MOTION_ACC_MS;
}

void gtt_accl(float out[3], const float real[3], uint32_t now)
{
  if (real_accl_moving(real, now)) motion = 1U;
  advance(now);
  out[0] = 0.0f;
  out[1] = 0.0f;
  out[2] = f_spec;
}

uint32_t gtt_delay_ms(void) { return cfg.delay_ms; }

void gtt_gyro(float out[3]) { out[0] = out[1] = out[2] = 0.0f; }

int gtt_baro(float out[3], const float real[3], uint32_t now)
{
  static uint32_t last_baro;
  if (p_pad <= 0.0f) {
    /* the pad's real pressure and temperature at the first sample */
    p_pad = real[1] > 1000.0f ? real[1] : 101325.0f;
    t_pad_k = real[2] + 273.15f > 200.0f ? real[2] + 273.15f : 288.15f;
    rho_pad = p_pad / (287.05f * t_pad_k);
    last_baro = now;
  }
  alt_hi_ms = real[0] > MOTION_ALT ? alt_hi_ms + (now - last_baro) : 0U;
  last_baro = now;
  if (motion || alt_hi_ms >= MOTION_ALT_MS) {
    started = false;
    gstate = GTT_S_DROPPED;
    dirty = 1U;
    return GTT_EV_REAL_MOTION;
  }
  advance(now);
  out[0] = alt;
  out[1] = p_pad * isa_pow(isa_x(alt), 5.2559f);
  out[2] = t_pad_k * (1.0f - isa_x(alt)) - 273.15f;
  if (ground_ms >= END_HOLD_MS) {
    started = false;
    gstate = GTT_S_ENDED;
    dirty = 1U;
    return GTT_EV_ENDED;
  }
  return GTT_EV_NONE;
}

void gtt_gps(float fix[3], uint32_t now)
{
  (void)now;
  fix[0] = LAUNCH_SITE_LAT;
  fix[1] = LAUNCH_SITE_LON;
  fix[2] = LAUNCH_SITE_SEA + alt;
}


/* Telemetry task: GT_THRUST_STATUS. Every 200 ms while something changed
 * (the station's resend decisions run on it), else every second while the
 * thrust source is selected, and three more times after it stops. */
bool gtt_status(uint8_t out[GTT_STATUS_BYTES], uint32_t now)
{
  static uint8_t quiet_sent;
  const uint8_t s = gstate;
  const uint32_t age = now - status_last;
  if (s == GTT_S_OFF) return false;
  const bool stopped = s == GTT_S_STOPPED || s == GTT_S_DROPPED;
  if (stopped && quiet_sent >= 3U && !dirty) return false;
  if (age < 200U || (!dirty && age < 1000U)) return false;
  dirty = 0U;
  status_last = now;
  quiet_sent = stopped ? (uint8_t)(quiet_sent + 1U) : 0U;
  out[0] = cfg.session;
  out[1] = (uint8_t)(s | (cfg_ok ? GTT_ST_CONFIG : 0U) |
                     (cfg_ok && pred_next == cfg.n_pred ? GTT_ST_PRED : 0U) |
                     (ign_seen ? GTT_ST_IGNITED : 0U));
  put16(out + 2, live_next);
  put16(out + 4, live_high);
  put16(out + 6, pred_next);
  put16(out + 8, play_seq);
  put16(out + 10, (uint16_t)thrust_now);
  put16(out + 12, patched);
  return true;
}

#endif /* FC_GROUND_TEST */
