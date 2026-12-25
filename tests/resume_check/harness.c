/* Host harness for Core/Src/resume_check.c (tests/test_resume_check.py).
 *
 * "flight": a modelled flight (boost, coast, drogue, main) is reset at every
 * 0.25 s and comes back after each gap with the FC down meanwhile (no
 * deployment during the gap). Every resume whose vehicle is still in the
 * air, or still on the pad (Armed), or landed (Landed) must match; one whose
 * vehicle hit the ground during the gap must not.
 *
 * "bench": every saved state between Launch and Reefing restored onto a
 * still FC (bench or pad), at many live altitude offsets (a HITL baro
 * reference makes the offset arbitrary), noise levels, pressure gusts,
 * weather drift, tilts and accelerometer noise, with and without the IMU,
 * and carried around by hand: none may match. */
#include "resume_check.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define G 9.80665
static uint64_t rng = 0x9E3779B97F4A7C15ull;
static double urand(void)
{
  rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
  return (double)(rng >> 11) * (1.0 / 9007199254740992.0);
}
static double gauss(void)
{
  double u = urand(), v = urand();
  if (u < 1e-12) u = 1e-12;
  return sqrt(-2.0 * log(u)) * cos(2.0 * M_PI * v);
}

/* The vehicle: 3.5 s at 60 m/s^2 of thrust, body drag terminal ~120 m/s,
 * drogue 25 m/s, main 6.5 m/s. */
typedef struct { double h, v; int chute; } vehicle;
static double k_of(int chute)
{
  return chute == 2 ? G / (6.5 * 6.5) : chute == 1 ? G / (25.0 * 25.0) : G / (120.0 * 120.0);
}
static double net_accel(const vehicle *s, double t)
{
  if (t < 0.0) return 0.0;
  const double thrust = t < 3.5 ? 60.0 : 0.0;
  return thrust - G - k_of(s->chute) * s->v * fabs(s->v);
}
static void step(vehicle *s, double t, double dt)
{
  if (t < 0.0) return;
  s->v += net_accel(s, t) * dt;
  s->h += s->v * dt;
  if (s->h <= 0.0 && t > 1.0) { s->h = 0.0; s->v = 0.0; }
}

/* The nominal flight with the FC up: event times and the FC's state. */
static double t_apo, t_main, t_td;
static void nominal(void)
{
  vehicle s = {0, 0, 0};
  t_apo = t_main = t_td = -1;
  for (double t = 0.0; t < 2000.0; t += 0.001) {
    if (t_apo < 0 && t > 3.5 && s.v <= 0.0) t_apo = t;
    if (t_apo > 0 && t >= t_apo + 1.0 && s.chute == 0) s.chute = 1;
    if (s.chute == 1 && s.h <= 457.2 && s.v < 0) { s.chute = 2; t_main = t; }
    step(&s, t, 0.001);
    if (t > 5.0 && s.h <= 0.0) { t_td = t; break; }
  }
}
static int phase_at(double t)
{
  if (t < 0.2) return 2;                 /* Armed */
  if (t < 0.5) return 3;                 /* Launch */
  if (t < 3.5) return 4;                 /* Ascent */
  if (t < t_apo + 0.5) return 5;         /* Coast */
  if (t < t_apo + 1.0) return 6;         /* Apogee */
  if (t < t_main) return 7;              /* Descent */
  if (t < t_td + 3.0) return 8;          /* Reefing */
  return 9;                              /* Landed */
}
static int chute_at(double t) { return t >= t_main ? 2 : t >= t_apo + 1.0 ? 1 : 0; }
static vehicle state_at(double t)
{
  vehicle s = {0, 0, 0};
  for (double u = 0.0; u < t; u += 0.001) {
    s.chute = chute_at(u);
    step(&s, u, 0.001);
  }
  return s;
}

/* The body's specific force (m/s^2): along the body axis in boost and
 * coast; under a chute a swing of +-15 deg at 0.6 Hz; at rest gravity. */
static void specific_force(const vehicle *s, double t, double phase, float out[3])
{
  const double f = net_accel(s, t) + G;
  if (s->h <= 0.0 && t > 1.0) { out[0] = 0; out[1] = 0; out[2] = (float)G; }
  else if (s->chute) {
    const double th = 15.0 * M_PI / 180.0 * sin(2.0 * M_PI * 0.6 * t + phase);
    out[0] = 0; out[1] = (float)(f * sin(th)); out[2] = (float)(f * cos(th));
  } else { out[0] = 0; out[1] = 0; out[2] = (float)f; }
  for (int k = 0; k < 3; ++k) out[k] += (float)(0.003 * G * gauss());
}

static const double gaps[] = {0.5, 2.0, 5.0, 10.0, 16.4, 25.0, 40.0, 59.0};
#define NGAPS (sizeof gaps / sizeof gaps[0])
#define BOOT_MS 100U
#define FIRST_MS 600U

static uint8_t run_window(const resume_saved *saved, int nsamp, double (*baro)(int, double),
                          void (*imu)(int, double, float[3]), bool with_imu)
{
  resume_check c;
  resume_check_begin(&c, saved);
  uint8_t v = RESUME_CHECK_PENDING;
  for (int i = 0; i < nsamp && v == RESUME_CHECK_PENDING; ++i) {
    const uint32_t t = FIRST_MS + 40U * (uint32_t)i;
    float a[3];
    imu(i, t * 0.001, a);
    v = resume_check_baro(&c, t, (float)baro(i, t * 0.001), with_imu ? a : NULL);
  }
  return v;
}

/* Flight: the live window replays the frozen-chute continuation. */
static double live_t0, swing;
static double sig_h;
static vehicle live_traj[40];
static double flight_baro(int i, double t) { (void)t; return live_traj[i].h + sig_h * gauss(); }
static void flight_imu(int i, double t, float a[3]) { (void)t; specific_force(&live_traj[i], live_t0 + 0.04 * i, swing, a); }

static int flight_cases(bool steady_main_report)
{
  int bad = 0, n_match = 0, n_crash = 0, n_steady = 0, n_steady_reject = 0, n_main_refused = 0;
  for (double tr = -1.0; tr < t_td + 10.0; tr += 0.25) {
    const vehicle at = state_at(tr);
    const int phase = phase_at(tr);
    for (unsigned gi = 0; gi < NGAPS; ++gi) {
      const double gap = gaps[gi];
      vehicle s = at;
      s.chute = chute_at(tr);
      double t = tr;
      const double start = tr + gap + (FIRST_MS - BOOT_MS) * 0.001;
      for (; t < start; t += 0.001) step(&s, t, 0.001);
      live_t0 = t; swing = 6.28 * urand();
      for (int i = 0; i < 40; ++i) {
        live_traj[i] = s;
        for (int k = 0; k < 40; ++k) { step(&s, t, 0.001); t += 0.001; }
      }
      /* Down for the whole window: crashed (ballistic) or landed during
       * the gap. Landing inside the window: either verdict. */
      const bool on_ground = live_traj[0].h <= 0.0 && t > 2.0;
      const bool lands_in_window = !on_ground && live_traj[24].h <= 0.0 && t > 2.0;
      sig_h = s.chute ? 1.0 : 0.5;
      const resume_saved saved = { (float)(at.h + 2.0 * gauss()), (float)(at.v + 1.0 * gauss()),
                                   (uint8_t)phase, (uint32_t)(gap * 1000.0), BOOT_MS };
      const uint8_t v = run_window(&saved, 40, flight_baro, flight_imu, true);
      const bool airborne_phase = phase >= 3 && phase <= 8;
      if (lands_in_window && airborne_phase) continue;
      if (on_ground && airborne_phase) {
        ++n_crash;
        if (v == RESUME_CHECK_MATCH) {
          ++bad;
          if (bad < 10) printf("BAD crash matched: tr=%.2f gap=%.1f phase=%d\n", tr, gap, phase);
        }
      } else {
        ++n_match;
        /* Under the main nothing is left to fire: a refusal there is
         * allowed (counted), never required. */
        if (v != RESUME_CHECK_MATCH && live_traj[0].chute == 2 && phase == 8) { ++n_main_refused; continue; }
        if (v != RESUME_CHECK_MATCH) {
          ++bad;
          if (bad < 10) printf("BAD flight rejected: tr=%.2f gap=%.1f phase=%d h=%.0f v=%.1f live_h=%.0f live_v=%.1f verdict=%u\n",
                               tr, gap, phase, at.h, at.v, live_traj[24].h, live_traj[24].v, v);
        }
      }
    }
  }
  /* Steady canopy under the drogue (no swing): must match. */
  for (double tr = t_apo + 3.0; tr < t_main - 3.0; tr += 2.0) {
    const vehicle at = state_at(tr);
    for (unsigned gi = 0; gi < NGAPS; ++gi) {
      const double gap = gaps[gi];
      const double t0 = gap + (FIRST_MS - BOOT_MS) * 0.001;
      if (at.h - 25.0 * (t0 + 1.0) < 457.2) continue;   /* the main would be out */
      resume_check c;
      const resume_saved saved = { (float)at.h, (float)at.v, 7, (uint32_t)(gap * 1000.0), BOOT_MS };
      resume_check_begin(&c, &saved);
      uint8_t v = RESUME_CHECK_PENDING;
      for (int i = 0; i < 40 && v == RESUME_CHECK_PENDING; ++i) {
        float a[3] = {(float)(0.003 * G * gauss()), (float)(0.003 * G * gauss()), (float)(G + 0.003 * G * gauss())};
        v = resume_check_baro(&c, FIRST_MS + 40U * (uint32_t)i, (float)(at.h - 25.0 * (t0 + 0.04 * i) + gauss()), a);
      }
      ++n_match;
      if (v != RESUME_CHECK_MATCH) {
        ++bad;
        printf("BAD steady drogue rejected: tr=%.1f gap=%.1f verdict=%u\n", tr, gap, v);
      }
    }
  }
  /* Steady canopy under the main (no swing): reported, not required. */
  if (steady_main_report) {
    for (double tr = t_main + 1.0; tr < t_td - 20.0; tr += 5.0) {
      const vehicle at = state_at(tr);
      for (int i = 0; i < 40; ++i) { live_traj[i] = at; live_traj[i].h -= 6.5 * (2.0 + 0.04 * i); }
      resume_check c;
      const resume_saved saved = { (float)at.h, (float)at.v, 8, 1500, BOOT_MS };
      resume_check_begin(&c, &saved);
      uint8_t v = RESUME_CHECK_PENDING;
      for (int i = 0; i < 40 && v == RESUME_CHECK_PENDING; ++i) {
        float a[3] = {0, 0, (float)(G + 0.002 * G * gauss())};
        v = resume_check_baro(&c, FIRST_MS + 40U * (uint32_t)i, (float)(live_traj[i].h + gauss()), a);
      }
      ++n_steady;
      if (v != RESUME_CHECK_MATCH) ++n_steady_reject;
    }
  }
  printf("flight: %d must-match, %d crashed-in-gap must-reject, %d wrong; under the main %d refused (allowed); steady main: %d/%d refused (allowed)\n",
         n_match, n_crash, bad, n_main_refused, n_steady_reject, n_steady);
  return bad;
}

/* Bench / pad: a still FC. */
static double b_off, b_sig, b_gust_a, b_gust_p, b_drift, b_tilt, b_asig, b_carry;
static double b_gust_ph;
static double bench_baro(int i, double t)
{
  (void)i;
  return b_off + b_sig * gauss() + b_gust_a * sin(2.0 * M_PI * t / b_gust_p + b_gust_ph) +
         b_drift * t + b_carry * 0.5 * sin(2.0 * M_PI * 0.5 * t);
}
static void bench_imu(int i, double t, float a[3])
{
  (void)i; (void)t;
  a[0] = (float)(b_asig * G * gauss() + b_carry * 0.2 * G * gauss());
  a[1] = (float)(G * sin(b_tilt) + b_asig * G * gauss() + b_carry * 0.2 * G * gauss());
  a[2] = (float)(G * cos(b_tilt) + b_asig * G * gauss() + b_carry * 0.2 * G * gauss());
}

static int bench_cases(void)
{
  int bad = 0; long n = 0, n_imu_rest = 0;
  const double sigs[] = {0.1, 0.5, 2.0};   /* barometer noise (m, 1 sigma) */
  /* Pressure gusts as altitude: amplitude (m), period (s). 5 m is 60 Pa. */
  const double gusts[][2] = {{0, 1}, {0.5, 0.5}, {2, 1}, {5, 1}, {5, 3}};
  const double tilts[] = {0.0, 0.3, 1.57, 3.14};
  const double asigs[] = {0.001, 0.005, 0.01};
  for (double tr = 0.25; tr < t_td + 3.0; tr += 1.0) {
    const int phase = phase_at(tr);
    if (phase < 3 || phase > 8) continue;
    const vehicle at = state_at(tr);
    for (unsigned gi = 0; gi < NGAPS; ++gi) {
      const double gap = gaps[gi];
      const double offs[] = {-800, -30, 0, 3, 50, 500, 2000, at.h, at.h + at.v * gap,
                             at.h + at.v * gap - 0.5 * G * gap * gap};
      for (unsigned oi = 0; oi < sizeof offs / sizeof offs[0]; ++oi)
      for (unsigned si = 0; si < 3; ++si)
      for (unsigned gu = 0; gu < 5; ++gu)
      for (int mode = 0; mode < 3; ++mode) {   /* 0 still + IMU, 1 still no IMU, 2 carried */
        b_off = offs[oi]; b_sig = sigs[si]; b_gust_a = gusts[gu][0]; b_gust_p = gusts[gu][1];
        b_gust_ph = 6.28 * urand(); b_drift = (urand() - 0.5) * 0.05;
        b_tilt = tilts[(unsigned)(urand() * 4) % 4]; b_asig = asigs[(unsigned)(urand() * 3) % 3];
        b_carry = mode == 2 ? 1.0 : 0.0;
        /* Carried by hand (the IMU moving): only the barometer can refuse.
         * Required with real barometer noise (<= 0.5 m) and gusts <= 0.5 m;
         * the rest is reported by carried_report(). */
        if (mode == 2 && (b_gust_a > 0.5 || b_sig > 0.5)) continue;
        const resume_saved saved = { (float)at.h, (float)at.v, (uint8_t)phase,
                                     (uint32_t)(gap * 1000.0), BOOT_MS };
        const uint8_t v = run_window(&saved, 40, bench_baro, bench_imu, mode != 1);
        if (mode == 1 && v != RESUME_CHECK_IMU_NONE && v != RESUME_CHECK_MATCH) { /* refused earlier */ }
        ++n;
        if (v == RESUME_CHECK_IMU_REST) ++n_imu_rest;
        if (v == RESUME_CHECK_MATCH) {
          ++bad;
          if (bad < 10) printf("BAD bench matched: tr=%.2f gap=%.1f phase=%d off=%.0f sig=%.1f gust=%.0f/%.0f mode=%d\n",
                               tr, gap, phase, b_off, b_sig, b_gust_a, b_gust_p, mode);
        }
      }
    }
  }
  printf("bench: %ld still/carried resumes, %ld refused by the IMU, %d matched (must be 0)\n", n, n_imu_rest, bad);
  return bad;
}

/* Carried around in a gale (gusts > 2 m with the IMU moving): reported. */
static void gale_report(void)
{
  long n = 0, m = 0, n2 = 0, m2 = 0;
  for (double tr = 0.25; tr < t_td; tr += 2.0) {
    const int phase = phase_at(tr);
    if (phase < 3 || phase > 8) continue;
    const vehicle at = state_at(tr);
    for (unsigned gi = 0; gi < NGAPS; ++gi)
    for (int rep = 0; rep < 20; ++rep) {
      b_off = 0; b_sig = 0.5; b_gust_a = 0.5 + 4.5 * urand(); b_gust_p = 0.5 + 4.5 * urand();
      b_gust_ph = 6.28 * urand(); b_drift = 0; b_tilt = 0; b_asig = 0.005; b_carry = 1.0;
      const resume_saved saved = { (float)at.h, (float)at.v, (uint8_t)phase, (uint32_t)(gaps[gi] * 1000.0), BOOT_MS };
      ++n;
      if (run_window(&saved, 40, bench_baro, bench_imu, true) == RESUME_CHECK_MATCH) ++m;
    }
  }
  for (double tr = 0.25; tr < t_td; tr += 1.0) {
    const int phase = phase_at(tr);
    if (phase < 3 || phase > 8) continue;
    const vehicle at = state_at(tr);
    for (unsigned gi = 0; gi < NGAPS; ++gi)
    for (int rep = 0; rep < 20; ++rep) {
      b_off = 0; b_sig = 2.0; b_gust_a = 0; b_gust_p = 1; b_drift = 0; b_tilt = 0; b_asig = 0.005; b_carry = 1.0;
      const resume_saved saved = { (float)at.h, (float)at.v, (uint8_t)phase, (uint32_t)(gaps[gi] * 1000.0), BOOT_MS };
      ++n2;
      if (run_window(&saved, 40, bench_baro, bench_imu, true) == RESUME_CHECK_MATCH) ++m2;
    }
  }
  printf("carried by hand in gusts of 0.5-5 m: %ld/%ld matched (residual, reported)\n", m, n);
  printf("carried by hand, barometer noise 2 m: %ld/%ld matched (residual, reported)\n", m2, n2);
}

/* Failed drogue: a nose-down fall from a 4.5 km apogee with almost no drag
 * (terminal 340 m/s), reset at any time while faster than 150 m/s, back
 * after gaps of 0.5-20 s still in the air: every resume must match (it
 * must stay free to fire the drogue and the main). */
static int fastfall_cases(void)
{
  const double k = G / (340.0 * 340.0);
  int bad = 0, n = 0;
  double vfast = 0.0;
  for (double tr = 0.0; ; tr += 0.5) {
    double h = 4500.0, v = 0.0;
    for (double u = 0.0; u < tr; u += 0.001) { v += (-G + k * v * v) * 0.001; h += v * 0.001; }
    if (h < 300.0) break;
    if (v > -150.0) continue;
    for (unsigned gi = 0; gi < 6; ++gi) {
      const double gap = gaps[gi];
      double hh = h, vv = v;
      for (double u = 0.0; u < gap + (FIRST_MS - BOOT_MS) * 0.001; u += 0.001) {
        vv += (-G + k * vv * vv) * 0.001; hh += vv * 0.001;
      }
      for (int i = 0; i < 40; ++i) {
        live_traj[i].h = hh; live_traj[i].v = vv; live_traj[i].chute = 0;
        for (int j = 0; j < 40; ++j) { vv += (-G + k * vv * vv) * 0.001; hh += vv * 0.001; }
      }
      if (live_traj[39].h < 50.0) continue;
      if (-live_traj[24].v > vfast) vfast = -live_traj[24].v;
      resume_check c;
      const resume_saved saved = { (float)h, (float)v, (uint8_t)(gi & 1U ? 5 : 7), (uint32_t)(gap * 1000.0), BOOT_MS };
      resume_check_begin(&c, &saved);
      uint8_t verdict = RESUME_CHECK_PENDING;
      for (int i = 0; i < 40 && verdict == RESUME_CHECK_PENDING; ++i) {
        /* The drag along the body, and a tumble's wobble. */
        const double d = k * live_traj[i].v * live_traj[i].v;
        float a[3] = { (float)(0.05 * G * sin(0.9 * i)), (float)(0.05 * G * cos(0.7 * i)), (float)d };
        verdict = resume_check_baro(&c, FIRST_MS + 40U * (uint32_t)i, (float)(live_traj[i].h + 0.5 * gauss()), a);
      }
      ++n;
      if (verdict != RESUME_CHECK_MATCH) {
        ++bad;
        if (bad < 10) printf("BAD fast fall refused: tr=%.1f gap=%.1f v=%.0f live_v=%.0f verdict=%u\n",
                             tr, gap, v, live_traj[24].v, verdict);
      }
    }
  }
  printf("fast fall: %d resumes up to %.0f m/s, %d refused (must be 0)\n", n, vfast, bad);
  return bad || n < 20;
}

/* A finite but absurd saved state is no flight: refused as FIT. */
static int absurd_cases(void)
{
  const float states[][2] = { {1000.0f, 1e4f}, {1000.0f, -1e4f}, {1000.0f, 1e20f}, {1000.0f, -3e19f},
                              {2e4f, -50.0f}, {1e30f, 0.0f}, {-2e4f, 0.0f}, {1000.0f, 421.0f} };
  int bad = 0;
  for (unsigned k = 0; k < sizeof states / sizeof states[0]; ++k)
    for (uint8_t phase = 2; phase <= 9; ++phase) {
      resume_check c;
      const resume_saved saved = { states[k][0], states[k][1], phase, 17000, BOOT_MS };
      resume_check_begin(&c, &saved);
      uint8_t v = RESUME_CHECK_PENDING;
      for (int i = 0; i < 40 && v == RESUME_CHECK_PENDING; ++i) {
        const float a[3] = { 0.0f, (float)(0.3 * i), 3.0f };
        v = resume_check_baro(&c, FIRST_MS + 40U * (uint32_t)i, 500.0f - 30.0f * 0.04f * (float)i, a);
      }
      if (v != RESUME_CHECK_FIT) { ++bad; printf("BAD absurd h=%g v=%g phase=%u verdict=%u\n", states[k][0], states[k][1], phase, v); }
    }
  printf("absurd saved states: %d not refused as FIT (must be 0)\n", bad);
  return bad;
}

/* Timeout: no barometer within the window. */
static int timeout_case(void)
{
  resume_check c;
  const resume_saved saved = {1000, 50, 5, 2000, BOOT_MS};
  resume_check_begin(&c, &saved);
  if (resume_check_poll(&c, 1000) != RESUME_CHECK_PENDING) return 1;
  if (resume_check_poll(&c, 3999) != RESUME_CHECK_PENDING) return 1;
  if (resume_check_poll(&c, 4000) != RESUME_CHECK_NO_BARO) return 1;
  if (resume_check_pending(&c)) return 1;
  /* Some barometer samples, but no complete window. */
  resume_check_begin(&c, &saved);
  if (resume_check_poll(&c, 1000) != RESUME_CHECK_PENDING) return 1;
  for (uint32_t i = 0; i < 5; ++i)
    if (resume_check_baro(&c, 1100U + 40U * i, 1000.0f, NULL) != RESUME_CHECK_PENDING) return 1;
  if (resume_check_poll(&c, 4000) != RESUME_CHECK_TIMEOUT) return 1;
  printf("timeout: refused after %u ms without a window (NO_BARO with none, TIMEOUT with some)\n",
         RESUME_CHECK_TIMEOUT_MS);
  return 0;
}

int main(int argc, char **argv)
{
  nominal();
  printf("model: apogee %.1f s, main %.1f s, touchdown %.1f s\n", t_apo, t_main, t_td);
  if (argc > 1 && !strcmp(argv[1], "flight")) return flight_cases(true) ? 1 : 0;
  if (argc > 1 && !strcmp(argv[1], "bench")) { int b = bench_cases(); gale_report(); return b ? 1 : 0; }
  if (argc > 1 && !strcmp(argv[1], "timeout")) return timeout_case();
  if (argc > 1 && !strcmp(argv[1], "fastfall")) return fastfall_cases();
  if (argc > 1 && !strcmp(argv[1], "absurd")) return absurd_cases();
  return 2;
}
