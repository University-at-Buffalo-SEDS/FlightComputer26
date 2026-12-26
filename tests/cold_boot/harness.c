/* Cold-boot airborne rule (Core/Inc/cold_boot_rule.h) on modelled sensors.
 *
 * ./harness key=value ...   one scenario; prints its verdict
 *   kind   pad | walk | linear | ballistic | boost | coast | doorslam | hvac |
 *          gust | drop | steps | jumps
 *   v      m/s (linear, ballistic start, boost/coast start), up positive
 *   a      m/s^2 (boost), h0 m above the saved pad at the boot
 *   dur    s the motion lasts (linear; then the vehicle rests), 0: always;
 *          vamp m/s added and taken in alternate seconds (linear)
 *   imu    still | handled | swing | freefall | none | boost | coast
 *   swing  g of canopy swing (imu=swing)
 *   amp, hramp  doorslam: step Pa (100); hvac: Pa (50) reached over hramp s (3)
 *   u, ramp  gust: peak wind (m/s) reached linearly over ramp (s); gsign 1
 *          stagnation (pressure up), -1 suction (pressure down)
 *   weather  m of barometric drift since the launch (pressure only; GPS does
 *          not see it), wrate m/s of drift
 *   gps    0/1, vacc m, gpsoff m (GPS minus true height), ground 0/1 (saved),
 *          gpsh m from the pad (north), glag s the fix lags the truth
 *   recent 0/1 (the record's 24 h check), baro 0/1, pn Pa of noise, seed
 *   bper ms barometer period (40), jit ms uniform jitter, drop: every drop-th
 *          sample lost (0 none)
 * Output: "verdict=<RISING|FALLING|GIVE_UP|PENDING> t=<s> why=<n> h=<m> v=<m/s>"
 */
#include "cold_boot_rule.h"
#include "baro_reference.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define P0 91000.0f            /* saved pad pressure (about 890 m MSL) */
#define RHO 1.1f
#define G 9.80665f
#define GROUND_MSL 900.0f
#define PAD_LAT 31.758f
#define PAD_LON -102.046f

static struct {
  char kind[16], imu[16];
  double v, a, h0, dur, swing, u, ramp, weather, wrate, vacc, gpsoff, pn, gsign, gpsh, glag, vamp, amp, hramp, bper, jit;
  int gps, ground, recent, baro, drop;
  unsigned seed;
} s = {"pad", "still", 0, 0, 0, 0, 0.3, 0, 5, 0, 0, 3, 0, 0.9, 1, 50, 0, 0, -1, 3, 40, 0, 0, 1, 1, 1, 0, 1};

static unsigned rng = 1;
static double uni(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (rng & 0xffffff) / 16777216.0; }
static double gauss(void) { double a = uni() + 1e-12, b = uni(); return sqrt(-2.0 * log(a)) * cos(6.283185307 * b); }

/* True height above the saved pad level (m) at t (s since the motion
 * starts), and its rate. */
static void truth(double t, double *h, double *v)
{
  const char *k = s.kind;
  *v = 0.0;
  if (!strcmp(k, "pad") || !strcmp(k, "doorslam") || !strcmp(k, "hvac") || !strcmp(k, "gust")) {
    *h = 0.0;
  } else if (!strcmp(k, "walk")) {
    *h = 0.25 * sin(6.283185 * 1.5 * t); *v = 0.25 * 6.283185 * 1.5 * cos(6.283185 * 1.5 * t);
  } else if (!strcmp(k, "linear")) {
    const double tt = s.dur > 0 && t > s.dur ? s.dur : t;
    *h = s.h0 + s.v * tt; *v = s.dur > 0 && t > s.dur ? 0.0 : s.v;
    if (s.vamp != 0.0) { /* +vamp and -vamp in alternate seconds */
      const double whole = floor(tt), part = tt - whole;
      const int odd = ((long)whole) & 1;
      *h += s.vamp * (odd ? 1.0 - part : part);
      *v += odd ? -s.vamp : s.vamp;
    }
  } else if (!strcmp(k, "ballistic")) {
    *h = s.h0 + s.v * t - 0.5 * G * t * t; *v = s.v - G * t;
  } else if (!strcmp(k, "boost")) {
    *h = s.h0 + s.v * t + 0.5 * s.a * t * t; *v = s.v + s.a * t;
  } else if (!strcmp(k, "coast")) {
    const double d = 1.3 * G; /* gravity and drag */
    double tt = t; if (tt > s.v / d) tt = s.v / d;
    *h = s.h0 + s.v * tt - 0.5 * d * tt * tt; *v = s.v - d * tt;
  } else if (!strcmp(k, "drop")) {
    if (t < 5.0) *h = 0.0; else if (t < 5.45) { const double q = t - 5.0; *h = -0.5 * G * q * q; *v = -G * q; } else *h = -1.0;
  } else if (!strcmp(k, "steps")) {
    *h = s.h0 + s.v * floor(t); /* jumps of v metres each second */
  } else if (!strcmp(k, "jumps")) {
    /* A smooth fall at v with a jump of amp metres between the 1 s windows
     * (they start 0.3 s after the boot): each window fits, the whole does
     * not add up. */
    *h = s.h0 + s.v * t - s.amp * floor((t - 0.28) / 1.0);
  } else { *h = 0.0; }
}

/* Pressure that is not height: door slams, HVAC, wind on the port. */
static double extra_pa(double t)
{
  if (!strcmp(s.kind, "doorslam")) return fmod(t, 2.0) < 0.3 ? (s.amp < 0 ? 100.0 : s.amp) : 0.0;
  if (!strcmp(s.kind, "hvac")) {
    const double amp = s.amp < 0 ? 50.0 : s.amp;
    return t < 5.0 ? 0.0 : t < 5.0 + s.hramp ? amp * (t - 5.0) / s.hramp : amp;
  }
  if (!strcmp(s.kind, "gust")) {
    if (t < 2.0) return 0.0;
    double u = s.u * (t - 2.0) / s.ramp; if (u > s.u) u = s.u;
    return s.gsign * 0.5 * RHO * u * u;
  }
  return 0.0;
}

static float pressure_at(double h)
{
  const double E = BARO_ISA_EXP, S = BARO_ISA_T0_L * pow(P0 / BARO_ISA_P0, E);
  return (float)(P0 * pow(1.0 - h / S, 1.0 / E));
}

static void accel_at(double t, float a[3])
{
  const char *m = s.imu;
  double x = 0, y = 0, z = G;
  if (!strcmp(m, "still")) { x = 0.002 * G * gauss(); y = 0.002 * G * gauss(); z = G + 0.002 * G * gauss(); }
  else if (!strcmp(m, "handled")) { x = 0.3 * G * gauss(); y = 0.3 * G * gauss(); z = G * (1.0 + 0.4 * sin(6.283 * 1.7 * t)) + 0.1 * G * gauss(); }
  else if (!strcmp(m, "swing")) { x = s.swing * G * sin(6.283 * 0.7 * t); y = 0.5 * s.swing * G * cos(6.283 * 0.7 * t); z = G * (1.0 + 0.3 * s.swing * sin(6.283 * 1.4 * t)); }
  else if (!strcmp(m, "freefall")) { x = 0.03 * G * gauss(); y = 0.03 * G * gauss(); z = 0.05 * G * gauss(); }
  else if (!strcmp(m, "boost")) { x = 0.2 * G * gauss(); y = 0.2 * G * gauss(); z = s.a + G + 0.5 * G * gauss(); }
  else if (!strcmp(m, "coast")) { x = 0.05 * G * gauss(); y = 0.05 * G * gauss(); z = -0.3 * G + 0.05 * G * gauss(); }
  a[0] = (float)x; a[1] = (float)y; a[2] = (float)z;
}

static const char *name(uint8_t v)
{
  return v == COLD_BOOT_RISING ? "RISING" : v == COLD_BOOT_FALLING ? "FALLING"
       : v == COLD_BOOT_GIVE_UP ? "GIVE_UP" : "PENDING";
}

int main(int argc, char **argv)
{
  for (int i = 1; i < argc; ++i) {
    char key[32]; char val[16];
    if (sscanf(argv[i], "%31[^=]=%15s", key, val) != 2) return 2;
#define D(f) if (!strcmp(key, #f)) { s.f = atof(val); continue; }
#define I(f) if (!strcmp(key, #f)) { s.f = atoi(val); continue; }
    if (!strcmp(key, "kind")) { snprintf(s.kind, sizeof s.kind, "%s", val); continue; }
    if (!strcmp(key, "imu")) { snprintf(s.imu, sizeof s.imu, "%s", val); continue; }
    D(v) D(a) D(h0) D(dur) D(swing) D(u) D(ramp) D(weather) D(wrate) D(vacc) D(gpsoff) D(pn) D(gsign) D(gpsh) D(glag) D(vamp) D(amp) D(hramp) D(bper) D(jit)
    I(gps) I(ground) I(recent) I(baro) I(drop)
    if (!strcmp(key, "seed")) { s.seed = (unsigned)atoi(val); continue; }
    return 2;
  }
  rng = s.seed * 2654435761u + 12345u; if (!rng) rng = 1;
  cold_boot_rule c;
  const cold_boot_ref ref = { P0, GROUND_MSL, PAD_LAT, PAD_LON, s.ground != 0, s.ground != 0 };
  const uint32_t boot = 1000u;
  cold_boot_begin(&c, &ref, boot);
  uint8_t verdict = COLD_BOOT_PENDING;
  uint32_t t;
  double next_baro = boot + 300.0;
  unsigned baro_k = 0U;
  for (t = boot; t < boot + 60000u && cold_boot_pending(&c); ++t) {
    const double ts = (t - boot) * 0.001;
    if (t >= boot + 300u && (t - boot) % 10u == 0u && strcmp(s.imu, "none")) {
      float a[3]; accel_at(ts, a); cold_boot_accel(&c, a);
    }
    if (s.gps && t >= boot + 300u && (t - boot) % 1000u == 500u) {
      double h, v; truth(ts > s.glag ? ts - s.glag : 0.0, &h, &v);
      const cold_boot_gps g = { t, (float)(GROUND_MSL + h + s.gpsoff + 0.3 * s.vacc * gauss()),
        (float)(PAD_LAT + s.gpsh / 111320.0), (float)PAD_LON, (float)(-v + 0.2 * gauss()),
        3.0f, (float)s.vacc, 3, 12 };
      cold_boot_gps_fix(&c, &g);
    }
    cold_boot_time(&c, s.recent != 0);
    if (s.baro && t >= boot + 300u && (double)t >= next_baro) {
      /* The barometer's period (ODR), its jitter, and dropped samples. */
      next_baro += s.bper + s.jit * (2.0 * uni() - 1.0);
      ++baro_k;
      if (s.drop > 0 && baro_k % (unsigned)s.drop == 0U) continue;
      double h, v; truth(ts, &h, &v);
      /* The weather moves the pressure, not the vehicle (GPS sees no drift). */
      const float p = (float)(pressure_at(h + s.weather + s.wrate * ts) + extra_pa(ts) + s.pn * gauss());
      verdict = cold_boot_baro(&c, t, p);
      if (verdict != COLD_BOOT_PENDING) break;
    }
    verdict = cold_boot_poll(&c, t);
    if (verdict != COLD_BOOT_PENDING) break;
  }
  printf("verdict=%s t=%.2f why=%u h=%.1f v=%.1f\n", name(verdict), (t - boot) * 0.001,
         (unsigned)c.why, (double)c.h, (double)c.v);
  return 0;
}
