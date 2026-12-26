/* Barometer ground reference tracking and freeze (baro_reference.h). */

#include "baro_reference.h"
#include <math.h>
#include <string.h>

baro_ref_kept baro_ref;

/* Runtime only: a resume restarts the averages and the history. Pressures
 * here are relative to the last zero: at 1e5 Pa a float step is 0.008 Pa,
 * coarser than one 25 Hz tracking increment. */
static struct {
  float a[3];                 /* accelerometer average (m/s^2) */
  float off;                  /* reference - zero (Pa) */
  float fast, slow;           /* pressure averages - zero (Pa) */
  float ring[BARO_REF_RING];  /* past off */
  uint32_t accel_ms, gyro_ms, press_ms, ring_ms;
  uint32_t calm_since;        /* last disturbance */
  uint8_t accel_ok, press_ok, ring_n, ring_i, mode;
  uint8_t zero_gen;           /* counts (re)zeros, for the GPS anchor */
} s;

baro_gps_anchor baro_gps;

static inline float ema_gain(uint32_t dt, uint32_t tau)
{
  return (float)dt / (float)(tau + dt);
}

static inline void disturbed(uint32_t now) { s.calm_since = now; }

/* r^BARO_ISA_EXP - one, one 0 or 1, in place of powf(r, BARO_ISA_EXP)
 * (which linked 2.3 KB of libm). Near r = 1 (the pad) it is
 * expm1(c ln r) + (1 - one), so with one = 1 the result keeps its relative
 * precision where 1 - powf() lost it. Within the pressures baro_agl() sees,
 * |c ln r| < ln(2)/2 and only the polynomials run; outside, exp is range
 * reduced. Special values as powf(): +-0 gives 0, +-inf gives +inf, r < 0
 * gives NaN and NaN passes through. Bit tests: -ffast-math assumes finite
 * floats. */
static float isa_pow(float r, float one)
{
  union { float f; uint32_t u; } v = {r};
  int k = 0;
  if (v.u - 0x00800000u >= 0x7f000000u) { /* not a positive normal */
    if ((v.u << 1) == 0u) return -one;
    if ((v.u << 1) == 0xff000000u) v.u = 0x7f800000u;
    if (v.u >= 0x7f800000u) { /* +inf, NaN or negative */
      if ((v.u & 0x7fffffffu) < 0x7f800000u) v.u = 0x7fc00000u;
      return v.f;
    }
    v.f *= 33554432.0f; /* subnormal: 2^25 */
    k = -25;
  }
  /* r = 2^k f, f in [sqrt(1/2), sqrt(2)) */
  k += (int)(v.u >> 23) - 127;
  uint32_t m = v.u & 0x7fffffu;
  if (m > 0x3504f3u) { m |= 0x3f000000u; ++k; }
  else m |= 0x3f800000u;
  v.u = m;
  const float u = v.f - 1.0f;           /* exact */
  const float s = u / (2.0f + u);       /* ln f = 2 atanh(s), |s| < 0.172 */
  const float z = s * s;
  const float lnf = 2.0f * s + s * z * (0.66666667f + z * (0.4f +
                    z * (0.28571429f + z * 0.22222222f)));
  /* ln 2 = 0x3f317180 + 1.4286068e-6: k * the first is exact */
  const float ln_r = ((float)k * 0.693145751953125f + lnf) + (float)k * 1.4286068e-6f;
  float t = BARO_ISA_EXP * ln_r;
  int j = 0;
  if (!(t >= -0.34657359f && t <= 0.34657359f)) {
    const float jf = t * 1.44269504f;
    j = (int)(jf < 0.0f ? jf - 0.5f : jf + 0.5f);
    t = (t - (float)j * 0.693145751953125f) - (float)j * 1.4286068e-6f;
  }
  /* expm1(t), |t| <= ln(2)/2 (plus rounding): Taylor to t^8 */
  const float em = t + t * t * (0.5f + t * (0.16666667f + t * (0.041666668f +
                   t * (0.0083333338f + t * (0.0013888889f + t * (1.9841270e-4f +
                   t * 2.4801587e-5f))))));
  if (j == 0) return em + (1.0f - one);
  v.f = 1.0f + em;
  v.u += (uint32_t)j << 23;             /* times 2^j, j in [-28, 25]: normal */
  return v.f - one;
}

float baro_agl(float p, float p0)
{
  static float key, scale; /* p0 and T_pad/L for it */
  if (p0 != key) {
    scale = BARO_ISA_T0_L * isa_pow(p0 * (1.0f / BARO_ISA_P0), 0.0f);
    key = p0;
  }
  return scale * -isa_pow(p / p0, 1.0f);
}

float baro_isa_height(float p, float p0)
{
  const float scale = BARO_ISA_T0_L * isa_pow(p0 * (1.0f / BARO_ISA_P0), 0.0f);
  return scale * -isa_pow(p / p0, 1.0f);
}

void baro_ref_reset(float p, uint32_t now)
{
  if (!(baro_ref.boot > 0.0f)) baro_ref.boot = p;
  baro_ref.ref = baro_ref.zero = p;
  baro_ref.frozen = 0.0f;
  s.press_ok = s.ring_n = 0;
  s.mode = BARO_REF_PAUSED;
  ++s.zero_gen;
  disturbed(now);
}

void baro_ref_accel(float x, float y, float z, uint32_t now)
{
  const float a[3] = {x, y, z};
  const uint32_t dt = now - s.accel_ms;
  s.accel_ms = now;
  const float m2 = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
  const float lo = (1.0f - BARO_REF_ACC_MAG_G) * BARO_REF_G;
  const float hi = (1.0f + BARO_REF_ACC_MAG_G) * BARO_REF_G;
  bool calm = m2 >= lo * lo && m2 <= hi * hi;

  if (!s.accel_ok || dt > BARO_REF_IMU_STALE_MS) {
    memcpy(s.a, a, sizeof s.a);
    s.accel_ok = 1;
    calm = false;
  }
  const float k = ema_gain(dt, BARO_REF_ACC_AVG_MS);
  for (unsigned i = 0; i < 3; ++i) {
    const float d = a[i] - s.a[i];
    if (fabsf(d) > BARO_REF_ACC_JITTER_G * BARO_REF_G) calm = false;
    s.a[i] += k * d;
  }
  if (!calm) disturbed(now);
}

void baro_ref_gyro(float x, float y, float z, uint32_t now)
{
  if (now - s.gyro_ms > BARO_REF_IMU_STALE_MS ||
      fabsf(x) > BARO_REF_GYRO_DPS || fabsf(y) > BARO_REF_GYRO_DPS ||
      fabsf(z) > BARO_REF_GYRO_DPS)
  {
    disturbed(now);
  }
  s.gyro_ms = now;
}

static void freeze(void)
{
  /* The entry k back was kept at least (k - 1) ring periods ago. */
  unsigned k = BARO_REF_LOOKBACK_MS / BARO_REF_RING_MS + 1u;
  if (k > s.ring_n) k = s.ring_n;
  if (k) {
    s.off = s.ring[(s.ring_i + BARO_REF_RING - k) % BARO_REF_RING];
    baro_ref.ref = baro_ref.zero + s.off;
  }
  baro_ref.frozen = 1.0f;
}

float baro_ref_update(float p, uint32_t now, bool on_pad)
{
  if (!(baro_ref.ref > 0.0f)) baro_ref_reset(p, now);

  if (!on_pad) {
    if (baro_ref.frozen == 0.0f) freeze();
    s.mode = BARO_REF_FROZEN;
    return baro_ref.ref;
  }
  if (baro_ref.frozen != 0.0f) {
    /* Back before Launch: a new flight. */
    baro_ref.frozen = 0.0f;
    s.press_ok = s.ring_n = 0;
  }

  const float q = p - baro_ref.zero;
  const uint32_t dt = now - s.press_ms;
  s.press_ms = now;
  if (!s.press_ok || dt > BARO_REF_GAP_MS) {
    s.off = baro_ref.ref - baro_ref.zero;
    s.fast = s.slow = q;
    s.press_ok = 1;
    s.ring_n = 0;
    s.ring_ms = now - BARO_REF_RING_MS;
    disturbed(now);
  } else {
    s.fast += ema_gain(dt, BARO_REF_FAST_MS) * (q - s.fast);
    s.slow += ema_gain(dt, BARO_REF_SLOW_MS) * (q - s.slow);
    if (fabsf(s.fast - s.slow) > BARO_REF_STEP_PA) disturbed(now);
  }

  const bool still = s.accel_ok &&
                     now - s.accel_ms <= BARO_REF_IMU_STALE_MS &&
                     now - s.gyro_ms <= BARO_REF_IMU_STALE_MS &&
                     now - s.calm_since >= BARO_REF_QUIET_MS;
  if (still) {
    const float limit = BARO_REF_SLEW_PA_S * 0.001f * (float)dt;
    float step = ema_gain(dt, BARO_REF_TAU_MS) * (s.fast - s.off);
    step = step > limit ? limit : step < -limit ? -limit : step;
    const float off = s.off + step;
    s.off = off < -BARO_REF_MAX_SHIFT_PA ? -BARO_REF_MAX_SHIFT_PA
          : off > BARO_REF_MAX_SHIFT_PA ? BARO_REF_MAX_SHIFT_PA : off;
    baro_ref.ref = baro_ref.zero + s.off;
  }
  s.mode = still ? BARO_REF_TRACKING : BARO_REF_PAUSED;

  if (now - s.ring_ms >= BARO_REF_RING_MS) {
    s.ring_ms = now;
    s.ring[s.ring_i] = s.off;
    s.ring_i = (uint8_t)((s.ring_i + 1u) % BARO_REF_RING);
    if (s.ring_n < BARO_REF_RING) ++s.ring_n;
  }
  return baro_ref.ref;
}

static inline float clampf(float v, float lim)
{
  return v > lim ? lim : v < -lim ? -lim : v;
}

bool baro_ref_gps(float msl, uint32_t now, bool on_pad)
{
  baro_gps_anchor *const a = &baro_gps;
  uint32_t dt = now - a->fix_ms;
  a->fix_ms = now;
  if (!on_pad || baro_ref.frozen != 0.0f || !s.press_ok || !(baro_ref.ref > 0.0f) ||
      now - s.press_ms > BARO_REF_GAP_MS || !isfinite(msl))
    return false;

  if (a->zero_gen != s.zero_gen) { /* (re)zeroed: record it again */
    a->zero_gen = s.zero_gen;
    a->state = BARO_GPS_NONE;
    a->applied = 0.0f;
  }
  const bool gap = dt > BARO_GPS_GAP_MS;
  if (dt > BARO_GPS_DT_MAX_MS) dt = BARO_GPS_DT_MAX_MS;
  /* The GPS altitude of the reference level: the fix less the barometric
   * height of the 1 s pressure average above the reference. */
  const float k = baro_ref.ref * (1.0f / BARO_GPS_H_M); /* Pa per m */
  const float x = msl - (s.off - s.fast) / k;
  const float d = x - a->alt;
  const bool near = fabsf(d) <= BARO_GPS_GATE_M;

  if (a->state == BARO_GPS_LOCKED) {
    if (near) {
      a->ok_ms = now;
      const float g = ema_gain(dt, BARO_GPS_TAU_MS);
      if (s.mode == BARO_REF_TRACKING) {
        a->alt += g * d;
      } else {
        const float step = clampf(g * d * k, BARO_GPS_SLEW_PA_S * 0.001f * (float)dt);
        const float applied = clampf(a->applied + step, BARO_GPS_MAX_PA);
        s.off = clampf(s.off + applied - a->applied, BARO_REF_MAX_SHIFT_PA);
        a->applied = applied;
        baro_ref.ref = baro_ref.zero + s.off;
      }
      return false;
    }
    if (now - a->ok_ms <= BARO_GPS_RELEARN_MS) return false;
    a->state = BARO_GPS_NONE;
  }
  if (a->state == BARO_GPS_NONE || gap || !near) {
    a->state = BARO_GPS_LEARNING;
    a->alt = x;
    a->n = 1;
    a->since_ms = now;
    return false;
  }
  if (a->n < 255u) ++a->n;
  a->alt += d / (float)a->n;
  if (now - a->since_ms < BARO_GPS_LEARN_MS) return false;
  a->state = BARO_GPS_LOCKED;
  a->ok_ms = now;
  return true;
}

uint8_t baro_ref_mode(void)
{
  if (!(baro_ref.ref > 0.0f)) return BARO_REF_NONE;
  /* After a resume the frozen flag is restored before any sample. */
  return baro_ref.frozen != 0.0f ? BARO_REF_FROZEN
       : s.mode == BARO_REF_TRACKING ? BARO_REF_TRACKING : BARO_REF_PAUSED;
}

uint32_t baro_ref_bits(void)
{
  if (!(baro_ref.ref > 0.0f)) return 0u;
  float d = baro_ref.ref - baro_ref.boot;
  d = d > 2047.0f ? 2047.0f : d < -2047.0f ? -2047.0f : d;
  const int32_t drift = (int32_t)(d < 0.0f ? d - 0.5f : d + 0.5f);
  return (((uint32_t)drift & 0xFFFu) << 2) | baro_ref_mode();
}
