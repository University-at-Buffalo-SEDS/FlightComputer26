/* Core/Src/resume_check.c: does a watchdog resume match the live barometer
 * (resume_check.h)? */

#include "resume_check.h"
#include <math.h>
#include <string.h>

/* -ffast-math folds isfinite(): test the exponent bits. */
static bool finite_f(float v)
{
  union { float f; uint32_t u; } c = { .f = v };
  return (c.u & 0x7f800000u) != 0x7f800000u;
}

static float det3(float a, float b, float c, float d, float e, float f,
                  float g, float h, float i)
{
  return a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
}

bool resume_fit_solve(const resume_fit *f, float *h, float *v)
{
  if (f->n < 3U) return false;
  const float *s = f->s, *y = f->sh;
  const float d = det3(s[0], s[1], s[2], s[1], s[2], s[3], s[2], s[3], s[4]);
  if (!(d > 1e-9f) || !finite_f(d)) return false;
  const float c0 = det3(y[0], s[1], s[2], y[1], s[2], s[3], y[2], s[3], s[4]) / d;
  const float c1 = det3(s[0], y[0], s[2], s[1], y[1], s[3], s[2], y[2], s[4]) / d;
  const float c2 = det3(s[0], s[1], y[0], s[1], s[2], y[1], s[2], s[3], y[2]) / d;
  /* At the window's middle, where the fit is surest; v there is also the
   * mean velocity across the window. */
  const float tm = (float)(uint32_t)(f->last - f->t0) * 0.0005f;
  *h = f->h0 + c0 + tm * (c1 + tm * c2);
  *v = c1 + 2.0f * c2 * tm;
  return tm > 0.0f && finite_f(*h) && finite_f(*v);
}

uint8_t resume_check_verdict(const resume_saved *s, const resume_fit *f)
{
  float hl, vl;
  if (!finite_f(s->h) || !finite_f(s->v) || !resume_fit_solve(f, &hl, &vl))
    return RESUME_CHECK_FIT;
  /* A saved state outside the airframe's envelope is not a flight: it would
   * leave C1/C2 without a lower bound (or overflow v^2). */
  if (!(s->v <= RESUME_CHECK_VMAX_POWERED_MPS && s->v >= -RESUME_CHECK_VMAX_POWERED_MPS &&
        s->h <= RESUME_CHECK_HMAX_M && s->h >= -RESUME_CHECK_HMAX_M))
    return RESUME_CHECK_FIT;
  const float g = RESUME_CHECK_G;
  const bool unpowered = s->phase >= RESUME_COAST;
  /* The fastest fall: from Coast on, drag-free from the saved energy down to
   * RESUME_CHECK_M_H below the launch frame; with thrust possibly left, the
   * fall from the airframe's ceiling. */
  const float hmax = (s->h > 0.0f ? s->h : 0.0f) + RESUME_CHECK_M_H;
  const float vmax = unpowered ? sqrtf(s->v * s->v + 2.0f * g * hmax) : RESUME_CHECK_VMAX_POWERED_MPS;
  const uint32_t mid = f->t0 + (uint32_t)(f->last - f->t0) / 2U;
  const float t = (float)(s->gap_ms + (uint32_t)(mid - s->boot_ms)) * 0.001f;
  const float tp = RESUME_CHECK_T_SCALE * t + RESUME_CHECK_T_PAD_S;
  float v0 = s->v < 0.0f ? s->v : 0.0f;
  if (v0 < -vmax) v0 = -vmax;
  /* The most the vehicle can have fallen in tp: gravity from v0 down to vmax. */
  const float tc = (v0 + vmax) / g;
  const float drop = tp <= tc ? v0 * tp - 0.5f * g * tp * tp
                              : v0 * tc - 0.5f * g * tc * tc - vmax * (tp - tc);
  const float up = s->v > 0.0f ? s->v : 0.0f;
  if (hl < s->h + drop - RESUME_CHECK_M_H) return RESUME_CHECK_LOW;
  if (unpowered && hl > s->h + up * up / (2.0f * g) + RESUME_CHECK_M_H) return RESUME_CHECK_HIGH;
  float vmin = v0 - g * tp;
  if (vmin < -vmax) vmin = -vmax;
  if (vl < vmin - RESUME_CHECK_M_V) return RESUME_CHECK_VLOW;
  if (unpowered && vl > up + RESUME_CHECK_M_V) return RESUME_CHECK_VHIGH;
  const bool airborne = s->phase >= RESUME_LAUNCH && s->phase <= RESUME_REEFING;
  if (!airborne) return RESUME_CHECK_MATCH;
  if (f->na < RESUME_CHECK_IMU_N) return RESUME_CHECK_IMU_NONE;
  const float mean = f->msum / (float)f->na;
  bool still = f->a_near_g;
  for (unsigned k = 0; k < 3U; ++k)
    if (!(f->amax[k] - f->amin[k] <= RESUME_CHECK_IMU_SPREAD)) still = false;
  /* Before Apogee no canopy holds the specific force near 1 g. */
  if (s->phase < RESUME_APOGEE && mean >= (1.0f - RESUME_CHECK_NO_CANOPY_G) * g &&
      mean <= (1.0f + RESUME_CHECK_NO_CANOPY_G) * g)
    still = true;
  const bool fast = vl <= -RESUME_CHECK_STEADY_MPS || vl >= RESUME_CHECK_STEADY_MPS;
  if (still && !fast) return RESUME_CHECK_IMU_REST;
  const bool rest = vl < RESUME_CHECK_REST_MPS && vl > -RESUME_CHECK_REST_MPS;
  if (rest && !(mean <= RESUME_CHECK_FREE_FALL_G * g)) return RESUME_CHECK_REST;
  return RESUME_CHECK_MATCH;
}

void resume_check_begin(resume_check *c, const resume_saved *s)
{
  memset(c, 0, sizeof *c);
  c->saved = *s;
  c->state = RESUME_CHECK_PENDING;
}

static void note_accel(resume_fit *f, const float a[3])
{
  const float g = RESUME_CHECK_G, lo = (1.0f - RESUME_CHECK_IMU_G) * g,
              hi = (1.0f + RESUME_CHECK_IMU_G) * g;
  if (!finite_f(a[0]) || !finite_f(a[1]) || !finite_f(a[2])) return;
  const float m2 = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
  if (!f->na) f->a_near_g = true;
  f->msum += sqrtf(m2);
  if (!(m2 >= lo * lo && m2 <= hi * hi)) f->a_near_g = false; /* NaN too */
  for (unsigned k = 0; k < 3U; ++k) {
    if (!f->na || a[k] < f->amin[k]) f->amin[k] = a[k];
    if (!f->na || a[k] > f->amax[k]) f->amax[k] = a[k];
  }
  ++f->na;
}

uint8_t resume_check_baro(resume_check *c, uint32_t t_ms, float alt, const float accel[3])
{
  if (c->state != RESUME_CHECK_PENDING || !finite_f(alt)) return RESUME_CHECK_PENDING;
  resume_fit *f = &c->fit;
  if (!f->n) { f->t0 = t_ms; f->h0 = alt; }
  else if ((uint32_t)(t_ms - f->last) == 0U) return RESUME_CHECK_PENDING;
  if (accel) note_accel(f, accel);
  f->last = t_ms;
  const float tau = (float)(uint32_t)(t_ms - f->t0) * 0.001f, y = alt - f->h0;
  float p = 1.0f;
  for (unsigned k = 0; k < 5U; ++k) {
    if (k < 3U) f->sh[k] += p * y;
    f->s[k] += p;
    p *= tau;
  }
  ++f->n;
  if (f->n < RESUME_CHECK_N || (uint32_t)(t_ms - f->t0) < RESUME_CHECK_SPAN_MS)
    return RESUME_CHECK_PENDING;
  c->state = resume_check_verdict(&c->saved, f);
  return c->state;
}

uint8_t resume_check_poll(resume_check *c, uint32_t t_ms)
{
  if (c->state != RESUME_CHECK_PENDING) return RESUME_CHECK_PENDING;
  if (!c->polled) { c->polled = true; c->first_poll_ms = t_ms; }
  if ((uint32_t)(t_ms - c->first_poll_ms) < RESUME_CHECK_TIMEOUT_MS) return RESUME_CHECK_PENDING;
  c->state = c->fit.n ? RESUME_CHECK_TIMEOUT : RESUME_CHECK_NO_BARO;
  return c->state;
}
