/* Core/Src/cold_boot_rule.c: may a cold boot in the air turn automatic
 * deployment back on? (cold_boot_rule.h) */

#include "cold_boot_rule.h"
#include "baro_reference.h"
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

bool cold_boot_window_close(const cold_boot_fit *f, cold_boot_window *w)
{
  memset(w, 0, sizeof *w);
  w->t_start = f->t0;
  w->t_end = f->last;
  if (f->n < COLD_BOOT_N || (uint32_t)(f->last - f->t0) < COLD_BOOT_SPAN_MS) return false;
  const float *s = f->s, *y = f->sh;
  const float d = det3(s[0], s[1], s[2], s[1], s[2], s[3], s[2], s[3], s[4]);
  if (!(d > 1e-9f) || !finite_f(d)) return false;
  const float c0 = det3(y[0], s[1], s[2], y[1], s[2], s[3], y[2], s[3], s[4]) / d;
  const float c1 = det3(s[0], y[0], s[2], s[1], y[1], s[3], s[2], y[2], s[4]) / d;
  const float c2 = det3(s[0], s[1], y[0], s[1], s[2], y[1], s[2], s[3], y[2]) / d;
  const float te = (float)(uint32_t)(f->last - f->t0) * 0.001f, tm = 0.5f * te;
  w->v = c1 + 2.0f * c2 * tm;
  w->h_start = f->h0 + c0;
  w->h_mid = f->h0 + c0 + tm * (c1 + tm * c2);
  w->h_end = f->h0 + c0 + te * (c1 + te * c2);
  /* Least squares: the residual sum is sum y^2 - c . (sum tau^k y). */
  float sse = f->shh - (c0 * y[0] + c1 * y[1] + c2 * y[2]);
  if (sse < 0.0f) sse = 0.0f;
  w->rms = sqrtf(sse / (float)f->n);
  w->imu = f->na >= COLD_BOOT_IMU_N;
  bool still = f->a_near_g;
  for (unsigned k = 0; k < 3U; ++k)
    if (!(f->amax[k] - f->amin[k] <= COLD_BOOT_IMU_SPREAD)) still = false;
  w->still = w->imu && still;
  w->a_mean = f->na ? f->msum / (float)f->na : 0.0f;
  w->valid = finite_f(w->v) && finite_f(w->h_start) && finite_f(w->h_mid) &&
             finite_f(w->h_end) && finite_f(w->rms) &&
             w->v <= COLD_BOOT_VMAX_MPS && w->v >= -COLD_BOOT_VMAX_MPS &&
             w->h_mid <= COLD_BOOT_HMAX_M && w->h_mid >= -COLD_BOOT_HMAX_M;
  return w->valid;
}

/* cos(x) for |x| <= pi/2 (latitudes), within 1e-3: enough for a 3 km gate,
 * without linking libm's cosf. */
static float cos_lat(float deg)
{
  const float x = deg * 0.017453293f, x2 = x * x;
  return 1.0f - x2 * (0.5f - x2 * (0.041666668f - x2 * 0.0013888889f));
}

static bool gps_good(const cold_boot_ref *r, const cold_boot_gps *g, uint32_t end_ms);
static float pad_distance2(const cold_boot_ref *r, const cold_boot_gps *g);

bool cold_boot_gps_confirms(const cold_boot_ref *r, const cold_boot_gps *g,
                            uint32_t end_ms, float v)
{
  if (!gps_good(r, g, end_ms)) return false;
  if (!(pad_distance2(r, g) <= COLD_BOOT_GPS_PAD_M * COLD_BOOT_GPS_PAD_M)) return false;
  if (!(g->alt_m >= r->gps_ground_m + COLD_BOOT_GPS_ABOVE_M + COLD_BOOT_GPS_VACC_K * g->v_acc))
    return false;
  const float up = -g->vel_d;
  if (!(up - v <= COLD_BOOT_GPS_DV_MPS && v - up <= COLD_BOOT_GPS_DV_MPS)) return false;
  return up >= COLD_BOOT_GPS_MIN_MPS || up <= -COLD_BOOT_GPS_MIN_MPS;
}

/* The fix quality both GPS terms need. */
static bool gps_good(const cold_boot_ref *r, const cold_boot_gps *g, uint32_t end_ms)
{
  if (!r->gps_ground_ok || !r->pad_ok) return false;
  if (g->fix_type < 3U || g->fix_type > 4U || g->num_sv < COLD_BOOT_GPS_SV) return false;
  /* Unknown accuracy (NMEA: -1) never qualifies: such a receiver neither
   * confirms nor vetoes (docs/watchdog.md). */
  if (!(g->v_acc >= 0.0f && g->v_acc <= COLD_BOOT_GPS_VACC_M)) return false;
  if (!(g->h_acc >= 0.0f && g->h_acc <= COLD_BOOT_GPS_HACC_M)) return false;
  if ((uint32_t)(end_ms - g->fix_ms) > COLD_BOOT_GPS_AGE_MS) return false;
  return finite_f(g->alt_m) && finite_f(g->lat) && finite_f(g->lon) && finite_f(g->vel_d) &&
         finite_f(r->gps_ground_m) && finite_f(r->pad_lat) && finite_f(r->pad_lon) &&
         g->lat >= -90.0f && g->lat <= 90.0f;
}

static float pad_distance2(const cold_boot_ref *r, const cold_boot_gps *g)
{
  const float dn = (g->lat - r->pad_lat) * 111320.0f;
  const float de = (g->lon - r->pad_lon) * 111320.0f * cos_lat(r->pad_lat);
  return dn * dn + de * de;
}

bool cold_boot_gps_on_ground(const cold_boot_ref *r, const cold_boot_gps *g, uint32_t end_ms)
{
  if (!gps_good(r, g, end_ms)) return false;
  if (!(pad_distance2(r, g) <= COLD_BOOT_VETO_PAD_M * COLD_BOOT_VETO_PAD_M)) return false;
  if (!(g->alt_m <= r->gps_ground_m + COLD_BOOT_GPS_ABOVE_M + COLD_BOOT_GPS_VACC_K * g->v_acc))
    return false;
  return g->vel_d <= COLD_BOOT_VETO_MPS && g->vel_d >= -COLD_BOOT_VETO_MPS;
}

uint8_t cold_boot_path_q(const cold_boot_window *a, const cold_boot_window *b, uint8_t *why)
{
  *why = COLD_WHY_WINDOW;
  if (!a->valid || !b->valid) return COLD_BOOT_PENDING;
  *why = COLD_WHY_IMU_NONE;
  if (!a->imu || !b->imu) return COLD_BOOT_PENDING;
  *why = COLD_WHY_STILL; /* a still IMU always blocks path Q */
  if (a->still || b->still) return COLD_BOOT_PENDING;
  const bool up = a->v > 0.0f && b->v > 0.0f, down = a->v < 0.0f && b->v < 0.0f;
  *why = COLD_WHY_SIGN;
  if (!up && !down) return COLD_BOOT_PENDING;
  if (up) {
    const float lo = (1.0f - COLD_BOOT_NO_CANOPY_G) * COLD_BOOT_G;
    const float hi = (1.0f + COLD_BOOT_NO_CANOPY_G) * COLD_BOOT_G;
    *why = COLD_WHY_STILL;
    if ((a->a_mean >= lo && a->a_mean <= hi) || (b->a_mean >= lo && b->a_mean <= hi))
      return COLD_BOOT_PENDING;
  }
  const float va = up ? a->v : -a->v, vb = up ? b->v : -b->v;
  *why = COLD_WHY_SLOW;
  if (!(va >= COLD_BOOT_MOVE_MPS && vb >= COLD_BOOT_MOVE_MPS)) return COLD_BOOT_PENDING;
  const bool fast = va >= COLD_BOOT_FAST_MPS && vb >= COLD_BOOT_FAST_MPS;
  *why = COLD_WHY_NO_GPS;
  /* The GPS clause admits 5 m/s: the avionics are powered only on the pad
   * and in flight, and Landed ends the record (msg460), so no car trip. */
  if (!fast && !(a->gps && b->gps)) return COLD_BOOT_PENDING;
  *why = COLD_WHY_NONE;
  return up ? COLD_BOOT_RISING : COLD_BOOT_FALLING;
}

bool cold_boot_path_d(const cold_boot_window w[COLD_BOOT_D_WINDOWS])
{
  float vsum = 0.0f;
  for (unsigned i = 0; i < COLD_BOOT_D_WINDOWS; ++i) {
    if (!w[i].valid || !(w[i].v <= -COLD_BOOT_D_MPS) || !(w[i].rms <= COLD_BOOT_D_RMS_M))
      return false;
    if (i) {
      const float dv = w[i].v - w[i - 1U].v;
      if (!(dv <= COLD_BOOT_D_DV_MPS && dv >= -COLD_BOOT_D_DV_MPS)) return false;
    }
    vsum += w[i].v;
  }
  /* w[0] is the newest: the loss runs from the oldest window's start. */
  const unsigned last = COLD_BOOT_D_WINDOWS - 1U;
  const float loss = w[last].h_start - w[0].h_end;
  const float span = (float)(uint32_t)(w[0].t_end - w[last].t_start) * 0.001f;
  const float expected = -(vsum / (float)COLD_BOOT_D_WINDOWS) * span;
  if (!(loss >= COLD_BOOT_D_LOSS_M)) return false;
  if (!(loss - expected <= COLD_BOOT_D_AGREE * expected &&
        expected - loss <= COLD_BOOT_D_AGREE * expected)) return false;
  return true;
}

void cold_boot_begin(cold_boot_rule *c, const cold_boot_ref *ref, uint32_t now_ms)
{
  memset(c, 0, sizeof *c);
  c->ref = *ref;
  c->start_ms = now_ms;
  c->state = ref->p0_pa > 0.0f && finite_f(ref->p0_pa) ? COLD_BOOT_PENDING : COLD_BOOT_NONE;
}

void cold_boot_cancel(cold_boot_rule *c) { c->state = COLD_BOOT_NONE; }
void cold_boot_time(cold_boot_rule *c, bool recent) { c->recent = recent; }

void cold_boot_accel(cold_boot_rule *c, const float a[3])
{
  if (c->state != COLD_BOOT_PENDING || !c->fit.n) return;
  if (!finite_f(a[0]) || !finite_f(a[1]) || !finite_f(a[2])) return;
  cold_boot_fit *f = &c->fit;
  const float g = COLD_BOOT_G, lo = (1.0f - COLD_BOOT_IMU_G) * g, hi = (1.0f + COLD_BOOT_IMU_G) * g;
  const float m2 = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
  if (!f->na) f->a_near_g = true;
  if (!(m2 >= lo * lo && m2 <= hi * hi)) f->a_near_g = false;
  f->msum += sqrtf(m2);
  for (unsigned k = 0; k < 3U; ++k) {
    if (!f->na || a[k] < f->amin[k]) f->amin[k] = a[k];
    if (!f->na || a[k] > f->amax[k]) f->amax[k] = a[k];
  }
  if (f->na < UINT16_MAX) ++f->na;
}

void cold_boot_gps_fix(cold_boot_rule *c, const cold_boot_gps *g)
{
  if (c->state != COLD_BOOT_PENDING) return;
  c->fix = *g;
  c->has_fix = true;
}

static bool expired(const cold_boot_rule *c, uint32_t t_ms)
{
  return c->baro_seen ? (uint32_t)(t_ms - c->first_baro_ms) >= COLD_BOOT_WINDOW_MS
                      : (uint32_t)(t_ms - c->start_ms) >= COLD_BOOT_NO_BARO_MS;
}

uint8_t cold_boot_poll(cold_boot_rule *c, uint32_t t_ms)
{
  if (c->state != COLD_BOOT_PENDING || !expired(c, t_ms)) return COLD_BOOT_PENDING;
  c->state = COLD_BOOT_GIVE_UP;
  return c->state;
}

/* Close the open window into the history and decide on it. */
static uint8_t close_window(cold_boot_rule *c)
{
  cold_boot_window w;
  const bool valid = cold_boot_window_close(&c->fit, &w);
  if (valid && c->has_fix) w.gps = cold_boot_gps_confirms(&c->ref, &c->fix, w.t_end, w.v);
  if (c->has_fix) w.ground = cold_boot_gps_on_ground(&c->ref, &c->fix, w.t_end);
  memmove(&c->w[1], &c->w[0], sizeof c->w[0] * (COLD_BOOT_HISTORY - 1U));
  c->w[0] = w;
  c->run = valid ? (uint8_t)(c->run < COLD_BOOT_HISTORY ? c->run + 1U : c->run) : 0U;
  c->h = w.h_end;
  c->v = w.v;
  if (c->run < 2U) { c->why = COLD_WHY_WINDOW; return COLD_BOOT_PENDING; }
  uint8_t verdict = cold_boot_path_q(&c->w[0], &c->w[1], &c->why);
  if (verdict == COLD_BOOT_PENDING && c->run >= COLD_BOOT_D_WINDOWS && cold_boot_path_d(c->w))
    verdict = COLD_BOOT_FALLING;
  if (verdict == COLD_BOOT_PENDING) return verdict;
  /* Either path, either way: at least 30 m above the saved pad. A real
   * climb from the pad at >= 15 m/s for two windows is already higher;
   * wind pressing on the port reads lower than the pad. */
  if (!(w.h_end >= COLD_BOOT_MIN_AGL_M)) { c->why = COLD_WHY_LOW; return COLD_BOOT_PENDING; }
  /* GPS puts the vehicle on the ground at the pad: never. */
  if (c->w[0].ground || c->w[1].ground) { c->why = COLD_WHY_GROUND; return COLD_BOOT_PENDING; }
  if (!c->recent) { c->why = COLD_WHY_NO_TIME; return COLD_BOOT_PENDING; }
  c->state = verdict;
  return verdict;
}

static void add_sample(cold_boot_fit *f, uint32_t t_ms, float h)
{
  if (!f->n) { memset(f, 0, sizeof *f); f->t0 = t_ms; f->h0 = h; }
  f->last = t_ms;
  const float tau = (float)(uint32_t)(t_ms - f->t0) * 0.001f, y = h - f->h0;
  float p = 1.0f;
  for (unsigned k = 0; k < 5U; ++k) {
    if (k < 3U) f->sh[k] += p * y;
    f->s[k] += p;
    p *= tau;
  }
  f->shh += y * y;
  ++f->n;
}

uint8_t cold_boot_baro(cold_boot_rule *c, uint32_t t_ms, float pressure_pa)
{
  if (c->state != COLD_BOOT_PENDING) return COLD_BOOT_PENDING;
  if (cold_boot_poll(c, t_ms) == COLD_BOOT_GIVE_UP) return COLD_BOOT_GIVE_UP;
  if (!finite_f(pressure_pa) || !(pressure_pa > 0.0f)) return COLD_BOOT_PENDING;
  const float h = baro_isa_height(pressure_pa, c->ref.p0_pa);
  if (!finite_f(h)) return COLD_BOOT_PENDING;
  if (!c->baro_seen) { c->baro_seen = true; c->first_baro_ms = t_ms; }
  cold_boot_fit *f = &c->fit;
  uint8_t verdict = COLD_BOOT_PENDING;
  if (f->n) {
    const uint32_t since = (uint32_t)(t_ms - f->last);
    if (since == 0U) return COLD_BOOT_PENDING;
    if (since > COLD_BOOT_GAP_MS) {
      /* A gap: the window closes and the next one does not follow it. */
      verdict = close_window(c);
      c->run = 0U;
      f->n = 0U;
    } else if ((uint32_t)(t_ms - f->t0) >= COLD_BOOT_WIN_MS) {
      verdict = close_window(c);
      f->n = 0U;
    }
    if (verdict != COLD_BOOT_PENDING) return verdict;
  }
  add_sample(f, t_ms, h);
  return COLD_BOOT_PENDING;
}
