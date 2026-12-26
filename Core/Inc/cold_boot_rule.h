/*
 * May a cold boot in the air turn automatic deployment back on?
 * (docs/watchdog.md "Cold boot in the air"; Rylan's rule, 2026-12-26.)
 *
 * Pure C (no HAL), so the host tests run the same code. The FC feeds it
 * live barometer pressure, accelerometer samples and GPS fixes for at most
 * COLD_BOOT_WINDOW_MS after its first barometer sample, and tells it whether
 * the saved launch record is recent (cold_ref.h). Heights are barometric,
 * above the pad pressure saved at the station's Launch.
 *
 * The samples are cut into back-to-back windows of COLD_BOOT_WIN_MS, each
 * fitted with a quadratic (as resume_check.h) for its middle velocity v and
 * its height. A window counts only with COLD_BOOT_N fresh barometer samples
 * over at least COLD_BOOT_SPAN_MS, inside the airframe's envelope
 * (resume_check.h: |v| <= 420 m/s, |h| <= 9 km), and only right after the
 * previous one (no barometer gap over COLD_BOOT_GAP_MS).
 *
 * Path Q (two windows, Rylan's Q1): in both windows
 *   - the IMU is present (COLD_BOOT_IMU_N samples) and not still (still:
 *     every magnitude within 0.1 g of 1 g and every axis spread <= 0.1 g,
 *     resume_check.h); a still or missing IMU always blocks Q;
 *   - v has the same sign and |v| >= COLD_BOOT_MOVE_MPS (5 m/s);
 *   and either |v| >= COLD_BOOT_FAST_MPS (15 m/s) in both, or GPS confirms
 *   the height in both (COLD_BOOT_GPS_*): a 3D fix with >= 6 satellites,
 *   0 <= vAcc <= 8 m, 0 <= hAcc <= 10 m, at most 1.5 s old at the window's
 *   end, within 3 km of the saved pad, at least 20 m + 3 vAcc above the
 *   saved GPS ground altitude, its vertical speed within 3 m/s of v and at
 *   least 3 m/s. No saved GPS ground: no GPS clause (no compiled site).
 *   Operating assumption (Rylan, msg460): the avionics are powered only
 *   on the pad and in flight, never in a car, and the record is ENDED at
 *   Landed, so the 5 m/s GPS clause never sees road travel.
 *   Rising or falling, by the sign. Rising, a mean magnitude within 0.25 g
 *   of 1 g also counts as still (resume_check.h's rule before Apogee): no
 *   canopy holds a climbing vehicle's specific force near 1 g (thrust reads
 *   well above, coast drag below once it slows), while a rocket handled on
 *   the pad in a gust that sucks on its port does read about 1 g.
 *
 * Path D (three windows, msg453/msg457: a steady descent under a canopy,
 * decided after about 3.3 s of it so a boot near the main's height does not
 * fall far past it; the accelerometer reads about 1 g there as at rest, so
 * the IMU is not consulted):
 *   - every window falls at v <= -15 m/s and fits smoothly (RMS residual
 *     <= COLD_BOOT_D_RMS_M: a pressure step inside a window does not);
 *   - neighbouring windows differ by <= COLD_BOOT_D_DV_MPS;
 *   - the height lost from the first window's start to the last window's
 *     end (from the fits) is >= COLD_BOOT_D_LOSS_M and within 25 % of
 *     -mean(v) times the three windows' length (45 m: 15 m/s for 3 s);
 *   Margins against door slams, HVAC, wind on the pad, stairs, lifts and
 *   cars: docs/watchdog.md. Falling only.
 *
 * GPS veto (msg453): a good fix (the GPS clause's quality) at either of the
 * two newest windows' ends that puts the vehicle at the saved ground level
 * (at most 20 m + 3 vAcc above it), within COLD_BOOT_VETO_PAD_M of the
 * saved pad and with a vertical speed of at most COLD_BOOT_VETO_MPS blocks
 * every enable. It only removes enables and never needs GPS. In the air the
 * speed term keeps it off: a fix lagging in boost still reports the climb
 * (Doppler velocity), and near apogee, the only slow phase, the vehicle is
 * hundreds of metres above the ground, far beyond multipath errors.
 *
 * Either path decides only with the newest window's end at least
 * COLD_BOOT_MIN_AGL_M above the saved pad (a climb from the pad at 15 m/s
 * for two windows is already higher; wind pressing on a pad port reads
 * lower than the pad) and only while the record is recent (cold_boot_time());
 * with neither passing by COLD_BOOT_WINDOW_MS after the first barometer
 * sample (or COLD_BOOT_NO_BARO_MS after the start without one) the check
 * gives up for this power-up. GPS alone never passes: both paths need the
 * barometer. It never ignites anything.
 */
#ifndef COLD_BOOT_RULE_H
#define COLD_BOOT_RULE_H

#include <stdbool.h>
#include <stdint.h>

#define COLD_BOOT_WIN_MS       1000U
#define COLD_BOOT_N            20U     /* of 25 at 25 Hz: ODR to 20 % slow or 5 drops */
#define COLD_BOOT_SPAN_MS      600U
#define COLD_BOOT_GAP_MS       250U
#define COLD_BOOT_WINDOW_MS    30000U  /* after the first barometer sample */
#define COLD_BOOT_NO_BARO_MS   35000U  /* after the start, with no sample */
#define COLD_BOOT_G            9.80665f
#define COLD_BOOT_IMU_N        10U
#define COLD_BOOT_IMU_G        0.1f    /* of 1 g, on the magnitude */
#define COLD_BOOT_IMU_SPREAD   (0.1f * COLD_BOOT_G) /* m/s^2, per axis */
#define COLD_BOOT_NO_CANOPY_G  0.25f   /* of 1 g, mean magnitude, rising */
#define COLD_BOOT_MOVE_MPS     5.0f
#define COLD_BOOT_FAST_MPS     15.0f
#define COLD_BOOT_VMAX_MPS     420.0f  /* = RESUME_CHECK_VMAX_POWERED_MPS */
#define COLD_BOOT_HMAX_M       9000.0f /* = RESUME_CHECK_HMAX_M */
#define COLD_BOOT_GPS_SV       6U
#define COLD_BOOT_GPS_VACC_M   8.0f
#define COLD_BOOT_GPS_HACC_M   10.0f
#define COLD_BOOT_GPS_AGE_MS   1500U
#define COLD_BOOT_GPS_PAD_M    3000.0f
#define COLD_BOOT_GPS_ABOVE_M  20.0f
#define COLD_BOOT_GPS_VACC_K   3.0f
#define COLD_BOOT_GPS_DV_MPS   3.0f
#define COLD_BOOT_GPS_MIN_MPS  3.0f
#define COLD_BOOT_VETO_PAD_M   200.0f  /* GPS veto: this near the saved pad */
#define COLD_BOOT_VETO_MPS     3.0f    /* and its vertical speed at most this */
#ifndef COLD_BOOT_D_WINDOWS            /* the host sweep may override these */
#define COLD_BOOT_D_WINDOWS    3U
#endif
#define COLD_BOOT_D_MPS        15.0f
#ifndef COLD_BOOT_D_RMS_M
#define COLD_BOOT_D_RMS_M      2.5f
#endif
#ifndef COLD_BOOT_D_DV_MPS
#define COLD_BOOT_D_DV_MPS     6.0f
#endif
#ifndef COLD_BOOT_D_LOSS_M
#define COLD_BOOT_D_LOSS_M     45.0f   /* 15 m/s for the 3 windows */
#endif
#define COLD_BOOT_D_AGREE      0.25f
#define COLD_BOOT_MIN_AGL_M    30.0f   /* either path: above the saved pad */
#define COLD_BOOT_HISTORY      (COLD_BOOT_D_WINDOWS > 2U ? COLD_BOOT_D_WINDOWS : 2U)

enum { COLD_BOOT_NONE, COLD_BOOT_PENDING, COLD_BOOT_RISING, COLD_BOOT_FALLING,
       COLD_BOOT_GIVE_UP };

/* Why the newest window pair did not pass path Q (diagnostics only). */
enum { COLD_WHY_NONE, COLD_WHY_WINDOW, COLD_WHY_IMU_NONE, COLD_WHY_STILL,
       COLD_WHY_SIGN, COLD_WHY_SLOW, COLD_WHY_NO_GPS, COLD_WHY_NO_TIME,
       COLD_WHY_LOW, COLD_WHY_GROUND };

/* What the launch record saved (cold_ref.h). */
typedef struct {
  float p0_pa;            /* pad pressure; must be > 0 */
  float gps_ground_m;     /* GPS altitude of the pad, MSL */
  float pad_lat, pad_lon; /* degrees */
  bool gps_ground_ok, pad_ok;
} cold_boot_ref;

typedef struct {
  uint32_t fix_ms;        /* FC clock of the fix */
  float alt_m, lat, lon;  /* MSL, degrees */
  float vel_d;            /* m/s, down positive */
  float h_acc, v_acc;     /* m; < 0 unknown */
  uint8_t fix_type, num_sv;
} cold_boot_gps;

typedef struct {
  uint32_t t0, last;      /* first and last barometer sample (ms) */
  float h0;               /* the fit is relative to the first height */
  float s[5], sh[3], shh; /* sums of tau^k, tau^k (h - h0), (h - h0)^2 */
  uint16_t n, na;         /* barometer, accelerometer samples */
  float amin[3], amax[3], msum; /* msum: sum of |a| */
  bool a_near_g;
} cold_boot_fit;

typedef struct {
  uint32_t t_start, t_end;
  float v, h_mid, h_start, h_end, rms;
  float a_mean;           /* mean |a|, m/s^2 */
  bool valid, imu, still, gps, ground;
} cold_boot_window;

typedef struct {
  cold_boot_ref ref;
  cold_boot_fit fit;
  cold_boot_gps fix;
  cold_boot_window w[COLD_BOOT_HISTORY]; /* w[0] newest */
  uint32_t start_ms, first_baro_ms;
  uint8_t state, why, run; /* run: consecutive windows in w[] */
  bool baro_seen, has_fix, recent;
  float h, v;             /* newest window's height and velocity */
} cold_boot_rule;

/* Start the check for a record with a pad pressure (p0_pa > 0). */
void cold_boot_begin(cold_boot_rule *c, const cold_boot_ref *ref, uint32_t now_ms);
static inline bool cold_boot_pending(const cold_boot_rule *c)
{
  return c->state == COLD_BOOT_PENDING;
}
/* Whether the record is recent right now (network time, cold_ref.h). */
void cold_boot_time(cold_boot_rule *c, bool recent);
void cold_boot_accel(cold_boot_rule *c, const float a[3]);
void cold_boot_gps_fix(cold_boot_rule *c, const cold_boot_gps *g);
/* A fresh pressure sample (Pa). Returns the verdict once decided (RISING,
 * FALLING or GIVE_UP), COLD_BOOT_PENDING otherwise. */
uint8_t cold_boot_baro(cold_boot_rule *c, uint32_t t_ms, float pressure_pa);
/* The deadline; returns GIVE_UP once, PENDING otherwise. */
uint8_t cold_boot_poll(cold_boot_rule *c, uint32_t t_ms);
/* End the check without a verdict (Postinit, Launch, a state change). */
void cold_boot_cancel(cold_boot_rule *c);

/* Exposed for the tests. */
bool cold_boot_window_close(const cold_boot_fit *f, cold_boot_window *w);
bool cold_boot_gps_confirms(const cold_boot_ref *r, const cold_boot_gps *g,
                            uint32_t end_ms, float v);
bool cold_boot_gps_on_ground(const cold_boot_ref *r, const cold_boot_gps *g, uint32_t end_ms);
/* a newest, b the one before: RISING, FALLING, or PENDING with *why. */
uint8_t cold_boot_path_q(const cold_boot_window *a, const cold_boot_window *b, uint8_t *why);
bool cold_boot_path_d(const cold_boot_window w[COLD_BOOT_D_WINDOWS]);

#endif
