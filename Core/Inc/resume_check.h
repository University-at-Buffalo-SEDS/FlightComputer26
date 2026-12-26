/* Core/Inc/resume_check.h */

#ifndef FC_RESUME_CHECK_H
#define FC_RESUME_CHECK_H

#include <stdbool.h>
#include <stdint.h>

/* A watchdog resume matches the live sensors (docs/watchdog.md).
 *
 * The retained checkpoint says where the vehicle was (its newest filter
 * altitude h and velocity v, in the launch frame of the restored barometer
 * reference, and its flight state) gap_ms before the boot. Before the
 * resumed flight may deploy anything, the first RESUME_CHECK_N fresh
 * barometer altitudes after the boot (about 1 s at 25 Hz), with the newest
 * accelerometer sample at each, are fitted with a quadratic: live altitude
 * h_l and velocity v_l at the window's middle (v_l is also the mean velocity
 * across the window), T seconds after the checkpoint. The resume is
 * accepted only if all of these hold, with T+ = RESUME_CHECK_T_SCALE * T +
 * RESUME_CHECK_T_PAD_S (the LSI-timed gap is not exact, so T+ only widens):
 *
 *   C1 altitude. Gravity is the only force that pulls the vehicle down
 *      faster than it was going, and nothing falls faster than VMAX: from
 *      Coast on the drag-free speed its saved energy gives at the ground,
 *      sqrt(v^2 + 2g (max(h, 0) + M_H)) (a nose-down fall after a failed
 *      drogue, however fast, stays under it); before Coast, with thrust
 *      possibly left, RESUME_CHECK_VMAX_POWERED_MPS:
 *        h_l >= h + integral over T+ of max(min(v, 0) - g t, -VMAX) - M_H.
 *      From Coast on (no thrust) nothing climbs above its ballistic apogee:
 *        h_l <= h + max(v, 0)^2 / 2g + M_H.
 *   C2 velocity. Likewise
 *        v_l >= max(min(v, 0) - g T+, -VMAX) - M_V,
 *      and from Coast on v_l <= max(v, 0) + M_V.
 *   C3 in the air. A vehicle between Launch and Reefing is never sitting
 *      still, and the accelerometer, which pressure cannot fake, says so
 *      (fewer than RESUME_CHECK_IMU_N accelerometer samples in the window:
 *      RESUME_CHECK_IMU_NONE, no resume in the air without the IMU):
 *      - still: every specific-force magnitude within RESUME_CHECK_IMU_G of
 *        1 g and each axis within RESUME_CHECK_IMU_SPREAD (max - min) over
 *        the window is the bench, the pad or the ground (RESUME_CHECK_IMU_
 *        REST). Boost and apogee read far from 1 g; in coast the drag falls
 *        by a fifth or more within the second; a canopy sways. Before
 *        Apogee (Launch, Ascent, Coast: no canopy yet) a mean magnitude
 *        within RESUME_CHECK_NO_CANOPY_G of 1 g counts as still as well: a
 *        bare vehicle reads that only near its terminal speed, and a
 *        vehicle carried by hand reads it while swaying. Only motion the
 *        barometer shows excuses a still IMU: |v_l| at least
 *        RESUME_CHECK_STEADY_MPS, either way (a drogue with no sway, a bare vehicle near terminal speed).
 *        No gust a ported avionics bay sees moves the pressure altitude
 *        14 m one way in one second.
 *      - at rest: |v_l| below RESUME_CHECK_REST_MPS is only the apogee in the air, in
 *        free fall, so the mean magnitude must be at most
 *        RESUME_CHECK_FREE_FALL_G (RESUME_CHECK_REST).
 *      Armed (maybe not lifted off yet) and Landed/Recovery may sit still.
 *      A real resume under a main that descends slower than
 *      RESUME_CHECK_STEADY_MPS with no sway is refused: nothing is left to
 *      fire then, and the operator's Deploy still works.
 *
 * At a real watchdog gap (the IWDG deadline is 16.4 s, so T is at least
 * about 16 s) C1's floor and C2's lower bound allow a fall of thousands of
 * metres and any descent rate up to VMAX: they mostly refuse a live state
 * far above the saved one, or climbing after Coast. Telling a still bench
 * or pad from a flight is C3's work, which does not weaken with the gap.
 *
 * No fresh window within RESUME_CHECK_TIMEOUT_MS of the first check is a
 * mismatch too: RESUME_CHECK_TIMEOUT with some barometer samples,
 * RESUME_CHECK_NO_BARO with none at all. The check is pure: no sensors, clocks or globals. */

#define RESUME_CHECK_N          25U      /* fresh barometer samples, ~1 s */
#define RESUME_CHECK_SPAN_MS    600U     /* and at least this long a window */
#define RESUME_CHECK_TIMEOUT_MS 3000U
#define RESUME_CHECK_G          9.80665f
#define RESUME_CHECK_M_H        30.0f    /* m: barometer noise, gusts, the fit */
#define RESUME_CHECK_M_V        5.0f     /* m/s */
/* ======================================================================
 * AIRFRAME ENVELOPE: REVISIT BEFORE A HIGHER-PERFORMANCE VEHICLE FLIES.
 * These two limits are set for the current airframe and motor, which
 * cannot reach 9 km. Before these electronics fly on a vehicle that could
 * (Rylan, 2026-12-26: "the current motor cannot but eventually the
 * electronics might"), revisit them or make them a per-airframe config.
 * Too low, a genuine resume of that vehicle is refused (RESUME_CHECK_FIT,
 * or VLOW/LOW) and it gets no automatic pyro.
 * ====================================================================== */
/* Drag-free fall from 9 km, above any apogee this airframe reaches (its
 * simulated apogees are a few km). Not DR_MAX_MPS (150 m/s): a nose-down
 * fall after a failed drogue can be faster, and refusing it would leave the
 * drogue unfired. */
#define RESUME_CHECK_VMAX_POWERED_MPS 420.0f
/* The same ceiling as a height: a saved |h| above it, or a saved |v| above
 * RESUME_CHECK_VMAX_POWERED_MPS, is refused as RESUME_CHECK_FIT. */
#define RESUME_CHECK_HMAX_M 9000.0f
#define RESUME_CHECK_REST_MPS   4.0f
#define RESUME_CHECK_T_SCALE    1.1f
#define RESUME_CHECK_T_PAD_S    0.5f
#define RESUME_CHECK_IMU_N      10U
#define RESUME_CHECK_IMU_G      0.1f     /* of 1 g, on the magnitude */
#define RESUME_CHECK_IMU_SPREAD (0.1f * RESUME_CHECK_G)  /* m/s^2, per axis */
#define RESUME_CHECK_NO_CANOPY_G 0.25f   /* of 1 g, mean magnitude */
#define RESUME_CHECK_STEADY_MPS 15.0f    /* m/s, mean descent over the window */
#define RESUME_CHECK_FREE_FALL_G 0.5f    /* of 1 g, mean magnitude at rest */

/* Flight states, as fcstructs.h numbers them (checked where it is used). */
enum { RESUME_ARMED = 2, RESUME_LAUNCH = 3, RESUME_COAST = 5, RESUME_APOGEE = 6,
       RESUME_REEFING = 8, RESUME_LANDED = 9 };

/* Why a check failed (g_fc_watchdog_resume_check). */
enum { RESUME_CHECK_NONE, RESUME_CHECK_PENDING, RESUME_CHECK_MATCH,
       RESUME_CHECK_LOW, RESUME_CHECK_HIGH, RESUME_CHECK_VLOW,
       RESUME_CHECK_VHIGH, RESUME_CHECK_REST, RESUME_CHECK_TIMEOUT,
       RESUME_CHECK_FIT, RESUME_CHECK_IMU_REST, RESUME_CHECK_IMU_NONE,
       RESUME_CHECK_NO_BARO };

typedef struct {
  float h, v;          /* restored newest filter state (m, m/s) */
  uint8_t phase;       /* restored flight state */
  uint32_t gap_ms;     /* checkpoint to boot, RTC-timed */
  uint32_t boot_ms;    /* now_ms() at the resume boot */
} resume_saved;

typedef struct {
  uint32_t t0, last;   /* first and last sample (ms) */
  float h0;            /* first altitude: the fit is relative to it */
  float s[5], sh[3];   /* sums of tau^k and tau^k * (h - h0), tau in s */
  uint16_t n;
  /* The accelerometer over the window (m/s^2): per-axis extremes, the sum
   * of the magnitudes, and whether every magnitude stayed near 1 g. */
  float amin[3], amax[3], msum;
  uint16_t na;
  bool a_near_g;
} resume_fit;

typedef struct {
  resume_saved saved;
  resume_fit fit;
  uint32_t first_poll_ms;
  uint8_t state;       /* RESUME_CHECK_* */
  bool polled;
} resume_check;

/* The live fit at its window's middle (where v is also the mean velocity
 * across the window); false if it is not determined. */
bool resume_fit_solve(const resume_fit *f, float *h, float *v);
/* The verdict (RESUME_CHECK_MATCH or a reason) for a complete window. */
uint8_t resume_check_verdict(const resume_saved *s, const resume_fit *f);

void resume_check_begin(resume_check *c, const resume_saved *s);
static inline bool resume_check_pending(const resume_check *c)
{
  return c->state == RESUME_CHECK_PENDING;
}
/* A fresh barometer altitude and the latest accelerometer sample (NULL:
 * none). Returns the decision when it is made now: RESUME_CHECK_MATCH or a
 * reason; RESUME_CHECK_PENDING otherwise (also when no check is pending). */
uint8_t resume_check_baro(resume_check *c, uint32_t t_ms, float alt, const float accel[3]);
/* Every filter step: RESUME_CHECK_TIMEOUT once the window is overdue. */
uint8_t resume_check_poll(resume_check *c, uint32_t t_ms);

#endif
