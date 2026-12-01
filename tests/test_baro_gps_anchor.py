"""Barometer ground reference: the GPS anchor on the pad.

Runs the actual Core/Src/baro_reference.c over a host fixture at the FC's
rates (barometer 25 Hz, IMU 100 Hz, GPS_DATA 1 Hz from the RF board) and
checks the live-path wiring in sensor_thread.c.
"""
from pathlib import Path
import subprocess
import tempfile
import unittest

BASE = Path(__file__).resolve().parents[1]

HARNESS = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "baro_reference.h"

static uint32_t now;
static uint32_t rng = 4242u;
static float noise(float amp) /* uniform in [-amp, amp] */
{
  rng = rng * 1664525u + 1013904223u;
  return amp * ((float)(rng >> 8) / 8388608.0f - 1.0f);
}

/* Plant: the vehicle stays at the pad level, MSL 890 m. */
#define PAD_MSL 890.0f
static double pad;           /* true ambient pressure at the vehicle (Pa) */
static double ramp;          /* Pa per second (weather) */
static float height;         /* true height above the pad (m) */
static float gps_bias;       /* GPS altitude error (m) */
static float gps_noise = 3.0f;
static int gps_on = 1, imu_still = 0, on_pad = 1, recorded;
static float spike;          /* one-fix GPS outlier (m), cleared after use */

static float agl(void) { return baro_agl((float)pad - 11.0f * height, baro_ref.ref); }

static void run(uint32_t ms)
{
  for (uint32_t end = now + ms; now < end; ) {
    now += 10u;
    pad += ramp * 0.01;
    /* Still: a quiet IMU. Otherwise wind on the rail (fill, handling). */
    const float j = imu_still ? 0.003f : 0.08f;
    baro_ref_accel(noise(j) * BARO_REF_G, noise(j) * BARO_REF_G, (1.0f + noise(j)) * BARO_REF_G, now);
    baro_ref_gyro(noise(0.2f), noise(0.2f), noise(0.2f), now);
    if (now % 40u == 0u) baro_ref_update((float)pad - 11.0f * height + noise(1.5f), now, on_pad);
    if (gps_on && now % 1000u == 0u) {
      recorded += baro_ref_gps(PAD_MSL + height + gps_bias + spike + noise(gps_noise), now, on_pad);
      spike = 0.0f;
    }
  }
}

static void fresh(void)
{
  memset(&baro_ref, 0, sizeof baro_ref);
  pad = 91000.0; ramp = 0; height = 0; gps_bias = 0; gps_noise = 3.0f; gps_on = 1;
  imu_still = 0; on_pad = 1; recorded = 0; spike = 0;
  baro_ref_reset((float)pad, now);
  run(2000u);
}

int main(void)
{
  setvbuf(stdout, NULL, _IONBF, 0);
  now = 1000u;

  /* 1. The anchor is the GPS altitude at 0 AGL (890 m, not 0), learnt once
   *    BARO_GPS_LEARN_MS of fixes agree; nothing is corrected before. */
  fresh();
  assert(baro_gps.state == BARO_GPS_LEARNING && recorded == 0);
  const float ref0 = baro_ref.ref;
  run(BARO_GPS_LEARN_MS - 3000u);
  assert(baro_gps.state == BARO_GPS_LEARNING && baro_ref.ref == ref0);
  run(5000u);
  printf("anchor: %.2f m MSL\n", baro_gps.alt);
  assert(baro_gps.state == BARO_GPS_LOCKED && recorded == 1);
  assert(fabsf(baro_gps.alt - PAD_MSL) < 1.5f);

  /* 2. Weather drift (-3 hPa/h for 2 h) while never still: GPS keeps AGL near
   *    0; without GPS (the stillness tracker paused) it reads tens of metres. */
  ramp = -300.0 / 3600.0;
  float worst = 0.0f;
  for (int minute = 0; minute < 120; ++minute) {
    run(60000u);
    if (minute >= 10 && fabsf(agl()) > worst) worst = fabsf(agl());
  }
  printf("drift with GPS: worst |AGL| %.2f m, correction %.1f Pa\n", worst, baro_gps.applied);
  assert(worst < 3.5f && baro_ref_mode() == BARO_REF_PAUSED);
  fresh();
  gps_on = 0;
  ramp = -300.0 / 3600.0;
  run(7200000u);
  printf("drift without GPS: AGL %.1f m\n", agl());
  assert(agl() > 40.0f && baro_ref.ref == baro_ref.zero && baro_gps.state == BARO_GPS_LEARNING);

  /* 3. GPS noise alone (+-6 m) over an hour: the reference barely moves. */
  fresh();
  gps_noise = 6.0f;
  run(90000u);
  assert(baro_gps.state == BARO_GPS_LOCKED);
  float lo = 1e9f, hi = -1e9f;
  for (int minute = 0; minute < 60; ++minute) {
    run(60000u);
    lo = fminf(lo, agl()); hi = fmaxf(hi, agl());
  }
  /* The anchor's learning error (about 0.5 m here) is the only bias. */
  printf("noise: AGL within [%.2f, %.2f] m\n", lo, hi);
  assert(lo > -1.5f && hi < 1.5f && hi - lo < 1.0f);

  /* 4. A single 80 m outlier is ignored; a GPS jump of 30 m is ignored, then
   *    after BARO_GPS_RELEARN_MS the anchor is relearnt from the held
   *    reference: the barometric altitude never follows the jump. */
  fresh();
  run(90000u);
  float before = baro_ref.ref;
  spike = 80.0f;
  run(1000u);
  assert(fabsf(baro_ref.ref - before) < 0.2f);
  gps_bias = 30.0f;
  run(BARO_GPS_RELEARN_MS - 2000u);
  assert(baro_gps.state == BARO_GPS_LOCKED && fabsf(baro_ref.ref - before) < 0.5f);
  run(4000u);
  assert(baro_gps.state == BARO_GPS_LEARNING);
  run(BARO_GPS_LEARN_MS + 5000u);
  printf("jump: anchor %.2f m, reference moved %.3f Pa\n", baro_gps.alt, baro_ref.ref - before);
  assert(baro_gps.state == BARO_GPS_LOCKED && fabsf(baro_gps.alt - PAD_MSL - 30.0f) < 1.5f);
  assert(fabsf(baro_ref.ref - before) < 1.0f && fabsf(agl()) < 0.2f);
  /*    Learning restarts on a jump too. */
  fresh();
  run(30000u);
  spike = 40.0f;
  run(1000u);
  run(BARO_GPS_LEARN_MS - 5000u);
  assert(baro_gps.state == BARO_GPS_LEARNING);
  run(10000u);
  assert(baro_gps.state == BARO_GPS_LOCKED);

  /* 5. GPS lost: the reference is held (drift is not corrected), and when
   *    the fix returns the drift inside the gate is taken out again. */
  fresh();
  run(90000u);
  before = baro_ref.ref;
  gps_on = 0;
  ramp = -300.0 / 3600.0;
  run(600000u);
  assert(baro_ref.ref == before);
  ramp = 0.0;
  const float lost = agl();
  gps_on = 1;
  run(1800000u);
  printf("GPS loss: AGL %.2f m at return, %.2f m 30 min later\n", lost, agl());
  assert(lost > 1.5f && fabsf(agl()) < 0.5f);

  /* 6. Rate and total bounds: a GPS 11 m off (inside the gate) moves the
   *    reference at most BARO_GPS_SLEW_PA_S; a long front stops at
   *    BARO_GPS_MAX_PA of correction. */
  fresh();
  gps_noise = 0.0f;
  run(90000u);
  gps_bias = 11.0f;
  for (int i = 0; i < 120; ++i) {
    before = baro_ref.ref;
    run(1000u);
    assert(fabsf(baro_ref.ref - before) <= BARO_GPS_SLEW_PA_S + 0.01f);
  }
  fresh();
  run(90000u);
  ramp = -600.0 / 3600.0;
  run(4u * 3600000u);
  printf("bound: correction %.1f Pa, AGL %.1f m\n", baro_gps.applied, agl());
  assert(baro_gps.applied >= -BARO_GPS_MAX_PA && baro_gps.applied < -0.99f * BARO_GPS_MAX_PA);
  assert(fabsf(baro_ref.ref - baro_ref.zero - baro_gps.applied) < 0.5f);

  /* 7. Still on the pad the stillness tracker owns the reference and the
   *    anchor follows it (a vehicle zeroed below the rail and then raised
   *    2 m: the rail is 0 AGL, and so is its GPS altitude). */
  fresh();
  imu_still = 1;
  run(90000u);
  imu_still = 0;
  height = 2.0f;
  run(20000u);
  imu_still = 1;
  run(BARO_GPS_TAU_MS * 4u);
  printf("raised: AGL %.2f m, anchor %.2f m\n", agl(), baro_gps.alt);
  assert(baro_ref_mode() == BARO_REF_TRACKING && fabsf(agl()) < 0.2f);
  assert(fabsf(baro_gps.alt - PAD_MSL - 2.0f) < 1.0f);
  /*    And moving the vehicle with the tracker paused: GPS and barometer
   *    agree, so nothing is corrected. */
  imu_still = 0;
  before = baro_ref.ref;
  height = 7.0f;
  run(600000u);
  assert(fabsf(baro_ref.ref - before) < 3.0f && fabsf(agl() - 5.0f) < 0.5f);

  /* 8. Launch freezes it: no fix is used from Launch on. */
  fresh();
  run(90000u);
  ramp = -300.0 / 3600.0;
  run(600000u);
  on_pad = 0;
  run(40u);
  const float frozen = baro_ref.ref;
  const baro_gps_anchor held = baro_gps;
  gps_bias = 8.0f;
  run(600000u);
  assert(baro_ref_mode() == BARO_REF_FROZEN && baro_ref.ref == frozen);
  assert(baro_gps.alt == held.alt && baro_gps.applied == held.applied && baro_gps.state == held.state);
  /*    Even with the baro frozen by an earlier sample and on_pad still true
   *    at the GPS call (the caller's view lagging): the frozen flag holds. */
  assert(baro_ref.frozen == 1.0f && !baro_ref_gps(PAD_MSL, now, 1) && baro_ref.ref == frozen);

  /* 9. A re-zero re-records the anchor (learnt again from the new zero). */
  fresh();
  run(90000u);
  assert(recorded == 1);
  gps_bias = 4.0f;
  baro_ref_reset((float)pad, now);
  run(2000u);
  assert(baro_gps.state == BARO_GPS_LEARNING && baro_gps.applied == 0.0f);
  run(BARO_GPS_LEARN_MS + 2000u);
  assert(baro_gps.state == BARO_GPS_LOCKED && recorded == 2);
  assert(fabsf(baro_gps.alt - PAD_MSL - 4.0f) < 1.5f);
  /*    No fix without a pressure sample, a bad altitude, or before a zero. */
  memset(&baro_ref, 0, sizeof baro_ref);
  memset(&baro_gps, 0, sizeof baro_gps);
  assert(!baro_ref_gps(PAD_MSL, now, 1) && baro_gps.state == BARO_GPS_NONE);
  baro_ref_reset(91000.0f, now);
  assert(!baro_ref_gps(PAD_MSL, now, 1) && baro_gps.state == BARO_GPS_NONE);
  baro_ref_update(91000.0f, now, 1);
  assert(!baro_ref_gps(NAN, now, 1) && baro_gps.state == BARO_GPS_NONE);
  return 0;
}
'''


class BaroGpsAnchorTests(unittest.TestCase):
    def test_gps_anchor(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            (out / 'h.c').write_text(HARNESS)
            exe = out / 'probe'
            subprocess.run(['cc', '-std=gnu11', '-O1', '-Wall', '-Wextra', '-Werror',
                            '-fsanitize=address,undefined', '-I', str(BASE / 'Core/Inc'),
                            str(out / 'h.c'), str(BASE / 'Core/Src/baro_reference.c'),
                            '-o', str(exe), '-lm'], check=True)
            result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=300)
            print(result.stdout)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_fed_from_pad_gps_fixes_only(self):
        source = (BASE / 'Core/Src/sensor_thread.c').read_text()
        body = source[source.index('watch_for_gps_packets(fu32 conf'):]
        body = body[:body.index('\n}\n')]
        # Fresh fixes only, MSL altitude, and never from Launch (or a Launch
        # request) on.
        self.assertIn('baro_ref_gps(meas.gps.sea, now_ms(),', body)
        self.assertIn("current() < Launch && !(conf & option(Launch_Requested))", body)
        self.assertLess(body.index('fetch_gps_data(&meas.gps)'), body.index('baro_ref_gps('))
        # In flight the GPS reaches only the descent filter, not the anchor.
        flight = source[source.index('static inline void descent_publish'):]
        flight = flight[:flight.index('\n}\n')]
        self.assertNotIn('baro_ref_gps', flight)


if __name__ == '__main__':
    unittest.main()
