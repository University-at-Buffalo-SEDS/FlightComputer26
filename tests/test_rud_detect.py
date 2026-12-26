"""Break-up (RUD) abort detector, rud_detect.c, on the host.

Pins the trigger rule: the IMU (tumble or lateral load) on at least
RUD_MOTION_MIN and the barometer (implausible altitude rate) on at least
RUD_PRESSURE_MIN of the last RUD_WINDOW steps, both at once, while armed;
never one sensor alone, never a transient, fires once, and disarming forgets
every run. The sweep over flight data is tools/rud_sweep.py."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

HARNESS = r'''
#include <assert.h>
#include <math.h>
#include "rud_detect.h"
static rud_state s; static unsigned t; static float alt;
/* One 40 ms step; motion: tumbling IMU; jump: barometer moves 30 m (750 m/s). */
static bool step(bool armed, bool motion, bool jump, float lateral)
{
  t += 40; alt += jump ? ((t / 40) % 2 ? 30.0f : -30.0f) : 1.0f;
  rud_input in = { .t_ms = t, .armed = armed, .gyro = { motion ? 400.0f : 10.0f, 0, 50 },
                   .accel = { lateral, 0, 9.8f }, .baro_alt = alt };
  return rud_step(&s, &in);
}
static unsigned run(unsigned n, bool motion, bool jump) { unsigned fired = 0; for (unsigned i = 0; i < n; ++i) fired += step(true, motion, jump, 0); return fired; }
int main(void)
{
  /* Thresholds as documented. */
  assert(RUD_TUMBLE_DPS == 360.0f && RUD_LATERAL_MPS2 == 49.0f && RUD_PRESSURE_RATE_MPS == 450.0f);
  assert(RUD_WINDOW == 25U && RUD_MOTION_MIN == 22U && RUD_PRESSURE_MIN == 12U);
  /* One sensor alone never fires, however long. */
  rud_reset(&s); assert(run(200, true, false) == 0);
  rud_reset(&s); assert(run(200, false, true) == 0);
  /* Both for less than the window: no; held: once, on the step it holds. */
  rud_reset(&s); assert(run(RUD_MOTION_MIN - 1, true, true) == 0);
  rud_reset(&s); { unsigned i = 0; while (!step(true, true, true, 0)) ++i; assert(i + 1 == RUD_WINDOW); }
  assert(run(100, true, true) == 0); /* fires once */
  /* Lateral load counts as IMU motion. */
  rud_reset(&s); { unsigned n = 0; for (unsigned i = 0; i < RUD_WINDOW; ++i) n += step(true, false, true, 60.0f); assert(n == 1); }
  /* Transients interleaved below the vote counts never fire. */
  rud_reset(&s); { unsigned n = 0; for (unsigned i = 0; i < 400; ++i) n += step(true, i % 25 < 21, i % 25 < 24, 0); assert(n == 0); }
  rud_reset(&s); { unsigned n = 0; for (unsigned i = 0; i < 400; ++i) n += step(true, true, i % 25 < 11, 0); assert(n == 0); }
  /* Disarmed: nothing counts, and arming starts from scratch. */
  rud_reset(&s); for (unsigned i = 0; i < 100; ++i) assert(!step(false, true, true, 0));
  for (unsigned i = 0; i < RUD_WINDOW - 1; ++i) assert(!step(true, true, true, 0));
  assert(!step(false, true, true, 0));
  for (unsigned i = 0; i < RUD_WINDOW - 1; ++i) assert(!step(true, true, true, 0));
  assert(step(true, true, true, 0));
  /* Fired stays fired across disarming. */
  assert(!step(false, true, true, 0)); assert(run(100, true, true) == 0);
  /* Non-finite readings never vote. */
  rud_reset(&s); { unsigned n = 0; for (unsigned i = 0; i < 100; ++i) {
      t += 40; rud_input in = { .t_ms = t, .armed = true, .gyro = { NAN, NAN, 0 }, .accel = { INFINITY, 0, 0 }, .baro_alt = NAN };
      n += rud_step(&s, &in); } assert(n == 0); }
  return 0;
}
'''


# The estimator's own watch_for_breakup, cut from estimator_thread.c and run
# against the real detector. Only message() and the stop are defined, so any
# other call a trip makes fails to link: a trip sends one notice and nothing
# else.
NOTICE_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "rud_detect.h"
typedef uint32_t fu32;
typedef enum { Startup, Armed, Launch, Ascent, Coast, Apogee, Descent } state;
enum { Using_Ascent_KF = 1U << 3 };
#define option(x) (x)
#define id "EV "
static struct { struct { float x, y, z; } gyro, accl; struct { float alt; } baro; } meas;
static uint32_t t;
static uint32_t now_ms(void) { return t; }
static rud_state rud;
static volatile uint32_t g_fc_rud_aborts;
static char trace[64]; static unsigned n_trace, messages, stops;
static void fc_recovery_request_eval_stop(void) { ++stops; trace[n_trace++] = 'S'; }
static void message(const char *msg, bool critical)
{
  ++messages; trace[n_trace++] = 'M';
  assert(critical);
  assert(!strcmp(msg, "EV RUD: break-up detected; automatic deployment stopped"));
  assert(!strcmp(msg + 3, RUD_NOTICE));
  assert(g_fc_rud_aborts == stops);
}
@WATCH@
static void steps(unsigned n, state s)
{
  for (unsigned i = 0; i < n; ++i) {
    t += 40;
    meas.gyro.x = 400.0f; meas.gyro.z = 50.0f; meas.accl.z = 9.8f;
    meas.baro.alt += (t / 40) % 2 ? 30.0f : -30.0f;
    watch_for_breakup(Using_Ascent_KF, s);
  }
}
int main(void)
{
  steps(200, Armed);                   /* not armed before Launch */
  assert(n_trace == 0);
  steps(RUD_WINDOW - 1, Ascent);
  assert(n_trace == 0);
  steps(1, Ascent);                    /* the trip: stop, then one notice */
  assert(!strcmp(trace, "SM") && g_fc_rud_aborts == 1);
  steps(500, Coast);                   /* still breaking up: nothing more */
  steps(100, Descent);                 /* disarmed */
  steps(500, Ascent);                  /* armed again, same flight */
  assert(!strcmp(trace, "SM") && messages == 1 && stops == 1);
  rud_reset(&rud);                     /* the reset to Startup: a new flight */
  steps(RUD_WINDOW, Launch);
  assert(!strcmp(trace, "SMSM") && messages == 2);
  return 0;
}
"""


class RudDetect(unittest.TestCase):
    def test_trigger_rule(self):
        with tempfile.TemporaryDirectory() as tmp:
            src, exe = Path(tmp) / 'r.c', Path(tmp) / 'r'
            src.write_text(HARNESS)
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                            f'-I{ROOT / "Core/Inc"}', str(src), str(ROOT / 'Core/Src/rud_detect.c'), '-o', str(exe), '-lm'],
                           check=True)
            subprocess.run([str(exe)], check=True)

    def test_a_trip_stops_first_then_sends_one_notice(self):
        evaluation = (ROOT / 'Core/Src/estimator_thread.c').read_text()
        watch = evaluation[evaluation.index('static inline void watch_for_breakup('):]
        watch = watch[:watch.index('\n}\n') + 3]
        with tempfile.TemporaryDirectory() as tmp:
            src, exe = Path(tmp) / 'n.c', Path(tmp) / 'n'
            src.write_text(NOTICE_HARNESS.replace('@WATCH@', watch))
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                            f'-I{ROOT / "Core/Inc"}', str(src), str(ROOT / 'Core/Src/rud_detect.c'), '-o', str(exe), '-lm'],
                           check=True)
            subprocess.run([str(exe)], check=True)

    def test_wired_into_the_estimator(self):
        evaluation = (ROOT / 'Core/Src/estimator_thread.c').read_text()
        watch = evaluation[evaluation.index('static inline void watch_for_breakup('):]
        watch = watch[:watch.index('\n}\n')]
        self.assertIn('.armed = curr >= Launch && curr <= Coast && (conf & option(Using_Ascent_KF))', watch)
        self.assertIn('fc_recovery_request_eval_stop();', watch)
        body = evaluation[evaluation.index('void evaluate_rocket_state('):]
        self.assertLess(body.index('watch_for_breakup(conf, curr);'), body.index('switch (curr)'))
        self.assertIn('Core/Src/rud_detect.c', (ROOT / 'CMakeLists.txt').read_text())


if __name__ == '__main__':
    unittest.main()
