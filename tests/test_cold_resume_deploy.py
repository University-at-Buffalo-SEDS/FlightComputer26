"""A cold boot resumed falling (cold_ref.c's enable) deploys in order.

Runs the actual evaluator FSM, release/expand gates, recovery owner (its
fc_recovery_admit_cold_resume) and pulse code (the probe of
test_resume_without_store.py) with cold_ref.c's own boot arm, check glue
and enable() and the real rule (cold_boot_rule.c): only pressures (and a
still accelerometer) go in, from a record saved at the pad, until the rule
enables; then the FSM runs on the fall (review 2026-12-26, 5).

- At or below the main's height (REEF_TARGET_ALT, 457.2 m) at the enable:
  drogue then main on the evaluator's first cycle (msg457).
- Above it: the drogue from the descent detection after the fresh history,
  the main from the reefing detection at its height, each exactly once.
"""
from pathlib import Path
import importlib.util
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

COLD_MAIN = r'''
/* cold_ref.c's check glue and enable() (ACTUAL_COLD_REF), on a record saved
 * at the pad; only pressures (and a still accelerometer) go in. */
#include "cold_boot_rule.h"
#include "cold_ref.h"
#include "baro_reference.h"
#undef id
#define id "CB "
enum { AscentKF = 100, DescentKF };
#ifndef RCC_RSR_IWDGRSTF
#define RCC_RSR_IWDGRSTF (1U << 26)
#endif
volatile uint32_t g_cold_ref_check, g_cold_ref_why;
static cold_ref_record stored;
static cold_boot_rule check;
static volatile bool check_recent = true, give_up_end;
/* No operator ABORT latch here (test_cold_ref.py covers it). */
static volatile bool latched_end, refused_open;
enum { NOTE_LATCHED = 5 };
static void post_note(uint32_t kind, uint32_t reason) { (void)kind; (void)reason; }
static bool stop_latched(const cold_ref_record *r) { (void)r; return false; }
static volatile bool station_aborted; /* no station Aborted here */
typedef struct { int unused; } cold_thread;
static cold_thread estimator_thread;
static int resumes;
static void tx_thread_resume(cold_thread *t) { if (t == &estimator_thread) ++resumes; }
static void thread_comm_estimator_enter(void) {}
static void thread_comm_estimator_leave(void) {}
static void control_keep_baro_reference(void) {}
/*ACTUAL_COLD_REF*/
#define P0 91000.0
static double pressure_at(double h)
{
  const double t_pad = 288.15 * pow(P0 / 101325.0, 0.190263);
  return P0 * pow(1.0 - 0.0065 * h / t_pad, 5.25588);
}
float strtof(const char *restrict s, char **restrict end);
int main(int argc, char **argv) {
  assert(argc == 3);
  const float h0 = strtof(argv[1], NULL), v0 = strtof(argv[2], NULL);
  g_conf = USER_OPTIONS;
  store(&sm.flight, Startup, Rel);
  /* The record a station Launch wrote at the pad. */
  stored.state = COLD_REF_LAUNCHED;
  stored.flags = COLD_REF_F_TIME | COLD_REF_F_BARO;
  stored.p0_pa = (float)P0;
  sim_ms = 60000U;
  cold_ref_boot_arm(0U);
  assert(cold_ref_check_pending());
  const float dt = 0.02f;
  float alt = h0, vel = v0, drogue_alt = NAN, main_alt = NAN, drogue_t = -1.0f, main_t = -1.0f;
  float touchdown_t = -1.0f, enable_t = -1.0f, enable_alt = NAN;
  state reached = Startup;
  for (unsigned step = 0; step < 100000; ++step) {
    const float t = step * dt;
    if (touchdown_t >= 0.0f) { if (t - touchdown_t > 60.0f) break; alt = 0.0f; vel = 0.0f; }
    else {
      if (g_conf & option(Parachute_Expanded)) vel = fminf(vel + 9.8f * dt, -6.0f); /* main opening */
      alt += vel * dt;
      if (alt <= 0.0f) { touchdown_t = t; alt = 0.0f; vel = 0.0f; }
    }
    sim_ms = 60000U + 20U * step; /* whole ms: the 40 ms pressure slots stay aligned */
    for (unsigned i = 0; i < 20U; ++i) fc_runtime_tick();
    if (cold_ref_check_pending()) {
      /* The acquisition task: the accelerometer every 10 ms, a pressure
       * every 40 ms (two 10 ms slots per 20 ms step). */
      const float a[3] = { 0.0f, 0.0f, 9.80665f };
      for (unsigned k = 0; k < 2U && cold_ref_check_pending(); ++k) {
        const uint32_t ms = sim_ms + 10U * k;
        sim_ms = ms;
        cold_ref_check_step(a, ms % 40U == 0U ? (float)pressure_at(alt) : NAN);
      }
      if (g_fc_cold_resumed) { enable_t = t; enable_alt = sv[0].alt; }
      if (g_cold_ref_check == COLD_BOOT_GIVE_UP) fprintf(stderr, "gave up why=%u t=%.2f\n", (unsigned)g_cold_ref_why, t);
      assert(g_cold_ref_check != COLD_BOOT_GIVE_UP);
      continue;
    }
    assert(g_fc_cold_resumed && resumes == 1 && fc_recovery_flight_is_admitted());
    sv[sm.idx].alt = alt; sv[sm.idx].vel = vel; meas.baro.alt = alt;
    const unsigned c = co2_highs, r = reef_highs;
    evaluate_rocket_state(g_conf, dt);
    if (co2_highs != c) { drogue_alt = alt; drogue_t = t; }
    if (reef_highs != r) { main_alt = alt; main_t = t; }
    if (current() > reached) reached = current();
  }
  printf("cold h0=%.0f v0=%.0f enable=%.2fs/%.0fm drogue=%u@%.2fs/%.0fm main=%u@%.2fs/%.0fm reached=%u\n",
         h0, v0, enable_t, enable_alt, co2_highs, drogue_t, drogue_alt, reef_highs, main_t, main_alt,
         (unsigned)reached);
  assert(enable_t > 0.0f && !fc_recovery_admit_cold_resume()); /* once */
  assert(co2_highs == 1U && reef_highs == 1U && reached >= Landed);
  assert(drogue_t <= main_t);
  if (enable_alt <= REEF_TARGET_ALT) assert(drogue_t - enable_t <= dt + 1e-3f && main_t == drogue_t);
  else assert(drogue_t > enable_t && main_alt <= REEF_TARGET_ALT && main_alt > REEF_TARGET_ALT - 40.0f);
  return 0;
}
'''


def load(name):
    spec = importlib.util.spec_from_file_location(name + '_cold', ROOT / 'tests' / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ColdResumeDeployTests(unittest.TestCase):
    def build(self, out, mutate=False):
        fixture = load('test_resume_without_store')
        main = fixture.FSM_MAIN
        fixture.FSM_MAIN = main[:main.index('int main(int argc, char **argv) {')] + COLD_MAIN
        probe = fixture.build_fsm(out)
        text = probe.read_text()
        # cold_ref.h declares these; the fixture's own "no cold resume" copies go.
        text = text.replace('static volatile uint32_t g_fc_cold_resumed, g_fc_cold_main_now; '
                            '/* cold_ref.h: no cold resume here */',
                            'volatile uint32_t g_fc_cold_resumed, g_fc_cold_main_now;')
        text = text.replace('static volatile uint32_t g_fc_cold_resumed, g_fc_cold_main_now;\n', '')
        cold = (ROOT / 'Core/Src/cold_ref.c').read_text()
        actual = '\n'.join(fixture.vigilant_fixture.extract(cold, sig) for sig in (
            'void cold_ref_boot_arm(', 'bool cold_ref_check_pending(', 'static bool enable(',
            'void cold_ref_check_step('))
        probe.write_text(text.replace('/*ACTUAL_COLD_REF*/', actual))
        if mutate:  # fail-first: no immediate main
            text = probe.read_text()
            self.assertEqual(text.count('if (g_fc_cold_main_now) {'), 1)
            probe.write_text(text.replace('if (g_fc_cold_main_now) {', 'if (g_fc_cold_main_now && 0) {'))
        exe = out / 'probe'
        subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                        '-Wno-unused-parameter', '-Wno-unused-variable', '-fsanitize=address,undefined',
                        '-I', str(ROOT / 'Core/Inc'), str(probe),
                        str(ROOT / 'Core/Src/resume_check.c'), str(ROOT / 'Core/Src/cold_boot_rule.c'),
                        str(ROOT / 'Core/Src/baro_reference.c'), str(ROOT / 'Core/Src/cold_ref_record.c'),
                        '-o', str(exe), '-lm'], check=True)
        return exe

    def test_deployment_order_after_a_cold_resume(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = self.build(Path(tmp))
            # Heights at the boot; the check takes about 3.3 s of the fall.
            for h0, v0 in [(400, -25), (530, -25), (300, -40), (200, -20), (560, -25), (600, -25),
                           (900, -25), (1500, -35)]:
                with self.subTest(h0=h0, v0=v0):
                    r = subprocess.run([str(exe), str(h0), str(v0)], capture_output=True, text=True, timeout=60)
                    self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
                    m = re.search(r'enable=([\d.]+)s/(-?\d+)m drogue=1@([\d.]+)s/(-?\d+)m '
                                  r'main=1@([\d.]+)s/(-?\d+)m', r.stdout)
                    self.assertTrue(m, r.stdout)

    def test_without_the_immediate_main_the_low_case_fails(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = self.build(Path(tmp), mutate=True)
            r = subprocess.run([str(exe), '400', '-25'], capture_output=True, text=True, timeout=60)
            self.assertNotEqual(r.returncode, 0)


if __name__ == '__main__':
    unittest.main()
