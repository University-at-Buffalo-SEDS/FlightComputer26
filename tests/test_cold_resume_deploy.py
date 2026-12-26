"""A cold boot resumed falling (cold_ref.c's enable) deploys in order.

Runs the actual evaluator FSM, release/expand gates, recovery owner (its
fc_recovery_admit_cold_resume) and pulse code (the probe of
test_resume_without_store.py), starting from the state cold_ref.c's enable
leaves: Apogee, Launch_Requested, the history seeded from the window, the
flight admitted.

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
float strtof(const char *restrict s, char **restrict end);
int main(int argc, char **argv) {
  assert(argc == 3);
  const float h0 = strtof(argv[1], NULL), v0 = strtof(argv[2], NULL);
  g_conf = USER_OPTIONS;
  store(&sm.flight, Startup, Rel);
  /* cold_ref.c enable(), under the IRQ owner. */
  const uint32_t mask = __get_PRIMASK(); __disable_irq();
  assert(fc_recovery_admit_cold_resume() && fc_recovery_flight_is_admitted());
  for (unsigned k = 0; k < STATE_HISTORY; ++k) { sv[k].alt = h0; sv[k].vel = v0; }
  sm.idx = 0; sm.confidence = 0;
  store(&sm.flight, Apogee, Rel);
  g_fc_cold_main_now = v0 < 0.0f && h0 <= REEF_TARGET_ALT;
  g_fc_cold_resumed = 1U;
  g_conf |= option(Launch_Requested);
  __set_PRIMASK(mask);
  assert(!fc_recovery_admit_cold_resume()); /* once */
  const float dt = 0.02f;
  float alt = h0, vel = v0, drogue_alt = NAN, main_alt = NAN, drogue_t = -1.0f, main_t = -1.0f;
  float touchdown_t = -1.0f;
  state reached = Apogee;
  for (unsigned step = 0; step < 100000; ++step) {
    const float t = step * dt;
    if (touchdown_t >= 0.0f) { if (t - touchdown_t > 60.0f) break; alt = 0.0f; vel = 0.0f; }
    else {
      if (g_conf & option(Parachute_Expanded)) vel = fminf(vel + 9.8f * dt, -6.0f); /* main opening */
      alt += vel * dt;
      if (alt <= 0.0f) { touchdown_t = t; alt = 0.0f; vel = 0.0f; }
    }
    sim_ms = 60000U + (uint32_t)(t * 1000.0f);
    for (unsigned i = 0; i < 20U; ++i) fc_runtime_tick();
    sv[sm.idx].alt = alt; sv[sm.idx].vel = vel; meas.baro.alt = alt;
    const unsigned c = co2_highs, r = reef_highs;
    evaluate_rocket_state(g_conf, dt);
    if (co2_highs != c) { drogue_alt = alt; drogue_t = t; }
    if (reef_highs != r) { main_alt = alt; main_t = t; }
    if (current() > reached) reached = current();
  }
  printf("cold h0=%.0f v0=%.0f drogue=%u@%.2fs/%.0fm main=%u@%.2fs/%.0fm reached=%u\n", h0, v0,
         co2_highs, drogue_t, drogue_alt, reef_highs, main_t, main_alt, (unsigned)reached);
  assert(co2_highs == 1U && reef_highs == 1U && reached >= Landed);
  assert(drogue_t <= main_t);
  if (h0 <= REEF_TARGET_ALT) assert(drogue_t == 0.0f && main_t == 0.0f);
  else assert(drogue_t > 0.0f && main_alt <= REEF_TARGET_ALT && main_alt > REEF_TARGET_ALT - 40.0f);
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
        if mutate:  # fail-first: no immediate main
            text = probe.read_text()
            self.assertEqual(text.count('if (g_fc_cold_main_now) {'), 1)
            probe.write_text(text.replace('if (g_fc_cold_main_now) {', 'if (g_fc_cold_main_now && 0) {'))
        exe = out / 'probe'
        subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                        '-Wno-unused-parameter', '-Wno-unused-variable', '-fsanitize=address,undefined',
                        '-I', str(ROOT / 'Core/Inc'), str(probe),
                        str(ROOT / 'Core/Src/resume_check.c'), '-o', str(exe), '-lm'], check=True)
        return exe

    def test_deployment_order_after_a_cold_resume(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = self.build(Path(tmp))
            for h0, v0 in [(400, -25), (457, -25), (300, -40), (100, -20), (600, -25), (900, -25), (1500, -35)]:
                with self.subTest(h0=h0, v0=v0):
                    r = subprocess.run([str(exe), str(h0), str(v0)], capture_output=True, text=True, timeout=60)
                    self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
                    m = re.search(r'drogue=1@([\d.]+)s/(-?\d+)m main=1@([\d.]+)s/(-?\d+)m', r.stdout)
                    self.assertTrue(m, r.stdout)

    def test_without_the_immediate_main_the_low_case_fails(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = self.build(Path(tmp), mutate=True)
            r = subprocess.run([str(exe), '400', '-25'], capture_output=True, text=True, timeout=60)
            self.assertNotEqual(r.returncode, 0)


if __name__ == '__main__':
    unittest.main()
