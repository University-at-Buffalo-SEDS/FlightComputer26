"""A watchdog resume must match the live sensors (Core/Inc/resume_check.h).

The pure check runs in tests/resume_check/harness.c: a modelled flight reset
at every 0.25 s with gaps up to 59 s must resume (a vehicle that hit the
ground during the gap must not), and a still bench or pad, or a vehicle
carried by hand, at any live altitude offset must never match. The watchdog
integration (no checkpoint from a HITL Kalman start, the reject path, the
timeout) is in test_watchdog_recovery.py; the held FSM there too.
"""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ResumeCheckTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.TemporaryDirectory()
        cls.exe = str(Path(cls.dir.name) / 'resume_check')
        subprocess.run(['cc', '-std=gnu11', '-O2', '-Wall', '-Wextra', '-Werror',
                        '-fsanitize=undefined', '-fno-sanitize-recover=all',
                        '-I', str(ROOT / 'Core/Inc'),
                        str(ROOT / 'tests/resume_check/harness.c'),
                        str(ROOT / 'Core/Src/resume_check.c'), '-o', cls.exe, '-lm'],
                       check=True)

    @classmethod
    def tearDownClass(cls):
        cls.dir.cleanup()

    def run_case(self, case):
        result = subprocess.run([self.exe, case], capture_output=True, text=True, timeout=600)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return result.stdout

    def test_genuine_resets_resume_and_crashes_do_not(self):
        out = self.run_case('flight')
        self.assertIn(' 0 wrong;', out)

    def test_bench_and_pad_never_match(self):
        out = self.run_case('bench')
        self.assertIn('matched (must be 0)', out)
        self.assertRegex(out, r'bench: \d+ still/carried resumes, \d+ refused by the IMU, 0 matched')

    def test_a_fast_fall_after_a_failed_drogue_resumes(self):
        out = self.run_case('fastfall')
        self.assertIn('refused (must be 0)', out)

    def test_an_absurd_saved_state_is_refused(self):
        self.run_case('absurd')

    def test_acquisition_polls_the_timeout(self):
        # Ascent with the IMU, barometer and GPS all silent never runs the
        # evaluator; acquisition still polls, so the timeout reports NO_BARO.
        src = (ROOT / 'Core/Src/sensor_thread.c').read_text()
        loop = src[src.index('void sensor_thread_entry(ULONG _)'):]
        loop = loop[loop.index('  for (;;)'):]
        loop = loop[:loop.index('    if (conf & option(Using_Ascent_KF))')]
        self.assertIn('(void)fc_watchdog_resume_poll(now_ms());', loop)

    def test_no_window_is_a_mismatch(self):
        self.run_case('timeout')

    def test_a_stopped_imu_is_not_live(self):
        # The actual resume_note (estimator_thread.c) on a still bench: the
        # restored Descent at 500 m, 25 m/s down, 17 s before (C1/C2 cannot
        # refuse it); the IMU gave 3 samples after the boot and stopped,
        # meas.accl keeping 0 g. Only fresh samples count, so the window has
        # too few (IMU_NONE) and the resume is refused.
        est = (ROOT / 'Core/Src/estimator_thread.c').read_text()
        note = est[est.index('static inline void resume_note(uint32_t t)'):]
        note = note[:note.index('\n}\n') + 3]
        harness = r'''
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "resume_check.h"
#define BOARD_WATCHDOG_ENABLE 1
#define IMU 0
typedef struct { float x, y, z; } f_xyz;
static struct { f_xyz accl; struct { float alt; } baro; } meas;
static volatile uint32_t g_accl_samples;
static int meas_locks[1];
static void fc_lock(int *l) { (void)l; }
static void fc_unlock(int *l) { (void)l; }
static resume_check check;
static uint8_t verdict = RESUME_CHECK_PENDING;
static bool fc_watchdog_resume_unverified(void) { return resume_check_pending(&check); }
static void fc_watchdog_resume_baro(uint32_t t, float alt, const float a[3])
{ uint8_t v = resume_check_baro(&check, t, alt, a); if (v != RESUME_CHECK_PENDING) verdict = v; }
''' + note + r'''
int main(void)
{
  const resume_saved saved = { 500.0f, -25.0f, 7, 17000, 100 };
  resume_check_begin(&check, &saved);
  for (uint32_t i = 0; i < 40 && resume_check_pending(&check); ++i) {
    if (i < 3) ++g_accl_samples;      /* then the IMU stops; meas.accl stays 0 g */
    meas.baro.alt = 0.0f;
    resume_note(600U + 40U * i);
  }
  printf("verdict %u\n", verdict);
  return verdict == RESUME_CHECK_IMU_NONE ? 0 : 1;
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            c = Path(tmp) / 'note.c'
            exe = Path(tmp) / 'note'
            c.write_text(harness)
            subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                            '-I', str(ROOT / 'Core/Inc'), str(c), str(ROOT / 'Core/Src/resume_check.c'),
                            '-o', str(exe), '-lm'], check=True)
            r = subprocess.run([str(exe)], capture_output=True, text=True, timeout=30)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    def test_drogue_timer_waits_for_the_check(self):
        est = (ROOT / 'Core/Src/estimator_thread.c').read_text()
        backup = est[est.index('static void backup_deployments(void)'):]
        backup = backup[:backup.index('\n}\n')]
        self.assertIn('if (fc_watchdog_resume_unverified()) return;', backup)
        evaluate = est[est.index('void evaluate_rocket_state'):]
        evaluate = evaluate[:evaluate.index('  state curr = current();')]
        self.assertIn('fc_watchdog_resume_poll(now_ms())', evaluate)
        self.assertIn('g_fc_watchdog_resume_rejected', evaluate)
        # Every fresh barometer sample feeds the check.
        self.assertEqual(est.count('resume_note(t);'), 3)

    def test_a_refusal_is_decided_masked(self):
        src = (ROOT / 'Core/Src/fc_watchdog_recovery.c').read_text()
        for sig in ('void fc_watchdog_resume_baro(', 'bool fc_watchdog_resume_poll('):
            body = src[src.index(sig):]
            body = body[:body.index('\n}\n')]
            masked = body[body.index('__disable_irq();'):body.index('__set_PRIMASK(mask);')]
            self.assertIn('resume_decided(', masked, sig)
        decided = src[src.index('static void resume_decided('):]
        decided = decided[:decided.index('\n}\n')]
        self.assertLess(decided.index('g_fc_watchdog_resume_rejected = 1U;'),
                        decided.index('fc_recovery_request_eval_stop();'))

    def test_checkpoints_need_an_admitted_flight(self):
        src = (ROOT / 'Core/Src/fc_watchdog_recovery.c').read_text()
        checkpoint = src[src.index('void fc_watchdog_checkpoint(void)'):]
        checkpoint = checkpoint[:checkpoint.index('\n}\n')]
        self.assertIn('if (!fc_recovery_flight_is_admitted() || resume_check_pending(&resume)) return;',
                      checkpoint)


if __name__ == '__main__':
    unittest.main()
