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

    def test_no_window_is_a_mismatch(self):
        self.run_case('timeout')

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

    def test_checkpoints_need_an_admitted_flight(self):
        src = (ROOT / 'Core/Src/fc_watchdog_recovery.c').read_text()
        checkpoint = src[src.index('void fc_watchdog_checkpoint(void)'):]
        checkpoint = checkpoint[:checkpoint.index('\n}\n')]
        self.assertIn('if (!fc_recovery_flight_is_admitted() || resume_check_pending(&resume)) return;',
                      checkpoint)


if __name__ == '__main__':
    unittest.main()
