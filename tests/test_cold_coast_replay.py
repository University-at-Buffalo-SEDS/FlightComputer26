"""A cold boot resumed rising coasts on the real estimator (review 2026-12-26, 4).

cold_ref.c's enable() leaves Coast with the history seeded from the window
fit and the descent filter initialized (cold_ref.h). That filter's IMU input
is |f| - g: in coast the accelerometer reads only the drag, so it would be
off by twice the drag (the IMU's attitude is unknown after a cold boot). A
cold Coast predicts free fall instead (estimator_thread.c cold_coast(),
COLD_COAST_SIGMA_MPS2 the drag as the input's error) until Apogee.

Builds the real kalman.c, estimator_thread.c, sensor_plausibility.c,
deploy_backup.c and rud_detect.c for a 32-bit host (as
tools/igt_replay_host.py does) and replays a coasting vehicle with drag:
barometer at 25 Hz, accelerometer at 100 Hz. The drogue must fire within a
second after the true apogee, and the velocity estimate must track; with
|f| - g as the input (the mutant) the velocity error grows with the speed.
On the board the 25 Hz barometer and the filter's bias state absorb most of
it (the drogue time is the same), so the check is on the velocity error.
"""
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import igt_replay_host  # noqa: E402

DRIVER = r'''/* A cold boot resumed rising (cold_ref.c enable: Coast, the history seeded
 * from the window fit, descent_initialize), then the real estimator's
 * descent passes on a coasting vehicle: barometer at 25 Hz, accelerometer
 * at 100 Hz reading the drag only (specific force). Prints the true apogee
 * time and the drogue's. Usage: cold_coast <v0 m/s> <h0 m> [burn s] [thrust m/s^2]
 * (a cold boot during the burn: thrust for the first burn seconds) */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "platform.h"
#include "fctypes.h"
#include "fcstructs.h"
#include "fccommon.h"
#include "fcapi.h"
#include "fcconfig.h"
#include "cold_ref.h"

uint32_t host_primask;
static uint32_t host_now, host_wake;
measm meas;
volatile gps_nav g_gps_nav;
volatile uint32_t g_gps_fix_ms, g_gps_rx_ms;
spinlock meas_locks[MEMS_Devices];
volatile log_rates rates = { LOG_RATE_SD, LOG_RATE_GND };
volatile fu32 local_time[Time_Users];
atomic_uint_fast32_t g_conf = FC_DEFAULTS | USER_OPTIONS;
volatile uint32_t g_fc_cold_resumed, g_fc_cold_main_now;
float g_launch_site[3] = {LAUNCH_SITE_LAT_DEFAULT, LAUNCH_SITE_LON_DEFAULT, LAUNCH_SITE_SEA_DEFAULT};
static float drogue_t = -1.0f, drogue_alt, apogee_state_t = -1.0f;
static double t_s(void) { return (host_now - 100000U) / 1000.0; }

UINT thread_comm_send(uint32_t c, ULONG w) { (void)c; (void)w; return TX_SUCCESS; }
uint32_t HAL_GetTick(void) { return host_now; }
void *_sbrk(ptrdiff_t n) { return aligned_alloc(32, (size_t)((n + 31) & ~31)); }
UINT _tx_thread_sleep(ULONG ticks) { host_wake = host_now + (uint32_t)ticks; return TX_SUCCESS; }
UINT _txe_thread_sleep(ULONG ticks) { return _tx_thread_sleep(ticks); }
VOID _tx_thread_relinquish(VOID) {}
VOID _txe_thread_relinquish(VOID) {}
UINT _tx_byte_allocate(TX_BYTE_POOL *p, VOID **m, ULONG s, ULONG w) { (void)p; (void)w; *m = malloc(s); return TX_SUCCESS; }
UINT _txe_byte_allocate(TX_BYTE_POOL *p, VOID **m, ULONG s, ULONG w) { return _tx_byte_allocate(p, m, s, w); }
UINT _tx_event_flags_create(TX_EVENT_FLAGS_GROUP *g, CHAR *n) { (void)g; (void)n; return TX_SUCCESS; }
UINT _txe_event_flags_create(TX_EVENT_FLAGS_GROUP *g, CHAR *n, UINT s) { (void)g; (void)n; (void)s; return TX_SUCCESS; }
UINT _tx_event_flags_set(TX_EVENT_FLAGS_GROUP *g, ULONG f, UINT o) { (void)g; (void)f; (void)o; return TX_SUCCESS; }
UINT _txe_event_flags_set(TX_EVENT_FLAGS_GROUP *g, ULONG f, UINT o) { (void)g; (void)f; (void)o; return TX_SUCCESS; }
UINT _tx_event_flags_get(TX_EVENT_FLAGS_GROUP *g, ULONG r, UINT o, ULONG *a, ULONG w) { (void)g; (void)r; (void)o; (void)a; (void)w; return TX_SUCCESS; }
UINT _txe_event_flags_get(TX_EVENT_FLAGS_GROUP *g, ULONG r, UINT o, ULONG *a, ULONG w) { (void)g; (void)r; (void)o; (void)a; (void)w; return TX_SUCCESS; }
UINT _tx_thread_create(TX_THREAD *t, CHAR *n, VOID (*e)(ULONG), ULONG i, VOID *s, ULONG z, UINT p, UINT pt, ULONG ts, UINT a)
{ (void)t; (void)n; (void)e; (void)i; (void)s; (void)z; (void)p; (void)pt; (void)ts; (void)a; return TX_SUCCESS; }
UINT _txe_thread_create(TX_THREAD *t, CHAR *n, VOID (*e)(ULONG), ULONG i, VOID *s, ULONG z, UINT p, UINT pt, ULONG ts, UINT a, UINT c)
{ (void)c; return _tx_thread_create(t, n, e, i, s, z, p, pt, ts, a); }
void board_watchdog_progress(uint32_t m) { (void)m; }
void thread_comm_estimator_enter(void) {}
void thread_comm_estimator_leave(void) {}
void thread_comm_estimator_sleep(ULONG ticks) { _tx_thread_sleep(ticks); }
void thread_comm_ascent_stage(bool staged) { (void)staged; }
void distribution_wake(void) {}
bool fc_recovery_eval_pause_requested(void) { return false; }
void fc_recovery_evaluation_quiescent(void) {}
void fc_recovery_evaluation_running(void) {}
void fc_recovery_ota_reset_retire_locked(void) {}
bool fc_recovery_postinit_allowed(uint32_t e) { (void)e; return true; }
void fc_sd_capture_event(unsigned e, bool r) { (void)e; (void)r; }
void fc_recovery_request_eval_stop(void) {}
void sd_append_f32(SedsDataType t, const float *v, fu8 n) { (void)t; (void)v; (void)n; }
void sd_append_string(SedsDataType t, const char *s) { (void)t; (void)s; }
void sd_conclude(void) {}
void sd_launch_landed(uint32_t t) { (void)t; }
void deployment_pulse_start(bool reef, bool manual)
{
  (void)manual;
  g_conf |= reef ? option(Parachute_Expanded) : option(Parachute_Deployed);
  if (!reef && drogue_t < 0.0f) { drogue_t = (float)t_s(); drogue_alt = svec(0).alt; }
}
void estimator_pass(bool ascent, ULONG done);
void estimator_cancel_evaluation(void);
void igt_landed(void) {}
bool igt_sim_running(void) { return false; }
void igt_publish(unsigned kind, const float *v, unsigned count, uint32_t now) { (void)kind; (void)v; (void)count; (void)now; }

int main(int argc, char **argv)
{
  if (argc < 3) return 2;
  const double k = 5.3 / (220.0 * 220.0); /* 0.54 g of drag at 220 m/s (IGT airframe) */
  double v = atof(argv[1]), h = atof(argv[2]);
  const double burn = argc > 3 ? atof(argv[3]) : 0.0, thrust = argc > 4 ? atof(argv[4]) : 0.0;
  kfpool_buf = _sbrk(16 + KF_POOL_SIZE);
  host_now = 100000U;
  /* The estimator task's entry (enter_flight_mode: sensor_verdicts_reset)
   * at its resume, as after a boot. */
  estimator_cancel_evaluation();
  /* cold_ref.c enable(), rising: the window's fit seeds the history. */
  for (unsigned i = 0; i < STATE_HISTORY; ++i) { sv[i].alt = (float)h; sv[i].vel = (float)v; }
  sm.idx = 0; sm.confidence = 0; sm.kf_deviations = 0;
  sm.flight = Coast;
  g_fc_cold_resumed = 1U;
  g_conf |= option(Launch_Requested);
  descent_initialize(g_conf);
  timer_update(AscentKF); timer_update(DescentKF);
  double apogee_t = -1.0, apogee_h = 0.0, max_verr = 0.0, sum_verr = 0.0; unsigned n_verr = 0;
  uint32_t last_wake = host_now;
  uint32_t seed = 7U;
  for (unsigned ms = 1; ms < 60000U; ++ms) {
    ++host_now;
    const double dt = 0.001;
    const double drag = k * v * v;               /* opposes the motion */
    const double push = t_s() < burn ? thrust : 0.0;
    const double a = push - GRAVITY_SI - (v > 0 ? drag : -drag);
    v += a * dt; h += v * dt;
    if (apogee_t < 0.0 && v <= 0.0) { apogee_t = t_s(); apogee_h = h; }
    if (drogue_t >= 0.0f && t_s() > drogue_t + 1.0) break;
    if (host_now < host_wake) { last_wake = host_now; continue; }
    ULONG done = 0;
    if (host_now % 10U == 1U) {
      /* specific force along the body axis: the drag only (sign: opposing
       * the motion, the board's z up) */
      meas.accl.x = 0.0f; meas.accl.y = 0.0f; meas.accl.z = (float)(push - (v > 0 ? drag : -drag));
      done |= Accl_Mask;
    }
    if (host_now % 40U == 0U) {
      seed = seed * 1103515245U + 12345U;
      meas.baro.alt = (float)(h + (((seed >> 8) & 0xffffU) / 65535.0 - 0.5) * 1.0);
      done |= Baro_Mask;
    }
    if (!done && host_now - last_wake < 40U) continue;
    last_wake = host_now;
    const uint32_t idx = sm.idx;
    estimator_pass(false, done);
    if (sm.idx != idx && current() < Apogee) {
      const double e = fabs(svec(1).vel - v);
      if (e > max_verr) max_verr = e;
      sum_verr += e; ++n_verr;
    }
    if (current() >= Apogee && apogee_state_t < 0.0f) apogee_state_t = (float)t_s();
  }
  printf("apogee=%.2f@%.0f state=%.2f drogue=%.2f@%.0f late=%.2f verr=%.1f mean=%.2f\n", apogee_t, apogee_h,
         apogee_state_t, drogue_t, drogue_alt, drogue_t - apogee_t, max_verr, n_verr ? sum_verr / n_verr : 0.0);
  return drogue_t < 0.0f ? 1 : 0;
}
'''

INC = ['Core/Inc', 'Core/Test', 'Drivers/STM32H5xx_HAL_Driver/Inc', 'Drivers/CMSIS/Device/ST/STM32H5xx/Include',
       'Drivers/CMSIS/Include', 'Drivers/CMSIS/DSP/Include', 'Middlewares/ST/threadx/common/inc',
       'Middlewares/ST/threadx/ports/cortex_m33/gnu/inc', 'Middlewares/ST/filex/common/inc',
       'Middlewares/ST/filex/ports/generic/inc', 'FileX/App', 'FileX/Target']
DEFS = ['-DSTM32H523xx', '-DUSE_HAL_DRIVER', '-DTX_INCLUDE_USER_DEFINE_FILE', '-DFX_INCLUDE_USER_DEFINE_FILE',
        '-DNDEBUG', '-DFC_GROUND_TEST=1', '-DBOARD_WATCHDOG_ENABLE=0', '-DSD_AVAILABLE', '-DGPS_AVAILABLE']
GATE = '  return g_fc_cold_resumed && current() < Apogee;'
# (v0 m/s, h0 m): enabled rising, from just after burnout to near apogee.
CASES = [(60, 1500), (120, 1200), (160, 800), (200, 600), (250, 500), (30, 2000), (90, 300)]
FAST = [(200, 600), (250, 500)]
# (v0, h0, burn left s, thrust m/s^2): a cold boot during the burn.
BURN = [(40, 35, 6, 40), (60, 100, 4, 45), (90, 300, 1, 30), (50, 60, 5, 35)]


def m32_available():
    if not shutil.which('gcc'):
        return False
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / 'a.c'
        src.write_text('int main(void) { return 0; }\n')
        return subprocess.run(['gcc', '-m32', str(src), '-o', str(Path(tmp) / 'a')],
                              capture_output=True).returncode == 0


def build(work, estimator):
    work.mkdir(parents=True, exist_ok=True)
    (work / 'pre.h').write_text(igt_replay_host.PRE)
    (work / 'driver.c').write_text(DRIVER)
    (work / 'estimator_thread.c').write_text(estimator)
    fw = ['gcc', '-m32', '-msse2', '-mfpmath=sse', '-std=gnu11', '-O2', '-ffast-math', '-w',
          '-include', str(work / 'pre.h')] + DEFS + [f'-I{ROOT / d}' for d in INC]
    srcs = [ROOT / 'Core/Src/kalman.c', work / 'estimator_thread.c', ROOT / 'Core/Src/rud_detect.c',
            ROOT / 'Core/Src/sensor_plausibility.c', ROOT / 'Core/Src/deploy_backup.c', work / 'driver.c']
    srcs += [ROOT / 'Drivers/CMSIS/DSP/Source' / s for s in igt_replay_host.DSP]
    objs = []
    for s in srcs:
        o = work / (s.stem + '.o')
        subprocess.run(fw + ['-c', str(s), '-o', str(o)], check=True)
        objs.append(str(o))
    exe = work / 'cold_coast'
    subprocess.run(['gcc', '-m32', '-o', str(exe), *objs, '-lm'], check=True)
    return exe


def run(exe, v0, h0, *burn):
    out = subprocess.run([str(exe), str(v0), str(h0), *map(str, burn)], capture_output=True, text=True, timeout=60).stdout
    m = re.search(r'apogee=([\d.]+)@(-?\d+) state=(-?[\d.]+) drogue=(-?[\d.]+)@(-?\d+) '
                  r'late=(-?[\d.]+) verr=([\d.]+) mean=([\d.]+)', out)
    assert m, out
    keys = ('apogee_t', 'apogee_h', 'state_t', 'drogue_t', 'drogue_h', 'late', 'verr', 'mean')
    return dict(zip(keys, map(float, m.groups())))


@unittest.skipUnless(m32_available(), 'needs gcc -m32 (as tools/igt_replay_host.py)')
class ColdCoastReplay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        est = (ROOT / 'Core/Src/estimator_thread.c').read_text()
        assert est.count(GATE) == 1
        cls.exe = build(Path(cls.tmp.name) / 'real', est)
        cls.mutant = build(Path(cls.tmp.name) / 'mutant', est.replace(GATE, '  return false;'))

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_drogue_at_apogee_and_the_velocity_tracks(self):
        for v0, h0 in CASES:
            with self.subTest(v0=v0, h0=h0):
                r = run(self.exe, v0, h0)
                self.assertGreater(r['late'], 0.3)          # after the true apogee
                self.assertLess(r['late'], 0.8)             # within the FSM's own delay
                self.assertLess(abs(r['drogue_h'] - r['apogee_h']), 5.0)
                self.assertLess(r['verr'], 3.5)
                self.assertLess(r['mean'], 1.0)

    def test_cold_boot_during_the_burn(self):
        # Review 2026-12-26: a brownout at ignition is the likeliest rising
        # case. Enabled at 35-300 m with 1-6 s of burn left at 30-45 m/s^2:
        # the free-fall prediction is wrong while the motor burns, and the
        # barometer corrects it. No false apogee, the drogue 0.5-0.7 s after
        # the true apogee, the velocity error at most 16 m/s.
        for v0, h0, burn, thrust in BURN:
            with self.subTest(v0=v0, h0=h0, burn=burn, thrust=thrust):
                r = run(self.exe, v0, h0, burn, thrust)
                self.assertGreater(r['state_t'], r['apogee_t'] - 0.5)  # no false apogee
                self.assertGreater(r['late'], 0.5)
                self.assertLess(r['late'], 0.7)
                self.assertLess(abs(r['drogue_h'] - r['apogee_h']), 5.0)
                self.assertLess(r['verr'], 16.0)

    def test_imu_input_in_cold_coast_is_caught(self):
        # Fail-first: |f| - g as the input in a cold Coast.
        for v0, h0 in FAST:
            with self.subTest(v0=v0, h0=h0):
                self.assertGreater(run(self.mutant, v0, h0)['mean'], 1.5)
                self.assertLess(run(self.exe, v0, h0)['mean'], 1.0)


if __name__ == '__main__':
    unittest.main()
