"""A cold boot in the air may turn automatic deployment back on only by the
rule in Core/Inc/cold_boot_rule.h (Rylan, msg451/msg453).

tests/cold_boot/harness.c feeds the pure check modelled barometer pressure,
accelerometer samples and GPS fixes. A pad, a bench or a vehicle being
carried (door slams, HVAC, wind on the port, stairs, lifts, cars, drops,
weather) must never pass; a real flight must, at each phase, with the
barometer alone or with GPS; GPS alone never does. Each gate is shown to be
load-bearing by a mutant of cold_boot_rule.c that lets a forbidden case
through (the fail-first check). The record format and its 24 h check are
in test_cold_ref.py.
"""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
HARNESS = ROOT / 'tests/cold_boot/harness.c'
RULE = ROOT / 'Core/Src/cold_boot_rule.c'


def build(directory, rule_source=None):
    rule = RULE
    if rule_source is not None:
        rule = Path(directory) / 'cold_boot_rule.c'
        rule.write_text(rule_source)
    exe = Path(directory) / 'harness'
    result = subprocess.run(['cc', '-std=gnu11', '-O2', '-Wall', '-Wextra', '-Werror',
                    '-fsanitize=undefined', '-fno-sanitize-recover=all',
                    '-I', str(ROOT / 'Core/Inc'), str(HARNESS), str(rule),
                    str(ROOT / 'Core/Src/baro_reference.c'), '-o', str(exe), '-lm'],
                   capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    return exe


def run(exe, args):
    out = subprocess.run([str(exe)] + args.split(), capture_output=True, text=True,
                         timeout=120, check=True).stdout
    m = re.match(r'verdict=(\w+) t=([\d.]+) why=(\d+) h=(-?[\d.]+) v=(-?[\d.]+)', out)
    assert m, out
    return m.group(1), float(m.group(2)), int(m.group(3)), float(m.group(4)), float(m.group(5))


# Pad, bench and handling (each must give up). Rates at the pad (about
# 10.8 Pa per m): docs/watchdog.md "Cold boot in the air".
NEVER = {
    'pad still': 'kind=pad imu=still',
    'pad handled': 'kind=pad imu=handled',
    'pad, weather -80 m': 'kind=pad imu=handled weather=-80',
    'pad, weather +80 m': 'kind=pad imu=handled weather=80',
    'weather front 3 hPa/h': 'kind=pad imu=handled wrate=0.0077',
    'walking': 'kind=walk imu=handled',
    'stairs 0.6 m/s': 'kind=linear v=-0.6 imu=handled',
    'stairs up 0.6 m/s': 'kind=linear v=0.6 imu=handled',
    'lift 6 m/s still': 'kind=linear v=-6 imu=still',
    'lift 6 m/s handled': 'kind=linear v=-6 imu=handled',
    'lift 10 m/s still': 'kind=linear v=-10 imu=still',
    'lift 10 m/s handled': 'kind=linear v=-10 imu=handled',
    'lift up 10 m/s handled': 'kind=linear v=10 imu=handled',
    'car 4 m/s, GPS above the pad': 'kind=linear v=-4 h0=60 imu=handled gps=1',
    'door slams, still': 'kind=doorslam imu=still',
    'door slams, handled': 'kind=doorslam imu=handled',
    'HVAC 50 Pa': 'kind=hvac imu=handled',
    'gust 9 m/s': 'kind=gust u=9 ramp=5 imu=handled',
    'gust 20 m/s': 'kind=gust u=20 ramp=5 imu=handled',
    'gust 20 m/s fast': 'kind=gust u=20 ramp=2 imu=handled',
    'gust 30 m/s, still': 'kind=gust u=30 ramp=3 imu=still',
    'gust 30 m/s, handled': 'kind=gust u=30 ramp=3 imu=handled',
    'suction 30 m/s, handled': 'kind=gust u=30 ramp=3 gsign=-1 imu=handled',
    'suction 40 m/s, handled': 'kind=gust u=40 ramp=3 gsign=-1 imu=handled',
    '1 m drop': 'kind=drop imu=handled',
    'bench after HITL (H1)': 'kind=pad imu=still gps=1',
    'bench after HITL, handled (H5)': 'kind=pad imu=handled gps=1',
}

# In the air: (args, verdict). Baro alone, baro + GPS, each phase.
FLIGHT = {
    'boost': ('kind=boost v=50 a=50 h0=100 imu=boost', 'RISING'),
    'boost, GPS too': ('kind=boost v=50 a=50 h0=100 imu=boost gps=1', 'RISING'),
    'coast fast': ('kind=coast v=150 h0=800 imu=coast', 'RISING'),
    'coast slow': ('kind=coast v=60 h0=1200 imu=coast', 'RISING'),
    'near apogee rising, GPS': ('kind=linear v=8 h0=1500 imu=coast gps=1', 'RISING'),
    'apogee, ballistic fall': ('kind=ballistic v=5 h0=1500 imu=freefall', 'FALLING'),
    'apogee, ballistic fall, GPS too': ('kind=ballistic v=5 h0=1500 imu=freefall gps=1', 'FALLING'),
    'drogue 25 m/s, swing': ('kind=linear v=-25 h0=900 imu=swing swing=0.3 pn=5', 'FALLING'),
    'drogue 25 m/s, rest-like IMU (path D)': ('kind=linear v=-25 h0=900 imu=still pn=5', 'FALLING'),
    'drogue 40 m/s, rest-like IMU (path D)': ('kind=linear v=-40 h0=1400 imu=still pn=5', 'FALLING'),
    'drogue 16 m/s, rest-like IMU (path D)': ('kind=linear v=-16 h0=900 imu=still pn=5', 'FALLING'),
    'drogue, no IMU (path D)': ('kind=linear v=-25 h0=900 imu=none pn=5', 'FALLING'),
    'drogue below the main height': ('kind=linear v=-25 h0=400 imu=swing swing=0.3 pn=5', 'FALLING'),
    'main 7 m/s, swing, GPS': ('kind=linear v=-7 h0=400 imu=swing gps=1 pn=5', 'FALLING'),
}


class ColdBootRuleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.TemporaryDirectory()
        cls.exe = build(cls.dir.name)

    @classmethod
    def tearDownClass(cls):
        cls.dir.cleanup()

    def test_pad_bench_and_handling_never_enable(self):
        for name, args in NEVER.items():
            for seed in range(3):
                with self.subTest(case=name, seed=seed):
                    verdict, t, *_ = run(self.exe, f'{args} seed={seed}')
                    self.assertEqual(verdict, 'GIVE_UP', name)
                    self.assertAlmostEqual(t, 30.3, delta=0.1)  # the 30 s window

    def test_flight_enables_at_each_phase(self):
        for name, (args, expected) in FLIGHT.items():
            for seed in range(3):
                with self.subTest(case=name, seed=seed):
                    verdict, t, _, h, _ = run(self.exe, f'{args} seed={seed}')
                    self.assertEqual(verdict, expected, name)
                    self.assertLess(t, 8.0)
                    self.assertGreaterEqual(h, 30.0)

    def test_gps_alone_never_enables(self):
        for args in ['kind=linear v=-25 h0=900 imu=swing gps=1',
                     'kind=boost v=50 a=50 h0=100 imu=boost gps=1',
                     'kind=linear v=-7 h0=400 imu=swing gps=1']:
            with self.subTest(args=args):
                verdict, t, *_ = run(self.exe, args + ' baro=0')
                self.assertEqual(verdict, 'GIVE_UP')
                self.assertAlmostEqual(t, 35.0, delta=0.1)

    def test_no_recent_record_never_enables(self):
        for name, (args, _) in FLIGHT.items():
            with self.subTest(case=name):
                verdict, _, why, *_ = run(self.exe, args + ' recent=0')
                self.assertEqual(verdict, 'GIVE_UP')

    def test_still_imu_blocks_path_q_under_the_main(self):
        # Under the main (7 m/s) a rest-like IMU blocks Q and D needs 15 m/s:
        # no enable, as ruled (the main is out already).
        verdict, *_ = run(self.exe, 'kind=linear v=-7 h0=400 imu=still gps=1 pn=5')
        self.assertEqual(verdict, 'GIVE_UP')

    def test_gps_clause_needs_the_saved_ground(self):
        verdict, *_ = run(self.exe, 'kind=linear v=-7 h0=400 imu=swing gps=1 ground=0 pn=5')
        self.assertEqual(verdict, 'GIVE_UP')
        verdict, *_ = run(self.exe, 'kind=linear v=-7 h0=400 imu=swing gps=1 vacc=9 pn=5')
        self.assertEqual(verdict, 'GIVE_UP')

    def test_canopy_path_decides_in_three_seconds(self):
        # msg457: path D decides after 3 windows (about 3.3 s from the first
        # barometer sample), not 5, so a boot near the main's height
        # (457.2 m) falls at most about 85 m at 25 m/s before it is enabled.
        for v in (15.5, 20, 25, 40):
            for imu in ('still', 'none'):
                with self.subTest(v=v, imu=imu):
                    verdict, t, *_ = run(self.exe, f'kind=linear v=-{v} h0=600 imu={imu} pn=5')
                    self.assertEqual(verdict, 'FALLING')
                    self.assertLessEqual(t, 3.4)

    def test_canopy_path_margins_with_a_rest_like_imu(self):
        # Path D alone (the IMU reads 1 g): building pressure ramps to 500 Pa
        # (5x a strong HVAC or stack effect), door slams to 2000 Pa and gusts
        # to 40 m/s (2x a 20 m/s pad gust) never pass, at any drift to +120 m.
        for weather in (0, 80, 120):
            for amp in (100, 300, 500):
                for hramp in (1, 2, 3, 4, 6):
                    with self.subTest(hvac=amp, hramp=hramp, weather=weather):
                        self.assertEqual(run(self.exe, f'kind=hvac amp={amp} hramp={hramp} '
                                                       f'weather={weather} imu=still')[0], 'GIVE_UP')
            for amp in (100, 500, 2000):
                with self.subTest(door=amp, weather=weather):
                    self.assertEqual(run(self.exe, f'kind=doorslam amp={amp} weather={weather} '
                                                   f'imu=still')[0], 'GIVE_UP')
            for u in (20, 30, 40):
                for ramp in (2, 4, 8):
                    with self.subTest(gust=u, ramp=ramp, weather=weather):
                        self.assertEqual(run(self.exe, f'kind=gust u={u} ramp={ramp} weather={weather} '
                                                       f'imu=still')[0], 'GIVE_UP')

    def test_vertical_speed_margins(self):
        # The fastest descending lifts (10 m/s), a pressurised airliner cabin
        # (at most about 4 m/s), a steep road (5 m/s): 15 m/s without GPS.
        for v in (4, 10, 14):
            for imu in ('still', 'handled', 'none'):
                with self.subTest(v=v, imu=imu):
                    self.assertEqual(run(self.exe, f'kind=linear v=-{v} h0=300 imu={imu}')[0], 'GIVE_UP')

    def test_barometer_timing_never_blocks_a_flight(self):
        # Review 2026-12-26: a slow ODR (38-44 ms, i.e. 23-26 Hz), a dropped
        # sample per window or more, and jitter must not cost a real enable
        # (COLD_BOOT_N is 20 of 25), nor change any pad case.
        timings = ['bper=38', 'bper=41.7', 'bper=44', 'drop=25', 'drop=10', 'drop=5',
                   'jit=4', 'bper=44 drop=10 jit=4']
        for timing in timings:
            for name, (args, expected) in FLIGHT.items():
                with self.subTest(timing=timing, case=name):
                    self.assertEqual(run(self.exe, f'{args} {timing}')[0], expected)
            for name, args in NEVER.items():
                with self.subTest(timing=timing, never=name):
                    self.assertEqual(run(self.exe, f'{args} {timing}')[0], 'GIVE_UP')

    def test_gust_sweep_margins(self):
        gust_sweep_check(self, self.exe)

    def test_gps_veto_never_blocks_a_real_flight(self):
        # A fix lagging the truth by up to 2 s in boost from the pad, and
        # multipath putting the fix 40-50 m low near apogee or under a drogue.
        for args, expected in [
                ('kind=boost v=0 a=50 h0=0 imu=boost gps=1 glag=0', 'RISING'),
                ('kind=boost v=0 a=50 h0=0 imu=boost gps=1 glag=1', 'RISING'),
                ('kind=boost v=0 a=50 h0=0 imu=boost gps=1 glag=2', 'RISING'),
                ('kind=boost v=0 a=20 h0=0 imu=boost gps=1 glag=2', 'RISING'),
                ('kind=linear v=8 h0=300 imu=coast gps=1 gpsoff=-40', 'RISING'),
                ('kind=ballistic v=5 h0=400 imu=freefall gps=1 gpsoff=-40', 'FALLING'),
                ('kind=linear v=-25 h0=900 imu=swing swing=0.3 gps=1 gpsoff=-50 pn=5', 'FALLING'),
                ('kind=linear v=-25 h0=900 imu=still gps=1 gpsoff=-50 pn=5', 'FALLING')]:
            with self.subTest(args=args):
                self.assertEqual(run(self.exe, args)[0], expected)


def gust_sweep(exe, gps):
    """Wind on the port at full dynamic pressure (a worst case), both signs,
    and barometric drift since the launch up to +120 m (13 hPa lower)."""
    passed = []
    for u in (10, 20, 25, 30, 35, 40, 50):
        for ramp in (1, 2, 3, 4, 5, 8):
            for sign in (1, -1):
                for weather in (-80, 0, 40, 80, 120):
                    verdict, *_ = run(exe, f'kind=gust u={u} ramp={ramp} gsign={sign} '
                                           f'weather={weather} imu=handled gps={gps}')
                    if verdict != 'GIVE_UP':
                        passed.append((u, ramp, sign, weather))
    return passed


def gust_sweep_check(test, exe):
    # With a pad GPS fix the veto blocks every case.
    test.assertEqual(gust_sweep(exe, 1), [])
    # Without GPS only pressure-up gusts of >= 30 m/s with a drift of
    # >= +80 m (8.5 hPa lower than at the launch, within 24 h) remain;
    # suction never passes (docs/watchdog.md, the residual).
    residual = gust_sweep(exe, 0)
    test.assertTrue(residual)
    test.assertTrue(all(u >= 30 and sign == 1 and weather >= 80 for u, _, sign, weather in residual),
                    residual)


# Fail-first: each mutant must let a forbidden case through.
MUTANTS = [
    ('a still IMU no longer blocks path Q', 'if (a->still || b->still) return COLD_BOOT_PENDING;',
     'if ((a->still || b->still) && 0) return COLD_BOOT_PENDING;',
     'kind=linear v=-16 dur=3 h0=500 imu=still'),
    ('path D at 10 m/s', 'if (!w[i].valid || !(w[i].v <= -COLD_BOOT_D_MPS)',
     'if (!w[i].valid || !(w[i].v <= -10.0f)', 'kind=linear v=-16 vamp=3 h0=600 imu=still'),
    ('path D without the smoothness check', '!(w[i].rms <= COLD_BOOT_D_RMS_M)',
     '!(w[i].rms <= 1e9f)', 'kind=steps v=-20 h0=500 imu=still'),
    ('path D without the steadiness check',
     'if (!(dv <= COLD_BOOT_D_DV_MPS && dv >= -COLD_BOOT_D_DV_MPS)) return false;',
     '(void)dv;', 'kind=linear v=-22 vamp=6 h0=600 imu=still'),
    ('path D at 30 m of loss', 'if (!(loss >= COLD_BOOT_D_LOSS_M)) return false;',
     'if (!(loss >= 30.0f)) return false;', 'kind=linear v=-15.02 h0=500 imu=still pn=0.1'),
    ('no record check', 'if (!c->recent) { c->why = COLD_WHY_NO_TIME; return COLD_BOOT_PENDING; }',
     '', 'kind=linear v=-25 h0=900 imu=swing swing=0.3 recent=0'),
    ('no 30 m floor', 'if (!(w.h_end >= COLD_BOOT_MIN_AGL_M)) { c->why = COLD_WHY_LOW; return COLD_BOOT_PENDING; }',
     '', 'kind=gust u=30 ramp=3 imu=handled'),
    ('no rising no-canopy rule', 'if ((a->a_mean >= lo && a->a_mean <= hi) || (b->a_mean >= lo && b->a_mean <= hi))',
     '(void)lo; (void)hi; if (0)', 'kind=gust u=30 ramp=3 gsign=-1 imu=handled'),
    ('slow motion counts', 'if (!(va >= COLD_BOOT_MOVE_MPS && vb >= COLD_BOOT_MOVE_MPS)) return COLD_BOOT_PENDING;',
     '', 'kind=linear v=-4 h0=60 imu=handled gps=1 vacc=1'),
    ('no fast-or-GPS clause', 'if (!fast && !(a->gps && b->gps)) return COLD_BOOT_PENDING;',
     '(void)fast;', 'kind=linear v=-10 h0=300 imu=handled'),
    ('no GPS veto', 'if (c->w[0].ground || c->w[1].ground) { c->why = COLD_WHY_GROUND; return COLD_BOOT_PENDING; }',
     '', 'kind=gust u=30 ramp=3 weather=80 imu=handled gps=1'),
    ('GPS height not required', 'if (!(g->alt_m >= r->gps_ground_m + COLD_BOOT_GPS_ABOVE_M + COLD_BOOT_GPS_VACC_K * g->v_acc))',
     'if (0)', 'kind=linear v=-7 h0=400 imu=swing gps=1 gpsoff=-395 pn=5'),
    ('GPS veto ignores the speed', 'return g->vel_d <= COLD_BOOT_VETO_MPS && g->vel_d >= -COLD_BOOT_VETO_MPS;',
     'return true;', None),
    ('IMU not required', 'if (!a->imu || !b->imu) return COLD_BOOT_PENDING;',
     '', 'kind=linear v=-16 dur=3 h0=500 imu=none'),
    ('path D without the 25 % agreement', '  if (!(loss - expected <= COLD_BOOT_D_AGREE * expected &&\n        expected - loss <= COLD_BOOT_D_AGREE * expected)) return false;',
     '  (void)expected;', 'kind=jumps v=-16 amp=10 h0=600 imu=still'),
    ('GPS veto radius 20 m', 'if (!(pad_distance2(r, g) <= COLD_BOOT_VETO_PAD_M * COLD_BOOT_VETO_PAD_M)) return false;',
     'if (!(pad_distance2(r, g) <= 20.0f * 20.0f)) return false;',
     'kind=gust u=30 ramp=3 weather=80 imu=handled gps=1 gpsh=100'),
    ('25 samples per window', '#include "cold_boot_rule.h"', '#include "cold_boot_rule.h"\n#undef COLD_BOOT_N\n#define COLD_BOOT_N 25U',
     'kind=linear v=-25 h0=900 imu=swing swing=0.3 pn=5 bper=41.7', 'FAILS_FLIGHT'),
    ('no deadline', 'c->state = COLD_BOOT_GIVE_UP;\n  return c->state;', 'return COLD_BOOT_PENDING;',
     'kind=pad imu=still'),
]


class ColdBootMutantTests(unittest.TestCase):
    def test_gust_sweep_before_the_tightenings(self):
        # Rylan's Q1 alone (no 30 m floor, no rising no-canopy rule, no GPS
        # veto) passes stagnation and suction gusts at no drift at all.
        source = RULE.read_text()
        for old in ['if (!(w.h_end >= COLD_BOOT_MIN_AGL_M)) { c->why = COLD_WHY_LOW; return COLD_BOOT_PENDING; }',
                    'if (c->w[0].ground || c->w[1].ground) { c->why = COLD_WHY_GROUND; return COLD_BOOT_PENDING; }']:
            self.assertEqual(source.count(old), 1)
            source = source.replace(old, '')
        old = 'if ((a->a_mean >= lo && a->a_mean <= hi) || (b->a_mean >= lo && b->a_mean <= hi))'
        self.assertEqual(source.count(old), 1)
        source = source.replace(old, '(void)lo; (void)hi; if (0)')
        with tempfile.TemporaryDirectory() as directory:
            before = gust_sweep(build(directory, source), 0)
        self.assertIn((30, 3, 1, 0), before)
        self.assertIn((30, 3, -1, 0), before)

    def test_each_gate_is_load_bearing(self):
        source = RULE.read_text()
        with tempfile.TemporaryDirectory() as directory, tempfile.TemporaryDirectory() as base:
            original = build(base)
            for entry in MUTANTS:
                name, old, new, case = entry[:4]
                with self.subTest(mutant=name):
                    self.assertEqual(source.count(old), 1, name)
                    mutant = build(directory, source.replace(old, new))
                    if len(entry) == 5:
                        # This mutant blocks a real flight the original enables.
                        self.assertNotEqual(run(original, case)[0], 'GIVE_UP', name)
                        self.assertEqual(run(mutant, case)[0], 'GIVE_UP', name)
                        continue
                    if case is None:
                        # The veto's speed term: without it a fix lagging in
                        # boost from the pad holds the enable back a second.
                        case = 'kind=boost v=0 a=50 h0=0 imu=boost gps=1 glag=0 gpsh=0'
                        verdict, t_original, *_ = run(original, case)
                        self.assertEqual(verdict, 'RISING', name)
                        verdict, t_mutant, *_ = run(mutant, case)
                        self.assertGreater(t_mutant, t_original + 0.5, name)
                        continue
                    self.assertEqual(run(original, case)[0], 'GIVE_UP', name)
                    verdict = run(mutant, case)[0]
                    self.assertNotEqual(verdict, 'GIVE_UP', name)


if __name__ == '__main__':
    unittest.main()
