"""The launch record and the cold-boot glue (Core/Src/cold_ref_record.c,
Core/Src/cold_ref.c; docs/watchdog.md "Cold boot in the air").

The record tests run the real encoder/decoder. The glue tests run the real
cold_ref.c, cold_boot_rule.c and baro_reference.c on the host
(tests/cold_boot/glue.c), one boot per process with the store kept in a
file, so a sequence of boots is a sequence of processes. Only the RTOS, HAL,
flight-state and store edges are stubbed (tests/cold_boot/stub).
"""
from pathlib import Path
import ctypes
import re
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'Core/Src'
LAUNCHED, ENDED = 1, 2
F_TIME, F_GPS, F_PAD, F_BARO = 1, 2, 4, 8
NONE, PENDING, RISING, FALLING, GIVE_UP = 0, 1, 2, 3, 4
STARTUP, LAUNCH, APOGEE, LANDED = 0, 3, 6, 9
DAY_MS = 24 * 3600 * 1000
NOW = 1767000000000


class Record(ctypes.Structure):
    _fields_ = [('state', ctypes.c_uint8), ('flags', ctypes.c_uint8), ('seq', ctypes.c_uint32),
                ('epoch', ctypes.c_uint32), ('unix_ms', ctypes.c_uint64), ('p0_pa', ctypes.c_float),
                ('p0_alt_m', ctypes.c_float), ('gps_ground_m', ctypes.c_float),
                ('pad_lat', ctypes.c_float), ('pad_lon', ctypes.c_float)]


class ColdRefRecordTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.TemporaryDirectory()
        lib = Path(cls.dir.name) / 'record.so'
        subprocess.run(['cc', '-std=gnu11', '-O2', '-Wall', '-Wextra', '-Werror', '-shared', '-fPIC',
                        '-I', str(ROOT / 'Core/Inc'), str(SRC / 'cold_ref_record.c'), '-o', str(lib)],
                       check=True)
        cls.lib = ctypes.CDLL(str(lib))
        cls.lib.cold_ref_decode.restype = ctypes.c_bool
        cls.lib.cold_ref_enabling.restype = ctypes.c_bool
        cls.lib.cold_ref_recent.restype = ctypes.c_bool
        cls.lib.cold_ref_recent.argtypes = [ctypes.POINTER(Record), ctypes.c_uint64]
        cls.lib.cold_ref_decode.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.POINTER(Record)]

    @classmethod
    def tearDownClass(cls):
        cls.dir.cleanup()

    def encode(self, r):
        out = ctypes.create_string_buffer(48)
        self.lib.cold_ref_encode(ctypes.byref(r), out)
        return bytearray(out.raw)

    def decode(self, raw):
        r = Record()
        ok = self.lib.cold_ref_decode(bytes(raw), len(raw), ctypes.byref(r))
        return ok, r

    def sample(self, **kw):
        values = dict(state=LAUNCHED, flags=F_TIME | F_GPS | F_PAD | F_BARO, seq=5, epoch=9,
                      unix_ms=NOW, p0_pa=91000.0, p0_alt_m=870.0, gps_ground_m=180.0,
                      pad_lat=43.0, pad_lon=-78.8)
        values.update(kw)
        return Record(**values)

    def test_roundtrip_and_layout(self):
        raw = self.encode(self.sample())
        self.assertEqual(raw[0:4], bytes([1, 0, 48, 0]))
        self.assertEqual(raw[4], LAUNCHED)
        self.assertEqual(int.from_bytes(raw[8:12], 'little'), 5)
        self.assertEqual(int.from_bytes(raw[16:24], 'little'), NOW)
        ok, r = self.decode(raw)
        self.assertTrue(ok)
        self.assertEqual((r.state, r.flags, r.seq, r.epoch, r.unix_ms), (LAUNCHED, 15, 5, 9, NOW))
        self.assertEqual(r.p0_pa, 91000.0)
        self.assertTrue(self.lib.cold_ref_enabling(ctypes.byref(r)))

    def test_damage_is_no_record(self):
        raw = self.encode(self.sample())
        for i in range(48):
            for bit in (0, 7):
                bad = bytearray(raw)
                bad[i] ^= 1 << bit
                with self.subTest(byte=i, bit=bit):
                    self.assertFalse(self.decode(bad)[0])
        self.assertFalse(self.decode(raw[:47])[0])
        self.assertFalse(self.decode(raw + b'\0')[0])
        self.assertFalse(self.decode(bytes(48))[0])
        self.assertFalse(self.decode(b'\xff' * 48)[0])  # erased flash

    def test_unknown_state_and_version_refused(self):
        for state in (0, 3, 255):
            with self.subTest(state=state):
                self.assertFalse(self.decode(self.encode(self.sample(state=state)))[0])

    def test_implausible_values_drop_their_flag(self):
        for kw, flag in [(dict(p0_pa=29999.0), F_BARO), (dict(p0_pa=110001.0), F_BARO),
                         (dict(p0_pa=float('nan')), F_BARO), (dict(unix_ms=0), F_TIME),
                         (dict(gps_ground_m=float('inf')), F_GPS), (dict(pad_lat=91.0), F_PAD)]:
            with self.subTest(kw=kw):
                ok, r = self.decode(self.encode(self.sample(**kw)))
                self.assertTrue(ok)
                self.assertFalse(r.flags & flag)
        ok, r = self.decode(self.encode(self.sample(p0_pa=float('nan'))))
        self.assertFalse(self.lib.cold_ref_enabling(ctypes.byref(r)))

    def test_enabling_needs_launched_and_baro(self):
        for kw, expected in [({}, True), (dict(state=ENDED), False), (dict(flags=F_TIME | F_GPS | F_PAD), False),
                             (dict(flags=F_BARO), True)]:
            with self.subTest(kw=kw):
                r = self.sample(**kw)
                self.assertEqual(self.lib.cold_ref_enabling(ctypes.byref(r)), expected)

    def test_recent_window(self):
        r = self.sample()
        recent = lambda now: self.lib.cold_ref_recent(ctypes.byref(r), now)
        self.assertTrue(recent(NOW))
        self.assertTrue(recent(NOW + DAY_MS))
        self.assertFalse(recent(NOW + DAY_MS + 1))
        self.assertTrue(recent(NOW - 59000))
        self.assertTrue(recent(NOW - 60000))
        self.assertFalse(recent(NOW - 61000))
        self.assertFalse(recent(0))  # no locked network time
        r.flags = F_BARO
        self.assertFalse(recent(NOW))  # written without time
        r.flags = 15
        r.unix_ms = 0
        self.assertFalse(recent(NOW))


GLUE_SOURCES = ['tests/cold_boot/glue.c', 'Core/Src/cold_ref.c', 'Core/Src/cold_ref_record.c',
                'Core/Src/cold_boot_rule.c', 'Core/Src/baro_reference.c']


def parse(out):
    values = {}
    for line in out.splitlines():
        if line.startswith('record none'):
            values['record'] = None
        elif line.startswith('record '):
            values['record'] = {k: float(v) for k, v in re.findall(r'(\w+)=(-?[\d.]+)', line[7:])}
        elif line.startswith('check='):
            values.update({k: float(v) for k, v in re.findall(r'(\w+)=(-?[\d.]+)', line)})
    return values


class ColdRefGlueTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.TemporaryDirectory()
        cls.exe = Path(cls.dir.name) / 'glue'
        result = subprocess.run(['cc', '-std=gnu11', '-O1', '-Wall', '-Wextra', '-Werror',
                                 '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                                 '-DTELEMETRY_ENABLED', '-I', str(ROOT / 'tests/cold_boot/stub'),
                                 '-I', str(ROOT / 'Core/Inc')] + [str(ROOT / s) for s in GLUE_SOURCES] +
                                ['-o', str(cls.exe), '-lm'], capture_output=True, text=True)
        assert result.returncode == 0, result.stderr

    @classmethod
    def tearDownClass(cls):
        cls.dir.cleanup()

    def setUp(self):
        self.store = Path(self.dir.name) / f'store-{self.id().rsplit(".", 1)[-1]}'
        self.store.unlink(missing_ok=True)

    def boot(self, case, *args):
        out = subprocess.run([str(self.exe), str(self.store), case, *args], capture_output=True,
                             text=True, timeout=120, check=True).stdout
        return parse(out)

    def launched(self):
        v = self.boot('launch')
        self.assertEqual(v['writes'], 1)
        self.assertEqual(v['record']['state'], LAUNCHED)
        return v

    def test_admitted_launch_writes_one_record(self):
        # A station-admitted Launch, HITL included (msg453).
        v = self.launched()
        r = v['record']
        self.assertEqual((r['flags'], r['seq'], r['epoch'], r['unix']), (15, 1, 7, NOW))
        self.assertEqual((r['p0'], r['ground'], r['lat']), (91000.0, 180.0, 43.0))

    def test_unadmitted_start_writes_nothing(self):
        # Operator Kalman start (the HITL KF evaluation), FAKESTATION, internal.
        v = self.boot('kalman_start')
        self.assertEqual(v['writes'], 0)
        self.assertIsNone(v['record'])

    def test_each_admitted_flight_writes_the_next_sequence(self):
        v = self.boot('new_flight')
        self.assertEqual(v['writes'], 2)
        self.assertEqual(v['record']['seq'], 2)

    def test_store_failures_retry_then_stop(self):
        v = self.boot('launch', 'fail=3')
        self.assertEqual((v['writes'], v['errors']), (1, 3))
        v = self.boot('launch', 'fail=-1')
        self.assertEqual((v['writes'], v['errors']), (0, 10))

    def test_landed_and_postinit_end_the_record(self):
        for case in ('landed', 'postinit'):
            with self.subTest(case=case):
                self.store.unlink(missing_ok=True)
                v = self.boot(case)
                self.assertEqual(v['writes'], 2)
                self.assertEqual(v['record']['state'], ENDED)
                self.assertEqual(v['record']['p0'], 91000.0)

    def notes(self, case, *args):
        return subprocess.run([str(self.exe), str(self.store), case, *args], capture_output=True,
                              text=True, timeout=120, check=True)

    def test_operator_abort_ends_the_record(self):
        # Review 2026-12-26 (3): a Stop/ABORT latches manual_stop and a new
        # flight; the record ends, so a later brownout is not armed.
        v = self.boot('abort')
        self.assertEqual(v['writes'], 2)
        self.assertEqual(v['record']['state'], ENDED)
        v = self.boot('fly', 'profile=drogue', 'dur=8')
        self.assertEqual((v['check'], v['cold'], v['admit']), (NONE, 0, 0))

    def test_ended_retry_is_rate_limited(self):
        run = self.notes('end_retry')
        sets = int(re.search(r'sets=(\d+)', run.stdout).group(1))
        self.assertEqual(sets, 1 + 5)  # LAUNCHED, then one try per 11 passes
        self.assertEqual(parse(run.stdout)['record']['state'], ENDED)

    def test_station_sees_the_record(self):
        # Review 2026-12-26 (6, 7): one critical message per boot, write and
        # end, naming the flags, and the reason when no cold resume is
        # possible this flight.
        err = self.notes('launch').stderr
        self.assertIn('launch record at boot: none', err)
        self.assertIn('launch record written: time baro gps pad', err)
        err = self.notes('landed', 'unix=0').stderr
        self.assertIn('launch record at boot: LAUNCHED time baro gps pad', err)
        self.assertIn('launch record ended: landed', err)
        self.store.unlink()
        err = self.notes('launch', 'unix=0').stderr
        self.assertIn('launch record written: NO-TIME baro gps pad (no locked network time', err)
        err = self.notes('abort').stderr
        self.assertIn('launch record ended: Stop or reset', err)
        err = self.notes('launch', 'fail=-1').stderr
        self.assertIn('launch record not written', err)

    def test_h1_hitl_launch_then_bench_power_cycle_never_enables(self):
        # msg453: a HITL Launch writes; the bench power cycle afterwards must
        # not enable, and gives up at 30 s, ending the record.
        self.launched()
        v = self.boot('fly', 'profile=pad')
        self.assertEqual((v['check'], v['cold'], v['resume'], v['admit']), (GIVE_UP, 0, 0, 0))
        self.assertEqual(v['record']['state'], ENDED)
        self.assertEqual(v['conf'], 0)
        # Next boot: nothing armed.
        v = self.boot('fly', 'profile=pad')
        self.assertEqual((v['check'], v['writes'], v['admit']), (NONE, 0, 0))

    def test_cold_boot_falling_enables_and_continues_the_flight(self):
        self.launched()
        v = self.boot('fly_only', 'profile=drogue', 'dur=10')
        self.assertEqual(v['check'], FALLING)
        self.assertEqual(v['flight'], APOGEE)
        self.assertEqual((v['ref'], v['zero'], v['frozen']), (91000.0, 91000.0, 1))
        self.assertEqual((v['cold'], v['admitted'], v['admit'], v['retire']), (1, 1, 1, 1))
        self.assertEqual((v['descent'], v['resume'], v['keep']), (1, 1, 1))
        self.assertEqual(v['conf'], 2)  # Launch_Requested only
        self.assertAlmostEqual(v['vel'], -25.0, delta=2.0)
        self.assertGreater(v['alt'], 700.0)
        # The resumed flight writes no new LAUNCHED record; landing ends it.
        self.assertEqual(v['writes'], 0)
        self.assertEqual(v['record']['state'], LAUNCHED)

    def test_main_at_once_at_or_below_the_main_height(self):
        # msg457: falling at or below REEF_TARGET_ALT (457.2 m) at the enable,
        # whether the boot was below it or reached it during the check.
        for profile, expected in (('low', 1), ('reach', 1), ('above', 0), ('drogue', 0)):
            with self.subTest(profile=profile):
                self.store.unlink(missing_ok=True)
                self.launched()
                v = self.boot('fly_only', f'profile={profile}', 'dur=10')
                self.assertEqual((v['check'], v['flight'], v['mainnow']), (FALLING, APOGEE, expected))
                self.assertEqual(v['alt'] <= 457.2, bool(expected))
        self.store.unlink(missing_ok=True)
        self.launched()
        v = self.boot('fly_only', 'profile=boost', 'dur=8')  # rising: never
        self.assertEqual((v['check'], v['mainnow']), (RISING, 0))

    def test_cold_boot_rising_enables_coast(self):
        self.launched()
        v = self.boot('fly_only', 'profile=boost', 'dur=8')
        self.assertEqual((v['check'], v['flight'], v['cold']), (RISING, 5, 1))
        self.assertGreater(v['vel'], 50.0)

    def test_landing_after_a_cold_resume_ends_the_record(self):
        self.launched()
        v = self.boot('fly', 'profile=drogue', 'dur=10')
        self.assertEqual((v['check'], v['writes']), (FALLING, 1))
        self.assertEqual(v['record']['state'], ENDED)
        v = self.boot('boot')
        self.assertEqual(v['check'], NONE)

    def test_refusals_at_arm(self):
        cases = {
            'watchdog reset': ['reset=iwdg'],
            'watchdog resume already ran': ['resumed=1'],
            'actuation held': ['actuate=0'],
        }
        for name, args in cases.items():
            with self.subTest(case=name):
                self.store.unlink(missing_ok=True)
                self.launched()
                v = self.boot('fly_only', 'profile=drogue', 'dur=10', *args)
                self.assertEqual((v['check'], v['cold'], v['admit'], v['resume']), (NONE, 0, 0, 0))
                self.assertEqual(v['record']['state'], LAUNCHED)
                self.assertEqual(v['writes'], 0)

    def test_no_record_or_damaged_store_never_arms(self):
        v = self.boot('fly_only', 'profile=drogue', 'dur=10')
        self.assertEqual((v['check'], v['errors']), (NONE, 0))
        self.store.write_bytes(b'X')
        v = self.boot('fly_only', 'profile=drogue', 'dur=10')
        self.assertEqual((v['check'], v['errors']), (NONE, 1))
        self.store.write_bytes(bytes(48))
        v = self.boot('fly_only', 'profile=drogue', 'dur=10')
        self.assertEqual((v['check'], v['errors']), (NONE, 1))

    def test_a_hold_refusing_the_admission_gives_up(self):
        self.launched()
        v = self.boot('fly', 'profile=drogue', 'dur=10', 'refuse=1')
        self.assertEqual((v['check'], v['cold'], v['resume'], v['conf']), (GIVE_UP, 0, 0, 0))
        self.assertEqual(v['flight'], STARTUP)
        self.assertEqual(v['record']['state'], ENDED)

    def test_no_or_old_time_never_enables(self):
        for unix in (0, NOW + DAY_MS + 1, NOW - 61000):
            with self.subTest(unix=unix):
                self.store.unlink(missing_ok=True)
                self.launched()
                v = self.boot('fly', 'profile=drogue', f'unix={unix}')
                self.assertEqual((v['check'], v['why'], v['cold']), (GIVE_UP, 7, 0))
                self.assertEqual(v['record']['state'], ENDED)

    def test_postinit_cancels_the_check_and_ends_the_record(self):
        self.launched()
        v = self.boot('fly', 'profile=drogue', 'postinit=2')
        self.assertEqual((v['check'], v['cold'], v['admit']), (NONE, 0, 0))
        self.assertEqual(v['record']['state'], ENDED)

    def test_watchdog_resumed_flight_does_not_rewrite(self):
        self.launched()
        v = self.boot('launch', 'resumed=1')
        self.assertEqual(v['writes'], 0)
        self.assertEqual(v['record']['seq'], 1)


if __name__ == '__main__':
    unittest.main()
