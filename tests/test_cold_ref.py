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
        self.fresh()

    def fresh(self):
        """An erased store and an empty backup domain."""
        self.store.unlink(missing_ok=True)
        self.store.with_name(self.store.name + '.bkp').unlink(missing_ok=True)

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
                self.fresh()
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

    # The operator's ABORT latch in the backup domain (2026-12-26, Rylan):
    # no cold boot may re-enable automatic deployment after a Stop, even when
    # ENDED never reaches flash. Each boot is a process; the TAMP backup
    # registers live in a file beside the store, so they survive a reset
    # unless fresh() or vbat=0 removes them (power lost without VBAT).

    def test_abort_then_power_loss_before_ended_refuses(self):
        v = self.boot('abort_unwritten')  # Launch (record 1), then the ABORT
        self.assertEqual(v['record']['state'], LAUNCHED)  # ENDED never landed
        self.assertEqual((v['latch'], v['cover']), (1, 2))
        run = self.notes('fly', 'profile=drogue', 'dur=10')
        v = parse(run.stdout)
        self.assertEqual((v['check'], v['cold'], v['admit'], v['resume']), (NONE, 0, 0, 0))
        self.assertIn('cold boot: operator ABORT latched; automatic deployment stays off',
                      run.stderr)
        # The flash record is brought into line: ENDED, by the same Stop reason.
        self.assertEqual(v['record']['state'], ENDED)
        self.assertIn('launch record ended: Stop or reset', run.stderr)
        self.assertEqual(v['latch'], 1)

    def test_abort_with_ended_written_refuses_on_both_paths(self):
        v = self.boot('abort')
        self.assertEqual((v['record']['state'], v['latch']), (ENDED, 1))
        v = self.boot('fly_only', 'profile=drogue', 'dur=10')
        self.assertEqual((v['check'], v['cold'], v['admit']), (NONE, 0, 0))
        # The ENDED record alone refuses too, with the latch lost (no VBAT);
        # the latch alone over a LAUNCHED record is the test above.
        self.fresh()
        self.boot('abort')
        v = self.boot('fly_only', 'profile=drogue', 'dur=10', 'vbat=0')
        self.assertEqual((v['check'], v['cold'], v['latch']), (NONE, 0, 0))

    def test_abort_during_the_launched_write_is_not_cleared_by_it(self):
        # The Stop lands after the store task saw the admission and while it
        # writes that flight's LAUNCHED: the write must not clear the latch.
        v = self.boot('abort_in_write')
        self.assertEqual((v['record']['state'], v['record']['seq']), (LAUNCHED, 1))
        self.assertEqual((v['latch'], v['cover']), (1, 1))
        v = self.boot('fly_only', 'profile=drogue', 'dur=10')
        self.assertEqual((v['check'], v['cold'], v['admit']), (NONE, 0, 0))

    def test_a_new_flight_after_an_old_abort_resumes_again(self):
        self.boot('abort_unwritten')
        run = self.notes('launch')  # the next flight's admitted Launch
        v = parse(run.stdout)
        self.assertEqual((v['record']['state'], v['record']['seq']), (LAUNCHED, 2))
        self.assertEqual((v['latch'], v['cover']), (0, 0))
        v = self.boot('fly', 'profile=drogue', 'dur=10')
        self.assertEqual((v['check'], v['cold']), (FALLING, 1))

    def test_an_eval_stop_during_the_write_still_clears_an_old_latch(self):
        # Follow-up 1: the estimator's eval stop between the admission
        # snapshot and the LAUNCHED write is no operator Stop; an older
        # flight's latch must not refuse this flight's resume.
        self.boot('abort_unwritten')
        v = self.boot('launch_eval')
        self.assertEqual((v['record']['state'], v['record']['seq']), (LAUNCHED, 2))
        self.assertEqual((v['latch'], v['cover']), (0, 0))
        v = self.boot('fly', 'profile=drogue', 'dur=10')
        self.assertEqual((v['check'], v['cold']), (FALLING, 1))

    def test_an_admission_between_two_reads_still_clears_the_latch(self):
        # Review L1: the epoch and the admission are one snapshot, so a Launch
        # admitted in between cannot leave the latch uncleared by its write.
        self.boot('abort_unwritten')
        v = self.boot('launch_preempt')
        self.assertEqual((v['record']['state'], v['record']['seq']), (LAUNCHED, 2))
        self.assertEqual((v['latch'], v['cover']), (0, 0))

    def test_a_stale_latch_never_blocks_a_later_record(self):
        # Bound to the record sequence: a latch covering only older records
        # (power lost between a new flight's write and its clear) is ignored.
        self.launched()
        v = self.boot('fly_only', 'profile=drogue', 'dur=10', 'latch=0')
        self.assertEqual((v['check'], v['cold'], v['latch']), (FALLING, 1, 1))
        self.fresh()
        self.launched()
        v = self.boot('fly_only', 'profile=drogue', 'dur=10', 'latch=1')
        self.assertEqual((v['check'], v['cold']), (NONE, 0))

    def test_the_latch_survives_resets_and_clears_only_at_a_new_flight(self):
        self.boot('abort_unwritten')
        for case, args in (('boot', ()), ('boot', ()), ('landed_only', ()),
                           ('postinit_only', ()), ('kalman_start', ()),
                           ('fly', ('profile=pad',)),
                           ('launch', ('fail=-1',))):
            with self.subTest(case=case, args=args):
                v = self.boot(case, *args)
                self.assertEqual((v['latch'], v['cover']), (1, 2))
        # A cold check that gives up (a stale latch, so the check runs) keeps it.
        self.fresh()
        self.launched()
        v = self.boot('fly', 'profile=pad', 'latch=0')
        self.assertEqual((v['check'], v['latch'], v['cover']), (GIVE_UP, 1, 0))
        # Only a new admitted flight's LAUNCHED write clears it.
        self.assertEqual(self.boot('launch')['latch'], 0)

    def test_a_stop_writes_ended_at_once_not_at_the_next_pass(self):
        # 2026-12-26 (Rylan): VBAT is not wired, so a full power loss clears
        # the latch; the Stop wakes the store task, whose ENDED write starts
        # at once instead of up to 100 ms later.
        v = self.boot('abort_wake')
        self.assertEqual(v['record']['state'], ENDED)
        self.assertEqual((v['ended_after'], v['stop_end']), (0, 1))

    def test_the_flight_is_open_for_pad_compaction_while_it_may_be_airborne(self):
        # Review S1: pad compaction asks cold_ref_flight_open().
        self.assertEqual(self.boot('boot')['open'], 0)               # no record
        self.assertEqual(self.boot('launch')['open'], 1)             # LAUNCHED
        self.assertEqual(self.boot('boot')['open'], 1)               # its cold check pending
        v = self.boot('fly', 'profile=drogue', 'dur=10')             # cold-resumed, then landed
        self.assertEqual((v['record']['state'], v['open']), (ENDED, 1))
        self.assertEqual(self.boot('boot')['open'], 0)               # ended: the pad again

    def test_a_refused_cold_boot_stays_open_until_postinit(self):
        # Follow-up 2: a refused airborne cold boot ends the record, but the
        # vehicle may still be in the air: no pad reserve until Postinit.
        self.boot('launch')
        v = self.boot('fly_only', 'dur=40')
        self.assertEqual((v['check'], v['record']['state'], v['open']), (GIVE_UP, ENDED, 1))
        self.boot('launch')
        v = self.boot('fly_only', 'dur=40', 'postinit=39')
        self.assertEqual((v['check'], v['record']['state'], v['open']), (GIVE_UP, ENDED, 0))
        self.boot('abort_in_write')  # the ABORT latch refuses the next boot
        v = self.boot('fly_only', 'dur=1')
        self.assertEqual((v['record']['state'], v['open']), (ENDED, 1))

    def test_the_stop_timing_never_carries_into_a_later_flight(self):
        # Review L2: a Stop with no LAUNCHED record, then a new flight ended
        # by a reset (not a Stop): g_cold_ref_stop_end_ms stays unset.
        v = self.boot('stale_stop')
        self.assertEqual(v['record']['state'], ENDED)
        self.assertEqual(v['stop_end'], 0)

    def test_a_stop_skips_an_earlier_retry_wait(self):
        # Landed's ENDED was refused and waits 1 s to retry; the Stop's first
        # try is immediate all the same.
        v = self.boot('abort_wake_retry')
        self.assertEqual(v['record']['state'], ENDED)
        self.assertEqual(v['ended_after'], 0)

    # The station's Aborted (2026-12-26, Rylan): the FC's own post-boot GET
    # of the managed FLIGHT_STATE brings it, with the station's original
    # stamp; refuse-only, never waited for, never revoking an enable.

    def test_station_aborted_after_the_launch_refuses(self):
        self.launched()
        run = self.notes('fly_only', 'profile=drogue', 'dur=10', f'aborted={NOW + 5000}',
                         'aborted_at=0.5')
        v = parse(run.stdout)
        self.assertEqual((v['check'], v['cold'], v['resume']), (GIVE_UP, 0, 0))
        self.assertIn("cold boot: station shows the operator's ABORT after this Launch", run.stderr)

    def test_station_aborted_before_the_launch_is_ignored(self):
        self.launched()
        v = self.boot('fly_only', 'profile=drogue', 'dur=10', f'aborted={NOW - 60000}',
                      'aborted_at=0.5')
        self.assertEqual((v['check'], v['cold']), (FALLING, 1))
        # Within the slack the record's own time trails the admission by, it counts.
        self.fresh()
        self.launched()
        v = self.boot('fly_only', 'profile=drogue', 'dur=10', f'aborted={NOW - 1000}',
                      'aborted_at=0.5')
        self.assertEqual((v['check'], v['cold']), (GIVE_UP, 0))

    def test_an_older_replay_never_replaces_a_later_aborted(self):
        # Final review L2a: the latest stamp is kept, not the last arrival.
        self.launched()
        v = self.boot('fly_only', 'profile=drogue', 'dur=10', f'aborted={NOW + 5000}',
                      f'aborted2={NOW - 60000}', 'aborted_at=0.5')
        self.assertEqual((v['check'], v['cold']), (GIVE_UP, 0))

    def test_no_station_reply_has_no_effect(self):
        self.launched()
        base = self.boot('fly_only', 'profile=drogue', 'dur=10')
        self.assertEqual((base['check'], base['cold']), (FALLING, 1))

    def test_a_late_station_aborted_never_revokes_an_enable(self):
        self.launched()
        v = self.boot('fly_only', 'profile=drogue', 'dur=10', f'aborted={NOW + 5000}',
                      'aborted_at=9.5')
        self.assertEqual((v['check'], v['cold'], v['admitted']), (FALLING, 1, 1))
        self.assertEqual(v['flight'], APOGEE)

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
        self.fresh()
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
                self.fresh()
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
                self.fresh()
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
                self.fresh()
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



class StationAbortedIngressTests(unittest.TestCase):
    """flight_state_cache.c's FLIGHT_STATE callback hands a station Aborted
    (15) to cold_ref.c before the frozen persist_update, with the manual
    Stop's sender check (GS or RRLS) and no 15 s freshness gate. The real
    board_recovery_transport.c checks run against a modelled network clock;
    only the SDK sender match and the store edges are stubbed."""

    def test_an_old_aborted_still_reaches_the_cold_check_and_a_stranger_never(self):
        from router_lifecycle_fixture import function
        from network_stamp_model import header, model
        cache = (SRC / 'flight_state_cache.c').read_text()
        transport = (SRC / 'board_recovery_transport.c').read_text()
        code = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
typedef int SedsResult;
typedef struct SedsRouter SedsRouter;
struct SedsRouter { int unused; };
enum { SEDS_OK = 0, SEDS_HANDLER_ERROR = -9, SEDS_DT_FLIGHT_STATE = 3 };
typedef struct { unsigned ty; const char *sender; size_t sender_len; uint64_t timestamp;
                 const uint8_t *payload; size_t payload_len; uint16_t time_epoch; } SedsPacketView;
typedef enum { LAUNCHCORE_PERSIST_OK = 0 } launchcore_persist_status_t;
#define FLIGHT_STATE_PERSIST_KEY 1u
""" + header() + r"""
static uint64_t now_ms = 1767000100000ULL;
""" + model('now_ms', storage='static') + r"""
static SedsRouter router;
static SedsRouter *recovery_router = &router, *g_cache_router = &router;
static volatile uint32_t g_flight_state_cache_errors, g_reliable_refusal_count,
    g_flight_state_writes_out_of_order, g_flight_state_retired_received,
    g_flight_state_cache_value, g_flight_state_cache_updates, g_flight_state_cache_writes;
static bool g_has_value, g_network_value_seen, g_persist_ready = true;
static uint8_t g_persisted_state = 0xFF;
static unsigned hooks; static uint64_t hook_stamp;
/* The SDK's station match: the name itself (aliases are the SDK's test). */
static bool seds_router_sender_matches_station(SedsRouter *r, const char *s, size_t n,
                                               const char *o, size_t on)
{ (void)r; return s && n == on && !memcmp(s, o, n); }
static bool persistent_store_controls_ready(void) { return true; }
static bool board_recovery_floor_is_healthy(void) { return true; }
static bool board_recovery_floor_active(void) { return true; }   /* the recovery floor is set */
static bool board_recovery_command_time_allowed(uint64_t key) { return key != 0U; }
static int network_flight_state(uint8_t v) { return v <= 16U ? v : -1; }
static SedsResult clear_managed_cache(void) { return SEDS_OK; }
static bool flight_state_cache_order(const SedsPacketView *p, bool r) { (void)p; (void)r; return false; }
static SedsResult flight_state_cache_apply_network_update(const SedsPacketView *p) { (void)p; return SEDS_OK; }
static launchcore_persist_status_t persistent_store_set(uint32_t k, const void *v, size_t n)
{ (void)k; (void)v; (void)n; return LAUNCHCORE_PERSIST_OK; }
static void cold_ref_station_aborted(uint16_t e, uint64_t s) { (void)e; ++hooks; hook_stamp = s; }
uint8_t board_recovery_managed_update_allowed(const SedsPacketView *packet);
""" + "\n".join(function(transport, n) for n in (
            'authorized_owner', 'authorized_primary', 'board_recovery_manual_stop_source_allowed',
            'board_recovery_stamp_fresh', 'board_recovery_command_is_stale',
            'board_recovery_managed_update_allowed')) + "\n" + \
            function(cache, 'persist_update') + "\n" + function(cache, 'station_update') + r"""
int main(void) {
  uint8_t v = 15U;
  /* The station's Aborted 20 s ago: a reply to the FC's GET keeps that stamp. */
  SedsPacketView p = { SEDS_DT_FLIGHT_STATE, "GS", 2, now_ms - 20000U, &v, 1, 0 };
  assert(!board_recovery_managed_update_allowed(&p));          /* too old for persist_update */
  assert(station_update(&p, NULL) == SEDS_OK && hooks == 1U && hook_stamp == now_ms - 20000U);
  assert(g_flight_state_cache_value == 0U);                    /* and not applied there */
  p.sender = "RRLS"; p.sender_len = 4;                          /* the RRLS, fresh */
  p.timestamp = now_ms - 1000U;
  assert(station_update(&p, NULL) == SEDS_OK && hooks == 2U && g_flight_state_cache_value == 15U);
  p.sender = "XX"; p.sender_len = 2;                            /* any other sender */
  assert(station_update(&p, NULL) == SEDS_OK && hooks == 2U);
  p.sender = "GS"; p.sender_len = 2; v = 1U;                    /* another state */
  assert(station_update(&p, NULL) == SEDS_OK && hooks == 2U);
  return 0;
}
"""
        with tempfile.TemporaryDirectory() as d:
            exe = Path(d) / 'ingress'
            build = subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                                    '-Wno-unused-function', '-fsanitize=address,undefined',
                                    '-x', 'c', '-', '-o', str(exe)],
                                   input=code, text=True, capture_output=True)
            self.assertEqual(build.returncode, 0, build.stderr)
            run = subprocess.run([str(exe)], capture_output=True, text=True)
            self.assertEqual(run.returncode, 0, run.stderr)

    def test_the_callback_is_registered_and_the_frozen_function_untouched(self):
        cache = (SRC / 'flight_state_cache.c').read_text()
        self.assertIn('SEDS_DT_FLIGHT_STATE, station_update, NULL);', cache)
        body = cache[cache.index('static SedsResult persist_update(const SedsPacketView *packet, void *user)\n{'):]
        body = body[:body.index('\n}\n')]
        self.assertNotIn('cold_ref_station_aborted', body)
        cold = (SRC / 'cold_ref.c').read_text()
        self.assertRegex(cold, r'\nvoid cold_ref_station_aborted\(uint16_t time_epoch, uint64_t stamp_ms\)\n\{')
        # Read only by enable(); nothing after an enable consults it.
        self.assertEqual(cold.count('station_aborted ||'), 1)


class AbortLatchSourceTests(unittest.TestCase):
    """Where the backup-domain ABORT latch is set and cleared (cold_ref.c,
    fc_recovery_owner.c; docs/watchdog.md "The ABORT latch")."""

    def test_set_first_in_the_stop_setter_under_the_irq_mask(self):
        owner = (SRC / 'fc_recovery_owner.c').read_text()
        body = owner[owner.index('void fc_recovery_manual_stop_original_utc('):]
        body = body[:body.index('\n}\n')]
        self.assertEqual(body.count('cold_ref_stop_latch_locked();'), 1)
        self.assertLess(body.index('__disable_irq();'), body.index('cold_ref_stop_latch_locked();'))
        self.assertLess(body.index('cold_ref_stop_latch_locked();'),
                        body.index('fc_watchdog_hold_for_operator_reset()'))
        self.assertLess(body.index('cold_ref_stop_latch_locked();'), body.index('advance_epoch();'))
        # Nowhere else in the FC sets or clears it.
        for path in sorted(SRC.glob('*.c')):
            text = path.read_text(errors='replace')
            if path.name not in ('cold_ref.c', 'fc_recovery_owner.c'):
                self.assertNotIn('cold_ref_stop_latch_locked', text, path.name)
                self.assertNotRegex(text, r'TAMP->BKP\d+R', path.name)

    def test_stop_wakes_the_store_task_after_the_mask_without_flash_work(self):
        owner = (SRC / 'fc_recovery_owner.c').read_text()
        body = owner[owner.index('void fc_recovery_manual_stop_original_utc('):]
        body = body[:body.index('\n}\n')]
        self.assertEqual(body.count('cold_ref_stop_wake();'), 1)
        self.assertLess(body.rindex('__set_PRIMASK(mask);'), body.index('cold_ref_stop_wake();'))
        self.assertNotIn('persistent_store', body)
        cold = (SRC / 'cold_ref.c').read_text()
        wake = cold[cold.index('void cold_ref_stop_wake(void)'):]
        wake = wake[:wake.index('\n}\n')]
        self.assertNotRegex(wake, r'persistent_store|write_record|__disable_irq')
        self.assertIn('tx_event_flags_set(&wake', wake)

    def test_write_access_before_every_backup_register_access(self):
        cold = (SRC / 'cold_ref.c').read_text()
        for name in ('void cold_ref_stop_latch_locked(', 'static bool stop_latched(',
                     'static void stop_latch_new_flight('):
            with self.subTest(function=name):
                body = cold[cold.index(name):]
                body = body[:body.index('\n}\n')]
                self.assertLess(body.index('backup_access();'), body.index('TAMP->'))
        access = cold[cold.index('static inline void backup_access('):]
        access = access[:access.index('\n}\n')]
        self.assertIn('PWR->DBPCR |= PWR_DBPCR_DBP;', access)
        self.assertIn('RCC->APB3ENR |= RCC_APB3ENR_RTCAPBEN;', access)

    def test_one_clear_point_a_new_flights_launched_write(self):
        cold = (SRC / 'cold_ref.c').read_text()
        self.assertEqual(len(re.findall(r'TAMP->BKP30R = 0U', cold)), 1)
        self.assertEqual(cold.count('stop_latch_new_flight(admitted_epoch);'), 1)
        service = cold[cold.index('void cold_ref_service(void)'):]
        write = service.index('written = write_record(&r);')
        clear = service.index('stop_latch_new_flight(admitted_epoch);')
        self.assertLess(service.index('const uint32_t admitted_epoch = fc_recovery_epoch();'),
                        service.index('const bool admitted = fc_recovery_flight_is_admitted();'))
        self.assertLess(write, clear)
        self.assertLess(clear - service.index('if (written) {', write), 300)
        sim = cold[cold.index('static void sim_exercise_write(void)'):]
        sim = sim[:sim.index('\n}\n')]
        self.assertNotIn('stop_latch', sim)


if __name__ == '__main__':
    unittest.main()
