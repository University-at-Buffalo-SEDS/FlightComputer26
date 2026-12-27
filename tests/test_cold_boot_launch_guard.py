"""Launch is not changed (2026-12-10): the cold-boot resume (cold_ref.c)
adds no code to the Launch path. Each function below is byte-identical to
FC dev 666fa71e, the commit the cold-boot work started from: the station
Launch's admission and entry, the flight-state store's own writes, the
barometer's tracking and freeze, and the estimator's phase detection.

A change to any of them needs Rylan's approval first; then update the hash
here in the same commit and say so in its message.
"""
from pathlib import Path
import hashlib
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]

FROZEN = [
    ('Core/Src/control_thread.c', 'static inline void enter_launch(bool noconfirm)', 'a722e5b13474b525e2a732debdce1c31309a9c29fbf0c7e3cca0b2e3eeb14e46'),
    ('Core/Src/control_thread.c', 'static inline void process_action(fc_msg cmd, bool internal)', '23bc99bfee8391313ba8779e22232764d48eb0c5d2cd1bc5970330dc7bb28ec8'),
    ('Core/Src/control_thread.c', 'static inline void decode_flight_message(', '6b4b9125b2289e7d329b799989ed630419b12c46eb34ec299635e711c0dbc4dc'),
    ('Core/Src/fc_recovery_owner.c', 'bool fc_recovery_admit_new_flight(bool internal)', '0e0198dd863d70635f6151384945f8baa66d9e696cfb7c72febe55e634bf1794'),
    ('Core/Src/flight_state_cache.c', 'static SedsResult persist_update(const SedsPacketView *packet, void *user)\n{', 'f918cfd2d7c748847bdafdd5e867a22922a57057d4ea56f3ff57dba7aaa36406'),
    ('Core/Src/barometer.c', 'float baro_track_alt(float pressure, bool on_pad) {', '14e5af9eb88096c9195b483bc8e1bfe9d2902934b642de1e77a717bcf5b96f82'),
    ('Core/Src/baro_reference.c', 'float baro_ref_update(float p, uint32_t now, bool on_pad)', '30937de608efdcc4a557b253bf1c041c12dbbfca2da1d2835d6f5f4ecea0d043'),
    ('Core/Src/estimator_thread.c', 'static inline void detect_boost(fu32 mode)', '8bcd614de63a87a7610bb1c6ae11ef27e49b023699761e92ab7e9872466715f3'),
    ('Core/Src/estimator_thread.c', 'static inline void detect_ascent(fu32 mode)', '9d6f1a6856409857b60818d272102beb178e01c6bc75f109bcccd15a515d4bfe'),
    ('Core/Src/estimator_thread.c', 'static inline void detect_coast(fu32 mode)', '9c7c72d573da5aa0c78ae7c5a462df5ecbd40964b40f5c6274f601d6e6fe089c'),
    ('Core/Src/estimator_thread.c', 'static inline void detect_apogee(fu32 mode)', '6596de00680eb6f5bdbf220b7a4795d4763a13decebbdf57d7f5a7d06161ac06'),
    ('Core/Src/estimator_thread.c', 'static inline void detect_descent(fu32 mode)', 'ed6d5cfe101a8f4d7ad75345578e60eec4d278ee05bded60e06c2cec3943c364'),
    ('Core/Src/estimator_thread.c', 'static inline void detect_reefing(fu32 mode)', 'dcc2b8cf544acfd81625eff0c4c469508d4ec9725b4df67595ba45fb00b36bad'),
    ('Core/Src/estimator_thread.c', 'static inline void detect_landed(fu32 mode)', '8a1cc4855c2b3bc455d273304aea2d83afb4ba5ef0b6e5dab18c5dbb566485e5'),
]


def extract(source, signature):
    start = source.index(signature)
    end = source.index('{', start) + 1
    depth = 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


class LaunchPathFrozenTests(unittest.TestCase):
    def test_the_registered_flight_state_callback_ends_in_the_frozen_one(self):
        # persist_update is frozen; the callback registered for FLIGHT_STATE is
        # station_update, which must end in it and return nothing else.
        cache = (ROOT / 'Core/Src/flight_state_cache.c').read_text()
        body = extract(cache, 'static SedsResult station_update(const SedsPacketView *packet, void *user)')
        statements = [line.strip() for line in body.splitlines() if line.strip()]
        self.assertEqual(statements[-2:], ['return persist_update(packet, user);', '}'])
        self.assertEqual(body.count('return'), 1)
        registrations = re.findall(r'seds_router_on_network_variable_update\(\s*router,\s*'
                                   r'SEDS_DT_FLIGHT_STATE,\s*(\w+),', cache)
        self.assertEqual(registrations, ['station_update'])

    def test_launch_path_byte_identical(self):
        for path, signature, digest in FROZEN:
            with self.subTest(function=signature):
                source = (ROOT / path).read_text()
                self.assertEqual(source.count(signature), 1)
                body = extract(source, signature)
                self.assertEqual(hashlib.sha256(body.encode()).hexdigest(), digest)

    def test_barometer_freezes_where_it_did(self):
        source = (ROOT / 'Core/Src/sensor_dma.c').read_text()
        self.assertEqual(source.count('baro_track_alt('), 1)
        self.assertIn('buf->alt = baro_track_alt(buf->prs, current() < Launch);', source)

    def test_cold_resume_code_is_gated_on_the_cold_resume(self):
        # The estimator's additions act only after a cold resume enabled.
        source = (ROOT / 'Core/Src/estimator_thread.c').read_text()
        uses = [line.strip() for line in source.splitlines() if 'g_fc_cold_resumed' in line]
        self.assertEqual(uses, [
            'FC_RESUME_REGION(g_fc_cold_resumed),',  # kept across a watchdog restart
            'if (g_fc_cold_resumed && cold_history < STATE_HISTORY) {',
            'return g_fc_cold_resumed && current() < Apogee;',  # cold_coast(): no IMU input
            'if (g_fc_cold_resumed) return;',
            'g_fc_cold_resumed = 0U; /* the next flight is a station Launch\'s */',
        ])
        main_now = [line.strip() for line in source.splitlines() if 'g_fc_cold_main_now' in line]
        self.assertEqual(main_now, ['if (g_fc_cold_main_now) {', 'g_fc_cold_main_now = 0U;',
                                    'g_fc_cold_main_now = 0U;'])
        # Only cold_ref.c sets it, and only inside enable().
        for path in (ROOT / 'Core/Src').glob('*.c'):
            text = path.read_text()
            sets = re.findall(r'g_fc_cold_resumed\s*=\s*1U', text)
            with self.subTest(path=path.name):
                self.assertEqual(len(sets), 1 if path.name == 'cold_ref.c' else 0)
        glue = (ROOT / 'Core/Src/cold_ref.c').read_text()
        self.assertIn('g_fc_cold_resumed = 1U;', extract(glue, 'static bool enable(uint8_t verdict)'))

    def test_record_write_is_not_on_the_launch_path(self):
        # The record is written by the priority-6 store task only, never
        # under the IRQ mask, never from control or estimator code.
        for path in (ROOT / 'Core/Src').glob('*.c'):
            text = path.read_text()
            with self.subTest(path=path.name):
                if path.name != 'cold_ref.c':
                    self.assertNotIn('COLD_REF_KEY', text)
                    self.assertNotIn('cold_ref_service', text)
        glue = (ROOT / 'Core/Src/cold_ref.c').read_text()
        self.assertIn('#define COLD_REF_PRIORITY 6\n', (ROOT / 'Core/Inc/FC-Threads.h').read_text())
        self.assertIn('COLD_REF_PRIORITY, COLD_REF_PRIORITY', glue)
        self.assertEqual(glue.count('persistent_store_set('), 1)
        self.assertIn('persistent_store_set(', extract(glue, 'static bool write_record('))


if __name__ == '__main__':
    unittest.main()
