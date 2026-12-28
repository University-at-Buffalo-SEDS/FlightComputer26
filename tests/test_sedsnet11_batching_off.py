"""SEDSnet 11.0.0: the board builds against 11.0.0 or later with batching off.

SEDSnet 11.0.0 adds router-owned delta batching. This board keeps it off: the
SDK is configured without SEDSNET_BATCH_DELTA / SEDSNET_BATCH_ZSTD, and the
runtime tuning sets batch_max_delay_ms = 0 so no frame ever waits for a batch.
The 11.0.0 C struct grew, so an older header must be refused at configure.
"""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]
TELEMETRY = ROOT / 'Core/Src/telemetry.c'


def _tuning_block(source: str) -> str:
    get = source.index('seds_get_runtime_tuning_config(&tuning)')
    set_ = source.index('seds_set_runtime_tuning_config(&tuning)', get)
    return source[get:set_]


class SedsNet11BatchingOffTests(unittest.TestCase):
    def test_runtime_tuning_turns_batching_off_before_router_creation(self):
        source = TELEMETRY.read_text()
        self.assertRegex(_tuning_block(source), r'tuning\.batch_max_delay_ms\s*=\s*0U?\s*;')
        self.assertLess(source.index('seds_set_runtime_tuning_config(&tuning)'),
                        source.index('seds_router_new('))

    def test_tuning_starts_from_sdk_defaults(self):
        # The 11.0.0 struct grew by four fields; filling it from
        # seds_get_runtime_tuning_config keeps the new ones at their defaults.
        source = TELEMETRY.read_text()
        self.assertNotRegex(source, r'SedsRuntimeTuningConfig\s+\w+\s*=\s*\{')

    def test_sdk_built_without_batching(self):
        cmake = (ROOT / 'CMakeLists.txt').read_text()
        self.assertRegex(cmake, r'set\(SEDSNET_BATCH_DELTA OFF CACHE BOOL [^)]*FORCE\)')
        self.assertRegex(cmake, r'set\(SEDSNET_BATCH_ZSTD OFF CACHE BOOL [^)]*FORCE\)')

    def test_older_sedsnet_is_refused(self):
        selector = (ROOT / 'cmake/sedsnet_source.cmake').read_text()
        self.assertIn('--require-api seds_router_flush_side_batches', selector)
        prepare = (ROOT / 'cmake/prepare_sedsnet.cmake').read_text()
        self.assertIn('batch_max_delay_ms;', prepare)
        self.assertIn('SEDSnet 11.0.0', prepare)
        self.assertRegex((ROOT / 'cmake/sedsnet_source.cmake').read_text(),
                         r'set\(SEDSNET_GIT_REF "main"')


if __name__ == '__main__':
    unittest.main()
