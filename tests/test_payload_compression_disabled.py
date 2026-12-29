"""The Flight Computer never compresses SEDSnet payloads and, by default,
does not decode or advertise zstd either, so peers send it plain payloads.

Transmit never attempts zstd payload compression on the Flight Computer.

SEDSnet is built with its `compression` feature, so every payload of at least
PAYLOAD_COMPRESS_THRESHOLD (30 B here) went through ZSTD_compress. That puts a
3.8 KiB context on the calling thread's stack and then mallocs its workspace
(at least 18.9 KiB on a 32-bit target) from the newlib heap, which on this
board has 14,464 B free at link time. The allocation always failed, the payload
went out uncompressed anyway, and each attempt cost about 4.5 KiB of stack on
the router's side-TX path.

Receive: zstd's decoder context is about 31 KB and this board's newlib heap at
most 18.8 KB, so every compressed payload reaching the FC failed while it still
advertised SEDSnet's PAYLOAD_COMPRESSION capability. With FC_ZSTD_DECODE off
(the default) SEDSnet is built with SEDSNET_ZSTD_WORKSPACE, whose link
capabilities advertise zstd decoding only after seds_init_zstd_workspace has
reserved a decoder context; the FC never reserves one, so peers (and relays,
per side) send it plain payloads. FC_ZSTD_DECODE ON (a board with the RAM)
reserves the context before the router exists and links the real decoder.
"""
from pathlib import Path
import re
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]


def _init_function(source: str) -> str:
    match = re.search(r'static SedsResult init_telemetry_router_locked\(void\)\s*\{', source)
    assert match, 'init_telemetry_router_locked not found'
    return source[match.start():source.index('\n}\n', match.start()) + 3]


class PayloadCompressionDisabledTests(unittest.TestCase):
    def test_router_tuning_disables_transmit_compression_before_router_creation(self):
        init = _init_function((ROOT / 'Core/Src/telemetry.c').read_text())
        get = init.find('seds_get_runtime_tuning_config(&tuning)')
        threshold = re.search(r'tuning\.payload_compress_threshold\s*=\s*SIZE_MAX\s*;', init)
        set_ = init.find('seds_set_runtime_tuning_config(&tuning)')
        create = init.find('seds_router_new')
        self.assertIsNotNone(threshold, 'transmit-side payload compression must be disabled')
        self.assertGreaterEqual(get, 0, 'tuning must start from the SDK defaults')
        self.assertTrue(get < threshold.start() < set_ < create,
                        'disable compression in the runtime tuning before the router exists')
        # The get/set results are checked like every other init step.
        self.assertRegex(init[set_:create], r'if \(result != SEDS_OK\)')

    def test_stdint_provides_size_max(self):
        source = (ROOT / 'Core/Src/telemetry.c').read_text()
        self.assertIn('#include <stdint.h>', source)



def _telemetry_sources(cmake: str) -> str:
    start = cmake.index('if (ENABLE_TELEMETRY)')
    return cmake[start:cmake.index('include(cmake/sedsnet_fetch.cmake)', start)]


class ZstdDecodeNotAdvertisedTests(unittest.TestCase):
    def test_decode_is_off_by_default_and_one_setting(self):
        cmake = _telemetry_sources((ROOT / 'CMakeLists.txt').read_text())
        option = re.search(r'option\(FC_ZSTD_DECODE\s+"[^"]*"\s+(ON|OFF)\)', cmake)
        self.assertIsNotNone(option, 'FC_ZSTD_DECODE is the one build setting')
        self.assertEqual(option.group(1), 'OFF')
        self.assertIn('FC_ZSTD_DECODE=$<BOOL:${FC_ZSTD_DECODE}>', cmake)
        stub = re.search(r'if \(NOT FC_ZSTD_DECODE\)\s+target_sources\([^)]*zstd_decode_stub\.c\)\s+endif\(\)', cmake)
        self.assertIsNotNone(stub, 'the decoder stub is linked exactly when decoding is off')

    def test_sdk_advertises_decode_only_with_a_reserved_decoder(self):
        cmake = (ROOT / 'CMakeLists.txt').read_text()
        workspace = re.search(r'set\(SEDSNET_ZSTD_WORKSPACE (ON|OFF) CACHE BOOL\s+"[^"]*" FORCE\)', cmake)
        self.assertIsNotNone(workspace)
        self.assertEqual(workspace.group(1), 'ON')
        self.assertLess(workspace.start(), cmake.index('include(cmake/sedsnet_fetch.cmake)'),
                        'requested before the SDK is configured')

    def test_decoder_context_reserved_only_when_decode_is_on(self):
        source = (ROOT / 'Core/Src/telemetry.c').read_text()
        init = _init_function(source)
        calls = [m.start() for m in re.finditer(r'seds_init_zstd_workspace\(', source)]
        self.assertEqual(len(calls), 1, 'one reservation, in router init')
        call = init.find('seds_init_zstd_workspace(true, false,')
        self.assertGreaterEqual(call, 0, 'decoder only, never an encoder')
        guard = init.rfind('#if FC_ZSTD_DECODE', 0, call)
        self.assertGreaterEqual(guard, 0)
        self.assertNotIn('#endif', init[guard:call])
        self.assertLess(call, init.find('seds_router_new'), 'before the router and its sides exist')
        for path in (ROOT / 'Core').rglob('*.[ch]'):
            if path.name != 'telemetry.c':
                code = re.sub(r'/\*.*?\*/|//[^\n]*', '', path.read_text(errors='replace'), flags=re.S)
                self.assertNotIn('seds_init_zstd_workspace(', code, path)

    def test_selected_sdk_gates_the_capability_on_the_decoder(self):
        """The SEDSnet contract the two settings above rely on."""
        sys.path.insert(0, str(ROOT / 'tests'))
        try:
            from native_sdk import prepare_native_sdk
        finally:
            sys.path.pop(0)
        sdk = Path(prepare_native_sdk(ROOT)['source'])
        cargo = (sdk / 'Cargo.toml').read_text()
        features = re.search(r'(?m)^zstd-workspace = \[([^\]]*)\]', cargo)
        self.assertIsNotNone(features)
        self.assertIn('"honest-codec-caps"', features.group(1))
        routing = (sdk / 'src/routing_config.rs').read_text()
        self.assertRegex(routing, r'#\[cfg\(feature = "honest-codec-caps"\)\]\s+if zstd_decode_capable\(\) \{\s+'
                                  r'flags \|= discovery::LINK_CAPABILITY_PAYLOAD_COMPRESSION;')
        # Embedded builds start without decoding; only a reserved decoder turns it on.
        self.assertRegex(routing, r'AtomicBool::new\(cfg!\(feature = "std"\)\)')
        codec = (sdk / 'src/zstd_codec.rs').read_text()
        self.assertIn('set_zstd_decode_capable(has_dec || cfg!(feature = "std"))', codec)
        # Without a reserved context an embedded zstd-workspace build refuses
        # before zstd, never falling back to the malloc-backed one-shot calls.
        self.assertRegex(codec, r'fn one_shot_available\(\) -> bool \{\s+'
                                r'cfg!\(any\(feature = "std", not\(feature = "zstd-workspace"\)\)\)\s+\}')
        for name, one_shot in (('decompress', 'zstd_safe::decompress('), ('compress', 'zstd_safe::compress(')):
            body = codec[codec.index('pub(crate) fn %s(' % name):]
            body = body[:body.index('\n}\n')]
            refuse = re.search(r'if !one_shot_available\(\) \{\s+return None;\s+\}', body)
            self.assertIsNotNone(refuse, name)
            self.assertLess(refuse.end(), body.index(one_shot), name)


if __name__ == '__main__':
    unittest.main()
