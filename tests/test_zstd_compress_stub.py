"""The FC never compresses SEDSnet payloads, so it links stubs for zstd's
compressor entry points instead of zstd's compressor
(Core/Src/zstd_compress_stub.c, ~27 KB of flash). With FC_ZSTD_DECODE off (the
default) it also links stubs for zstd's decoder entry points
(Core/Src/zstd_decode_stub.c, ~16 KB): it neither decodes zstd nor advertises
decoding, see tests/test_payload_compression_disabled.py.

Guards both contracts: the router keeps compression off; every stub reports a
zstd error (or no context) so a compress call falls back to an uncompressed
payload and a compressed frame is refused cleanly and counted."""
import pathlib
import re
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CC = ['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror']


def _run_c(code: str) -> str:
    with tempfile.TemporaryDirectory() as tmp:
        exe = pathlib.Path(tmp) / 'stub'
        subprocess.run(CC + ['-x', 'c', '-', '-o', str(exe)], input=code, text=True, check=True)
        return subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout.strip()


class ZstdCompressStubTests(unittest.TestCase):
    def test_compression_stays_off_where_the_stub_is_linked(self):
        tel = (ROOT / 'Core/Src/telemetry.c').read_text()
        self.assertIn('tuning.payload_compress_threshold = SIZE_MAX;', tel)
        cmake = (ROOT / 'CMakeLists.txt').read_text()
        sources = cmake[cmake.index('${CMAKE_SOURCE_DIR}/Core/Src/telemetry.c'):]
        sources = sources[:sources.index(')')]
        self.assertIn('Core/Src/zstd_compress_stub.c', sources, 'linked exactly where telemetry.c is')

    def test_stub_reports_a_zstd_error(self):
        code = (ROOT / 'Core/Src/zstd_compress_stub.c').read_text() + r'''
#include <stdio.h>
int main(void)
{
    unsigned char out[8], work[64];
    const size_t r = ZSTD_compress(out, sizeof out, "abc", 3, 1);
    const zstd_cparams_stub p = ZSTD_adjustCParams(ZSTD_getCParams(1, 2048, 0), 2048, 0);
    /* zstd: ZSTD_isError(code) is code > (size_t)-ZSTD_error_maxCode (120). */
    printf("%d %d %d %d %d %d\n", r > (size_t)-120,
           ZSTD_compress2(work, out, sizeof out, "abc", 3) > (size_t)-120,
           ZSTD_initStaticCCtx(work, sizeof work) == NULL,
           ZSTD_estimateCCtxSize_usingCParams(p) > (size_t)-120,
           ZSTD_CCtx_setCParams(work, p) > (size_t)-120, (int)sizeof p);
    return 0;
}
'''
        self.assertEqual(_run_c(code), '1 1 1 1 1 28')
        self.assertIsNotNone(re.search(r'size_t ZSTD_compress\(void \*dst, size_t dst_capacity, const void \*src, size_t src_size,\s+int compression_level\)\n\{',
                                       (ROOT / 'Core/Src/zstd_compress_stub.c').read_text()))


class ZstdDecodeStubTests(unittest.TestCase):
    def test_decode_stub_refuses_counts_and_leaves_buffers_alone(self):
        code = (ROOT / 'Core/Src/zstd_decode_stub.c').read_text() + r'''
#include <stdio.h>
#include <string.h>
int main(void)
{
    unsigned char out[8], work[64];
    memset(out, 0xA5, sizeof out);
    const size_t a = ZSTD_decompress(out, sizeof out, "\x28\xb5\x2f\xfd", 4);
    const size_t b = ZSTD_decompressDCtx(work, out, sizeof out, "\x28\xb5\x2f\xfd", 4);
    int untouched = 1;
    for (unsigned i = 0; i < sizeof out; ++i) untouched &= out[i] == 0xA5;
    printf("%d %d %d %d %u %d\n", a > (size_t)-120, b > (size_t)-120,
           ZSTD_initStaticDCtx(work, sizeof work) == NULL, ZSTD_estimateDCtxSize() > (size_t)-120,
           (unsigned)g_zstd_decode_refused, untouched);
    return 0;
}
'''
        self.assertEqual(_run_c(code), '1 1 1 1 2 1')


PROGRAM = r'''
#include "sedsnet.h"
#include <stdio.h>
#include <string.h>
/* The FC build links zstd_decode_stub.c, which defines the refusal counter;
 * the peer (-DPEER) links no stub and never names it, so no linker has to
 * resolve an undefined symbol (Apple ld64 rejects even an undefined weak). */
#ifndef PEER
extern volatile uint32_t g_zstd_decode_refused;
#define REFUSED ((long)g_zstd_decode_refused)
#else
#define REFUSED (-1L)
#endif
static void hex(const uint8_t *p, size_t n) { for (size_t i = 0; i < n; ++i) printf("%02x", p[i]); printf("\n"); }
static int from_hex(const char *s, uint8_t *out) { int n = 0; while (s[0] && s[1] && sscanf(s, "%2hhx", &out[n]) == 1) { ++n; s += 2; } return n; }
/* argv[1]: "zstd" packs compressible payloads compressed, "plain" never
 * compresses; argv[2] (optional): a frame packed elsewhere, received first. */
int main(int argc, char **argv)
{
    if (argc < 2) return 1;
    SedsRuntimeTuningConfig tuning;
    if (seds_get_runtime_tuning_config(&tuning) != SEDS_OK) return 2;
    tuning.payload_compress_threshold = strcmp(argv[1], "plain") ? 16 : SIZE_MAX;
    if (seds_set_runtime_tuning_config(&tuning) != SEDS_OK) return 3;
    char text[400];
    for (unsigned i = 0; i < sizeof text; ++i) text[i] = "compressible SD service text "[i % 29];
    const uint32_t ep = SEDS_EP_TELEMETRY_ERROR;
    SedsPacketView v = {.ty = SEDS_DT_TELEMETRY_ERROR, .data_size = sizeof text, .sender = "FC", .sender_len = 2,
                        .endpoints = &ep, .num_endpoints = 1, .timestamp = 1234, .payload = (const uint8_t *)text,
                        .payload_len = sizeof text};
    static uint8_t frame[4096];
    if (argc > 2) {
        const int n = from_hex(argv[2], frame);
        SedsOwnedPacket *pkt = seds_pkt_unpack_owned(frame, (size_t)n);
        SedsPacketView got;
        if (!pkt || seds_owned_pkt_view(pkt, &got) != SEDS_OK)
            printf("RX refused %ld\n", REFUSED);
        else
            printf("RX %d %d\n", (int)got.payload_len, got.payload_len == sizeof text && !memcmp(got.payload, text, sizeof text));
        if (pkt) seds_owned_pkt_free(pkt);
    }
    const int32_t n = seds_pkt_pack(&v, frame, sizeof frame);
    if (n <= 0) return 5;
    printf("TX %d %d ", (int)n, frame[0] & 1);       /* frame flag bit0: payload compressed */
    hex(frame, (size_t)n);
    return 0;
}
'''


def _links_with_multiple_definitions(tmp: pathlib.Path) -> bool:
    """Whether cc's linker accepts --allow-multiple-definition."""
    probe = tmp / 'probe.c'
    probe.write_text('int main(void) { return 0; }\n')
    return subprocess.run(['cc', str(probe), '-Wl,--allow-multiple-definition', '-o', str(tmp / 'probe')],
                          capture_output=True).returncode == 0


class FcDecodeRefusalTests(unittest.TestCase):
    """With both stubs linked first (as on the FC), a compressed frame is
    refused cleanly and counted, never decoded and never a crash; the plain
    frames peers send the FC (it does not advertise decoding) still unpack,
    and the FC's own packing stays uncompressed."""

    def test_fc_refuses_compressed_frames_and_reads_plain_ones(self):
        import sys
        sys_path = str(ROOT / 'tests')
        if sys_path not in sys.path:
            sys.path.insert(0, sys_path)
        from native_sdk import prepare_native_sdk
        sdk = prepare_native_sdk(ROOT)
        with tempfile.TemporaryDirectory() as tmp:
            src = pathlib.Path(tmp) / 'p.c'
            src.write_text(PROGRAM)
            base = ['cc', '-std=c11', '-O1', '-Wall', '-Wextra', '-Werror', '-I' + str(pathlib.Path(sdk['header']).parent)]
            libs = [sdk['archive'], '-lpthread', '-lm', '-ldl']
            peer, fc = pathlib.Path(tmp) / 'peer', pathlib.Path(tmp) / 'fc'
            subprocess.run(base + ['-DPEER', str(src)] + libs + ['-o', str(peer)], check=True)
            run = lambda *argv: subprocess.run(list(argv), capture_output=True, text=True, check=True).stdout.splitlines()
            compressed = run(str(peer), 'zstd')[0].split()
            self.assertEqual(compressed[2], '1', 'a codec-capable peer compresses this payload')
            # The host SDK is an unoptimised archive whose zstd_safe objects
            # pull zstd's compressor and decoder for other symbols, so the
            # stubs can only win with the linker's multiple-definition option
            # (GNU ld, gold, lld). A linker without it (Apple ld64) cannot
            # link this image; the stubs' refuse-and-count contract is still
            # covered there by ZstdDecodeStubTests.
            fc_link = subprocess.run(base + [str(src), str(ROOT / 'Core/Src/zstd_compress_stub.c'),
                                             str(ROOT / 'Core/Src/zstd_decode_stub.c')] + libs +
                                     ['-Wl,--allow-multiple-definition', '-o', str(fc)],
                                     capture_output=True, text=True)
            if fc_link.returncode != 0:
                if not _links_with_multiple_definitions(pathlib.Path(tmp)):
                    self.skipTest('this linker has no --allow-multiple-definition')
                self.fail(fc_link.stderr)
            out = run(str(fc), 'zstd', compressed[3])
            self.assertEqual(out[0], 'RX refused 1', 'the FC refuses it cleanly and counts it')
            self.assertEqual(out[1].split()[2], '0', 'the FC still packs uncompressed')
            plain = run(str(peer), 'plain')[0].split()
            self.assertEqual(plain[2], '0', 'what a peer sends a node that does not advertise decoding')
            out = run(str(fc), 'zstd', plain[3])
            self.assertEqual(out[0], 'RX 400 1', 'the FC reads it')
            own = out[1].split()
            back = run(str(peer), 'zstd', own[3])
            self.assertEqual(back[0], 'RX 400 1', 'and the peer reads what the FC sends')


if __name__ == '__main__':
    unittest.main()
