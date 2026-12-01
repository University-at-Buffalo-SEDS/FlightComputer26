import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]

class SdFormatTests(unittest.TestCase):
    def test_vectors_are_bounded_and_preserve_float_values(self):
        code = r'''#include "sd_vector_format.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdlib.h>
int main(void) {
    const float values[] = {FLT_MAX, -FLT_MAX, FLT_MIN, 0.1f, -0.0f};
    char text[384];
    assert(sd_format_vector(text, sizeof(text), values, 5) > 0);
    char *end = text;
    for (unsigned i=0; i<5; ++i) {
        float restored = strtof(end, &end);
        assert(memcmp(&restored, &values[i], sizeof(float)) == 0);
    }
    assert(*end == 0);
    struct { char output[4]; unsigned char guard[4]; } small = {{0}, {1,2,3,4}};
    assert(sd_format_vector(small.output, sizeof(small.output), values, 5) == -1);
    assert(small.output[0] == 0 && small.guard[0] == 1 && small.guard[3] == 4);
    assert(sd_format_vector(NULL, 0, values, 5) == -1);
    assert(sd_format_vector(text, sizeof(text), NULL, 5) == -1);
    float special[] = {NAN, INFINITY};
    assert(sd_format_vector(text, sizeof(text), special, 2) > 0);
    assert(strcmp(text, "nan inf") == 0);
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            binary = pathlib.Path(tmp) / "format"
            subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-I",
                str(ROOT / "Core/Inc"), "-x", "c", "-", "-o", str(binary)],
                input=code, text=True, check=True)
            subprocess.run([str(binary)], check=True)

    def test_float_digits_match_the_binary64_normalisation(self):
        """sd_format_float() against the double-precision loop it replaced, as
        the release build computed it (-ffast-math: n *= 0.1). The integer
        form was checked against it over all 2^32 inputs; this samples every
        61st bit pattern plus the special values."""
        code = r"""#include "sd_float_format.h"
#include <stdio.h>
static volatile double tenth = 0.1;
static void reference(char *out, float value)
{
  uint32_t bits;
  memcpy(&bits, &value, sizeof bits);
  const char *sign = (bits >> 31U) ? "-" : "";
  const uint32_t magnitude = bits & 0x7fffffffU;
  if (magnitude >= 0x7f800000U) { sprintf(out, "%s%s", sign, magnitude == 0x7f800000U ? "inf" : "nan"); return; }
  if (magnitude == 0U) { sprintf(out, "%s0", sign); return; }
  double n = value < 0.0f ? -(double)value : (double)value;
  int e = 0;
  while (n >= 10.0) { n *= tenth; ++e; }
  while (n < 1.0) { n *= 10.0; --e; }
  uint32_t d = (uint32_t)(n * 100000000.0 + 0.5);
  if (d == 1000000000U) { d = 100000000U; ++e; }
  sprintf(out, "%s%u.%08ue%c%02d", sign, d / 100000000U, d % 100000000U, e < 0 ? '-' : '+', e < 0 ? -e : e);
}
static int check(uint32_t bits)
{
  float f;
  char got[32], want[32];
  memcpy(&f, &bits, sizeof f);
  sd_format_float(got, f);
  reference(want, f);
  if (strcmp(got, want) != 0) { printf("%08x: %s != %s\n", bits, got, want); return 1; }
  return 0;
}
int main(void)
{
  static const uint32_t special[] = {0x00000000u, 0x80000000u, 0x00000001u, 0x007fffffu,
    0x00800000u, 0x3f800000u, 0x41200000u, 0x3dcccccdu, 0x4e6e6b28u, 0x7f7fffffu,
    0x7f800000u, 0xff800000u, 0x7fc00000u, 0xffffffffu, 0x38800000u, 0x3f7fffffu};
  int bad = 0;
  for (unsigned i = 0; i < sizeof special / sizeof special[0]; ++i) bad += check(special[i]);
  for (uint64_t b = 0; b <= 0xffffffffu; b += 61u) bad += check((uint32_t)b);
  return bad != 0;
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            binary = pathlib.Path(tmp) / "digits"
            subprocess.run(["cc", "-std=c11", "-O2", "-ffp-contract=off", "-Wall", "-Wextra",
                "-Werror", "-I", str(ROOT / "Core/Inc"), "-x", "c", "-", "-o", str(binary)],
                input=code, text=True, check=True)
            result = subprocess.run([str(binary)], capture_output=True, text=True, timeout=600)
            self.assertEqual(result.returncode, 0, result.stdout[:2000])

    def test_filename_collisions_are_bounded_without_waiting_for_clock(self):
        source = (ROOT / "Core/Src/sdpipeline.c").read_text()
        self.assertIn("suffix < 1000U", source)
        self.assertNotIn("while (st == FX_ALREADY_CREATED)", source)
        self.assertNotIn("tx_thread_sleep(now_ms() % 61)", source)
        self.assertIn("g_sd_format_errors++", source)
