"""kalman.c's fc_sin/fc_cos: CMSIS arm_sin_f32/arm_cos_f32 on a quarter of
sinTable_f32, bit for bit.

Compiles the CMSIS functions and table as shipped in Drivers/ next to the
kalman.c copies and compares the results over every 97th float bit pattern
(the firmware build was also checked over all 2^32 inputs)."""
import pathlib
import re
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
DSP = ROOT / 'Drivers/CMSIS/DSP/Source'


def function(source, name):
    start = source.index('float32_t %s(' % name)
    end = source.index('\n}\n', start) + 3
    return source[start:end]


class KalmanTrigTableTests(unittest.TestCase):
    def test_quarter_table_reproduces_cmsis(self):
        tables = (DSP / 'CommonTables/arm_common_tables.c').read_text()
        start = tables.index('const float32_t sinTable_f32')
        table = tables[start:tables.index('};', start) + 2]
        kalman = (ROOT / 'Core/Src/kalman.c').read_text()
        start = kalman.index('static const float sin_quarter[129]')
        end = kalman.index('\n}\n', kalman.index('float fc_cos(float x)', start)) + 3
        ours = kalman[start:end]
        sin_f32 = function((DSP / 'FastMathFunctions/arm_sin_f32.c').read_text(), 'arm_sin_f32')
        cos_f32 = function((DSP / 'FastMathFunctions/arm_cos_f32.c').read_text(), 'arm_cos_f32')
        code = '\n'.join([
            '#include <stdint.h>', '#include <stdio.h>', '#include <string.h>',
            'typedef float float32_t;', '#define FAST_MATH_TABLE_SIZE 512',
            re.sub(r'sinTable_f32\[[^\]]*\]', 'sinTable_f32[513]', table),
            sin_f32, cos_f32, ours, r'''
static uint32_t bits(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
int main(void)
{
  for (unsigned i = 0; i <= 512; ++i)
    if (bits(sin_table(i)) != bits(sinTable_f32[i])) { printf("entry %u\n", i); return 1; }
  unsigned long bad = 0;
  for (uint64_t b = 0; b <= 0xffffffffu; b += 97u) {
    float x; const uint32_t u = (uint32_t)b; memcpy(&x, &u, 4);
    if (bits(arm_sin_f32(x)) != bits(fc_sin(x)) || bits(arm_cos_f32(x)) != bits(fc_cos(x))) {
      if (bad++ < 5) printf("x %08x\n", u);
    }
  }
  return bad != 0;
}
'''])
        with tempfile.TemporaryDirectory() as tmp:
            binary = pathlib.Path(tmp) / 'trig'
            (pathlib.Path(tmp) / 'trig.c').write_text(code)
            # Same expression shapes on both sides; no contraction differences.
            subprocess.run(['cc', '-std=gnu11', '-O2', '-ffp-contract=off', '-Wall',
                            '-Wno-unused-function', '-o', str(binary),
                            str(pathlib.Path(tmp) / 'trig.c')], check=True)
            result = subprocess.run([str(binary)], capture_output=True, text=True, timeout=600)
            self.assertEqual(result.returncode, 0, result.stdout)

    def test_only_kalman_uses_the_lookup(self):
        platform = (ROOT / 'Core/Inc/platform.h').read_text()
        self.assertIn('#define fsin          fc_sin', platform)
        self.assertIn('#define fcos          fc_cos', platform)


if __name__ == '__main__':
    unittest.main()
