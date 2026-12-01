"""snprintf/vsnprintf in Core/Src/abort_unwind.c, which replace newlib-nano's.

Every printf conversion in Core/ must be one they implement; their output
must match the C library's for those (checked against newlib-nano itself,
on the target build, over every Core/ format string with random arguments
and buffer sizes; here against the host C library, plus nano's own
behaviour where it differs from it). 'l' is 32 bits on the target, so the
64-bit host check leaves it out."""
import itertools
import pathlib
import re
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
SPEC = re.compile(r'%([-0]*)(\*|\d+)?(\.(\*|\d*))?(l?)([a-zA-Z%])')
SUPPORTED = set('sciduxX%')


def literals(path):
    src = path.read_text(errors='replace')
    src = re.sub(r'/\*.*?\*/', '', src, flags=re.S)
    src = re.sub(r'//[^\n]*', '', src)
    for m in re.finditer(r'"(?:[^"\\\n]|\\.)*"(?:\s*"(?:[^"\\\n]|\\.)*")*', src):
        yield ''.join(re.findall(r'"((?:[^"\\\n]|\\.)*)"', m.group(0)))


class FcPrintfTests(unittest.TestCase):
    def test_core_formats_use_supported_conversions(self):
        bad = []
        for path in sorted((ROOT / 'Core').rglob('*.[ch]')):
            for text in literals(path):
                i = 0
                while True:
                    i = text.find('%', i)
                    if i < 0:
                        break
                    m = SPEC.match(text, i)
                    if not m or m.group(6) not in SUPPORTED:
                        bad.append('%s: "%s"' % (path.relative_to(ROOT), text))
                        break
                    i = m.end()
        self.assertEqual(bad, [])

    def test_matches_the_c_library(self):
        source = (ROOT / 'Core/Src/abort_unwind.c').read_text()
        impl = source[source.index('/* snprintf/vsnprintf, byte for byte'):]
        formats = []
        for flags, width, prec, conv in itertools.product(
                ['', '-', '0', '-0'], ['', '1', '5', '12', '*'],
                ['', '.0', '.1', '.3', '.*', '.'], 'diuxXs'):
            if '0' in flags and conv == 's':
                continue  # nano zero-pads %s (C leaves it undefined): below
            formats.append('<%' + flags + width + prec + conv + '|%u>')
        table = ',\n'.join('"%s"' % f for f in formats)
        code = r'''#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#define vsnprintf fc_vsnprintf
#define snprintf fc_snprintf
''' + impl + r'''
#undef vsnprintf
#undef snprintf
static const char *const formats[] = {''' + table + r'''};
static unsigned rng = 1u;
static unsigned rnd(void) { rng = rng * 1103515245u + 12345u; return rng >> 7; }
static int check(const char *what, const char *got, int got_n, const char *want, int want_n)
{
  if (got_n == want_n && strcmp(got, want) == 0) return 0;
  printf("%s: got %d [%s] want %d [%s]\n", what, got_n, got, want_n, want);
  return 1;
}
int main(void)
{
  int bad = 0;
  static const char *const strs[] = {"", "a", "abc", "hello world", "0123456789abcdef"};
  for (unsigned f = 0; f < sizeof formats / sizeof formats[0]; ++f) {
    for (unsigned rep = 0; rep < 300; ++rep) {
      const int star1 = (int)(rnd() % 30) - 8, star2 = (int)(rnd() % 30) - 8;
      const unsigned values[] = {0u, 1u, 9u, 10u, 0x80000000u, 0xffffffffu, 0x7fffffffu, rnd(), 0u - rnd() % 1000u};
      const unsigned v = values[rnd() % 9];
      const char *s = strs[rnd() % 5];
      const unsigned tail = rnd();
      const char *fmt = formats[f];
      int stars = 0;
      for (const char *c = fmt; *c; ++c) stars += *c == '*';
      const int is_s = strstr(fmt, "s|") != NULL;
      for (unsigned size = 0; size < 40; size += 1u + size / 4u) {
        char got[64], want[64];
        memset(got, 'Z', sizeof got); memset(want, 'Z', sizeof want);
        int a, b;
#define BOTH(...) (a = fc_snprintf(got, size, fmt, __VA_ARGS__), b = snprintf(want, size, fmt, __VA_ARGS__))
        if (stars == 2) { if (is_s) BOTH(star1, star2, s, tail); else BOTH(star1, star2, v, tail); }
        else if (stars == 1) { if (is_s) BOTH(star1, s, tail); else BOTH(star1, v, tail); }
        else { if (is_s) BOTH(s, tail); else BOTH(v, tail); }
        if (memcmp(got, want, sizeof got) != 0 || a != b) { bad += check(fmt, got, a, want, b); break; }
      }
    }
  }
  /* newlib-nano behaviour where C leaves it open or nano differs */
  char out[32];
  int n = fc_snprintf(out, sizeof out, "%05s|%03c|%04%|%-05s|", "ab", 'x', "cd");
  bad += check("nano zero pad", out, n, "000ab|00x|000%|cd   |", 21);
  n = fc_snprintf(out, sizeof out, "a%fb%5.1gc%d", 1.5, -2.0, 7);
  bad += check("float skipped", out, n, "abc7", 4);
  n = fc_snprintf(NULL, 0, "%s-%u", "abc", 42u);
  bad += check("size 0", "", n, "", 6);
  return bad != 0;
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            src = pathlib.Path(tmp) / 'p.c'
            src.write_text(code)
            binary = pathlib.Path(tmp) / 'p'
            subprocess.run(['cc', '-std=gnu11', '-O1', '-Wall', '-Wno-format', '-o', str(binary),
                            str(src)], check=True)
            result = subprocess.run([str(binary)], capture_output=True, text=True, timeout=300)
            self.assertEqual(result.returncode, 0, result.stdout[:3000])


if __name__ == '__main__':
    unittest.main()
