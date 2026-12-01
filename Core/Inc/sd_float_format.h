#ifndef SD_FLOAT_FORMAT_H
#define SD_FLOAT_FORMAT_H

#include <stdint.h>
#include <string.h>

/* newlib-nano does not support %llu. Convert without varargs so timestamps
 * remain correct and subsequent CSV arguments cannot be misinterpreted. */
static inline void sd_format_u64(char output[21], uint64_t value)
{
  char reverse[20];
  unsigned count = 0;
  /* Cortex-M's 64-bit division is a library call. Once the remaining
   * prefix fits in 32 bits, finish with native constant-divisor arithmetic. */
  while (value > UINT32_MAX) {
    reverse[count++] = (char)('0' + value % 10U);
    value /= 10U;
  }
  uint32_t prefix = (uint32_t)value;
  do {
    reverse[count++] = (char)('0' + prefix % 10U);
    prefix /= 10U;
  } while (prefix != 0U);
  unsigned i = 0;
  while (count != 0U) output[i++] = reverse[--count];
  output[i] = '\0';
}

/* Nine significant decimal digits preserve binary32 samples on CSV replay.
 * The digits are those of the original binary64 normalisation, as the
 * release firmware computed it (-ffast-math turned the division by ten into
 * a multiplication by binary64 0.1):
 *
 *   n = |value|; while (n >= 10) n *= 0.1; while (n < 1) n *= 10;
 *   digits = (uint32_t)(n * 1e8 + 0.5);
 *
 * Each product is rounded to nearest-even binary64 exactly as soft-float
 * did, but on integer significands, so no double-precision library code is
 * linked and the raw ADC sample rate costs a few multiplies per decade.
 * n = m * 2^x with m a 53-bit significand; all values stay normal. */
#define SD_F64_TENTH_M 0x1999999999999AULL /* 0.1 = m * 2^-56 */
#define SD_F64_TEN_M   0x14000000000000ULL /* 10  = m * 2^-49 */
#define SD_F64_1E8_M   0x17D78400000000ULL /* 1e8 = m * 2^-26 */

/* a * b rounded to 53 bits (nearest, ties to even); a, b in [2^52, 2^53).
 * Adds the dropped bit count to *x. */
static inline uint64_t sd_f64_mul(uint64_t a, uint64_t b, int *x)
{
  const uint32_t a0 = (uint32_t)a, a1 = (uint32_t)(a >> 32);
  const uint32_t b0 = (uint32_t)b, b1 = (uint32_t)(b >> 32);
  const uint64_t p00 = (uint64_t)a0 * b0;
  const uint64_t p01 = (uint64_t)a0 * b1;
  const uint64_t p10 = (uint64_t)a1 * b0;
  const uint64_t mid = (p00 >> 32) + (uint32_t)p01 + (uint32_t)p10;
  uint64_t hi = (uint64_t)a1 * b1 + (p01 >> 32) + (p10 >> 32) + (mid >> 32);
  uint64_t lo = (mid << 32) | (uint32_t)p00;
  int s = 53;
  if (!(hi >> 41)) { /* product below 2^105: align it there */
    hi = (hi << 1) | (lo >> 63);
    lo <<= 1;
    s = 52;
  }
  uint64_t r = (hi << 11) | (lo >> 53);
  const uint64_t rem = lo << 11; /* dropped bits; 2^63 is one half */
  if (rem > 0x8000000000000000ULL || (rem == 0x8000000000000000ULL && (r & 1U))) ++r;
  if (r >> 53) { r >>= 1; ++s; }
  *x += s;
  return r;
}

static inline void sd_format_float(char output[24], float value)
{
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  const char *sign = (bits >> 31U) ? "-" : "";
  const uint32_t magnitude = bits & 0x7fffffffU;
  if (magnitude >= 0x7f800000U)
  {
    if (*sign) *output++ = '-';
    strcpy(output, magnitude == 0x7f800000U ? "inf" : "nan");
    return;
  }
  if (magnitude == 0U)
  {
    if (*sign) *output++ = '-';
    strcpy(output, "0");
    return;
  }
  /* |value| = m * 2^x exactly, m normalised to 53 bits. */
  uint32_t m = magnitude & 0x7fffffU;
  int x = (int)(magnitude >> 23U) - 150 - 29;
  if (magnitude >> 23U) m |= 0x800000U;
  else
  {
    x += 1;
    const int shift = __builtin_clz(m) - 8;
    m <<= shift;
    x -= shift;
  }
  uint64_t n = (uint64_t)m << 29U;
  int exponent = 0;
  while (x > -49 || (x == -49 && n >= SD_F64_TEN_M))
  {
    n = sd_f64_mul(n, SD_F64_TENTH_M, &x);
    x -= 56;
    ++exponent;
  }
  while (x < -52)
  {
    n = sd_f64_mul(n, SD_F64_TEN_M, &x);
    x -= 49;
    --exponent;
  }
  n = sd_f64_mul(n, SD_F64_1E8_M, &x);
  x -= 26; /* n * 1e8 is in [1e8, 1e9]: x in [-26, -23] */
  uint32_t digits = (uint32_t)((n + (1ULL << (-x - 1))) >> -x);
  if (digits == 1000000000U) { digits = 100000000U; ++exponent; }
  if (*sign) *output++ = '-';
  *output++ = (char)('0' + digits / 100000000U);
  *output++ = '.';
  digits %= 100000000U;
  uint32_t divisor = 10000000U;
  while (divisor != 0U)
  {
    *output++ = (char)('0' + digits / divisor);
    digits %= divisor;
    divisor /= 10U;
  }
  *output++ = 'e';
  *output++ = exponent < 0 ? '-' : '+';
  if (exponent < 0) exponent = -exponent;
  *output++ = (char)('0' + exponent / 10);
  *output++ = (char)('0' + exponent % 10);
  *output = '\0';
}

#endif
