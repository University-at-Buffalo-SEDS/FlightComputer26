/* Small replacements for toolchain library code the firmware would
 * otherwise link in full.
 *
 * FC uses C and Rust panic=abort; it cannot unwind through ThreadX tasks.
 * Rust's allocation shim still emits an ARM EHABI personality reference.
 * Return the ABI failure result if unwinding is ever attempted, rather than
 * linking the full libgcc unwinder into this non-unwinding firmware.
 */
#include <unwind.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

_Unwind_Reason_Code __aeabi_unwind_cpp_pr0(
    _Unwind_State state, _Unwind_Control_Block *exception,
    _Unwind_Context *context)
{
    (void)state;
    (void)exception;
    (void)context;
    return _URC_FAILURE;
}

/* snprintf/vsnprintf, byte for byte as the newlib-nano ones they replace
 * (1.8 KB of its FILE-stream printf machinery) for what the firmware uses:
 * %s %c %d %i %u %x %X %%, flags '-' '0', width and precision as digits or
 * '*', length 'l'. Like nano, '0' also pads %s %c %%, and a float
 * conversion takes its double and prints nothing. Reentrant, no heap.
 * tests/test_fc_printf.py keeps Core/ to these conversions. */

/* Appends count bytes, the text or else the fill character, to what fits. */
static size_t put(char *out, size_t size, size_t n, const char *text, char fill, size_t count)
{
  for (size_t i = 0; i < count; ++i, ++n)
    if (n + 1 < size) out[n] = text ? text[i] : fill;
  return n;
}

int vsnprintf(char *restrict out, size_t size, const char *restrict fmt, va_list ap)
{
  size_t n = 0;
  for (; *fmt; ++fmt) {
    if (*fmt != '%') {
      n = put(out, size, n, fmt, 0, 1);
      continue;
    }
    bool left = false, zero = false;
    for (;; ++fmt) {
      if (fmt[1] == '-') left = true;
      else if (fmt[1] == '0') zero = true;
      else break;
    }
    ++fmt;
    int width = 0, prec = -1;
    if (*fmt == '*') {
      width = va_arg(ap, int);
      if (width < 0) { left = true; width = -width; }
      ++fmt;
    } else {
      while (*fmt >= '0' && *fmt <= '9') width = width * 10 + (*fmt++ - '0');
    }
    if (*fmt == '.') {
      prec = 0;
      if (*++fmt == '*') {
        prec = va_arg(ap, int);
        ++fmt;
      } else {
        while (*fmt >= '0' && *fmt <= '9') prec = prec * 10 + (*fmt++ - '0');
      }
    }
    if (*fmt == 'l') ++fmt;
    const char c = *fmt;
    if (c == '\0') break;
    if (c == 'e' || c == 'E' || c == 'f' || c == 'F' || c == 'g' || c == 'G') {
      (void)va_arg(ap, double); /* no float support: consumed, not printed */
      continue;
    }
    char tmp[12];
    const char *text = fmt; /* "%%" or an unknown conversion: the character */
    size_t len = 1, zeros = 0, sign = 0;
    if (c == 's') {
      text = va_arg(ap, const char *);
      len = prec >= 0 ? strnlen(text, (size_t)prec) : strlen(text);
    } else if (c == 'c') {
      tmp[0] = (char)va_arg(ap, int);
      text = tmp;
    } else if (c == 'd' || c == 'i' || c == 'u' || c == 'x' || c == 'X') {
      unsigned value = va_arg(ap, unsigned);
      if ((c == 'd' || c == 'i') && (int)value < 0) { sign = 1; value = 0u - value; }
      const unsigned base = c == 'x' || c == 'X' ? 16u : 10u;
      const char *digits = c == 'x' ? "0123456789abcdef" : "0123456789ABCDEF";
      char *p = tmp + sizeof tmp;
      while (value != 0u || (p == tmp + sizeof tmp && prec != 0)) {
        *--p = digits[value % base];
        value /= base;
      }
      text = p;
      len = (size_t)(tmp + sizeof tmp - p);
      if (prec >= 0) {
        zero = false;
        if ((size_t)prec > len) zeros = (size_t)prec - len;
      }
    }
    size_t pad = len + zeros + sign;
    pad = (size_t)width > pad ? (size_t)width - pad : 0u;
    if (zero && !left) { zeros += pad; pad = 0; }
    if (!left) n = put(out, size, n, NULL, ' ', pad);
    n = put(out, size, n, "-", 0, sign);
    n = put(out, size, n, NULL, '0', zeros);
    n = put(out, size, n, text, 0, len);
    if (left) n = put(out, size, n, NULL, ' ', pad);
  }
  if (size) out[n < size ? n : size - 1] = '\0';
  return (int)n;
}

int snprintf(char *restrict out, size_t size, const char *restrict fmt, ...)
{
  va_list ap;
  va_start(ap, fmt);
  const int n = vsnprintf(out, size, fmt, ap);
  va_end(ap);
  return n;
}
