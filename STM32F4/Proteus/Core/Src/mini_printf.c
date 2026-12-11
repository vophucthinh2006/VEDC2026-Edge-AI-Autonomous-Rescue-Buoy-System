/* snprintf/vsnprintf for the Proteus build only: they replace newlib-nano's (the linker takes these
   and leaves libc's members out). In Proteus' CM4 model the prebuilt newlib formatter sometimes went
   wrong under task switches (a pad loop with a garbage width in _printf_common, abort() in _dtoa_r)
   and froze the simulation after 1..2 minutes. This one keeps no shared state and mallocs nothing.
   shortcut: only %s %c %d %i %u %x %X %%, flags '-' '0', width (digits or '*'), 'l'; no precision or
   floats (UiPages_Fixed formats those). Add a conversion here before using it in the Proteus build. */
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>

typedef struct {
  char *buf;
  size_t size;
  size_t len;   /* chars the full output needs, as C's vsnprintf returns */
} out_t;

static void emit(out_t *o, char c)
{
  if (o->size != 0U && o->len < o->size - 1U) o->buf[o->len] = c;
  o->len++;
}

static void emit_padded(out_t *o, const char *s, size_t n, int width, bool left, char pad)
{
  size_t fill = width > 0 && (size_t)width > n ? (size_t)width - n : 0U;
  if (!left) while (fill-- > 0U) emit(o, pad);
  for (size_t i = 0U; i < n; i++) emit(o, s[i]);
  if (left) while (fill-- > 0U) emit(o, ' ');
}

int vsnprintf(char *buf, size_t size, const char *fmt, va_list ap)
{
  out_t o = { buf, size, 0U };
  for (const char *p = fmt; *p != '\0'; p++)
  {
    if (*p != '%') { emit(&o, *p); continue; }
    p++;
    bool left = false, zero = false, is_long = false;
    for (;; p++)
    {
      if (*p == '-') left = true;
      else if (*p == '0') zero = true;
      else break;
    }
    int width = 0;
    if (*p == '*')
    {
      width = va_arg(ap, int);
      if (width < 0) { left = true; width = -width; }
      p++;
    }
    else
    {
      while (*p >= '0' && *p <= '9') width = width * 10 + (*p++ - '0');
    }
    if (*p == 'l') { is_long = true; p++; }

    char digits[12];
    size_t n = 0U;
    switch (*p)
    {
    case 's': {
      const char *s = va_arg(ap, const char *);
      if (s == NULL) s = "(null)";
      size_t len = 0U;
      while (s[len] != '\0') len++;
      emit_padded(&o, s, len, width, left, ' ');
      break;
    }
    case 'c': {
      char c = (char)va_arg(ap, int);
      emit_padded(&o, &c, 1U, width, left, ' ');
      break;
    }
    case 'd': case 'i': case 'u': case 'x': case 'X': {
      unsigned long v;
      bool negative = false;
      if (*p == 'd' || *p == 'i')
      {
        long s = is_long ? va_arg(ap, long) : (long)va_arg(ap, int);
        negative = s < 0;
        v = negative ? 0UL - (unsigned long)s : (unsigned long)s;
      }
      else
      {
        v = is_long ? va_arg(ap, unsigned long) : (unsigned long)va_arg(ap, unsigned int);
      }
      unsigned base = (*p == 'x' || *p == 'X') ? 16U : 10U;
      const char *hex = *p == 'x' ? "0123456789abcdef" : "0123456789ABCDEF";
      char rev[12];
      size_t r = 0U;
      do { rev[r++] = hex[v % base]; v /= base; } while (v != 0U);
      if (negative)
      {
        if (zero && !left)   /* sign before the zero padding: %05d of -42 is -0042 */
        {
          emit(&o, '-');
          if (width > 0) width--;
        }
        else
        {
          digits[n++] = '-';
        }
      }
      while (r > 0U) digits[n++] = rev[--r];
      emit_padded(&o, digits, n, width, left, zero && !left ? '0' : ' ');
      break;
    }
    case '%':
      emit(&o, '%');
      break;
    case '\0':
      p--;   /* a lone '%' at the end */
      break;
    default:   /* unsupported: show it as written */
      emit(&o, '%');
      emit(&o, *p);
      break;
    }
  }
  if (size != 0U) buf[o.len < size ? o.len : size - 1U] = '\0';
  return (int)o.len;
}

int snprintf(char *buf, size_t size, const char *fmt, ...)
{
  va_list ap;
  va_start(ap, fmt);
  int len = vsnprintf(buf, size, fmt, ap);
  va_end(ap);
  return len;
}
