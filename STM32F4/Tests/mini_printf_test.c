/* Proteus' mini_printf against the host C library's printf, for the conversions it supports. */
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define vsnprintf mini_vsnprintf
#define snprintf mini_snprintf
#include "../Proteus/Core/Src/mini_printf.c"
#undef vsnprintf
#undef snprintf

#define SAME(size, ...) do { \
    char want[64], got[64]; \
    int wn = snprintf(want, (size), __VA_ARGS__); \
    int gn = mini_snprintf(got, (size), __VA_ARGS__); \
    if (wn != gn || strcmp(want, got) != 0) { \
        printf("mismatch: '%s' (%d) vs '%s' (%d)\n", want, wn, got, gn); \
        assert(0); \
    } \
} while (0)

int main(void)
{
    SAME(64, "%u,%s,%s,%s,%u,%u,%u", 65535U, "0.00", "-1.25", "248.44", 1U, 0U, 3U);
    SAME(64, "$%s*%02X\n", "IMU,1,2", 0x5U);
    SAME(64, "%02X|%x|%X", 0xABU, 0xbeefU, 0U);
    SAME(64, "Heading: %7s deg", "359.9");
    SAME(64, "%7s|%-7s|%-3s|", "1234567890", "ab", "abc");
    SAME(64, "Uptime: %lu:%02lu:%02lu", 1193UL, 2UL, 47UL);
    SAME(64, "%s%lu.%0*lu", "-", 12UL, 2, 5UL);
    SAME(64, "%d|%d|%5d|%-5d|%05d|%i", -2147483647 - 1, 0, -42, 42, -42, 7);
    SAME(64, "%ld|%lu|%c|%%|%3c", -1L, 4294967295UL, 'S', 'x');
    SAME(64, "%*s|%-*s|", 4, "a", -4, "b");
    SAME(8, "Batt: %s V", "12.35");   /* truncated, returns the full length */
    SAME(1, "%u", 123U);
    assert(mini_snprintf(NULL, 0, "%s-%u", "abc", 42U) == 6);
    printf("mini_printf_test: PASS\n");
    return 0;
}
