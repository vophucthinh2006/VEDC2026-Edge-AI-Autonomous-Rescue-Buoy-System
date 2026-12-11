#include "ui_pages.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

#define MAX_LINES 10

static char lines[MAX_LINES][UI_LINE_CHARS + 1];

/* Every written line is exactly UI_LINE_CHARS wide and terminated; returns the line count. */
static size_t format_checked(uint8_t page, const ui_snapshot_t *snap, size_t max_lines) {
    memset(lines, 'X', sizeof lines);
    size_t n = UiPages_Format(page, snap, lines, max_lines);
    assert(n <= max_lines);
    for (size_t i = 0; i < n; i++) assert(strlen(lines[i]) == UI_LINE_CHARS);
    if (n < MAX_LINES) assert(lines[n][0] == 'X'); /* nothing past the count */
    return n;
}

static bool page_has(size_t n, const char *text) {
    for (size_t i = 0; i < n; i++) if (strstr(lines[i], text) != NULL) return true;
    return false;
}

static void print_page(size_t n) {
    for (size_t i = 0; i < n; i++) printf("  |%s|\n", lines[i]);
}

int main(void) {
    ui_snapshot_t s = {
        .imu_valid = true, .heading_deg = 359.9f, .roll_deg = -180.0f, .pitch_deg = 12.34f,
        .calib_sys = 3, .calib_mag = 1,
        .battery_ok = true, .volts = 12.345f, .amps = 1.5f, .mode = 'A', .arm_block = 0,
        .uptime_ms = 100U * 3600U * 1000U + 2U * 60000U + 3000U, .heap_free_bytes = 12345U, .presses = 7U,
    };

    /* IMU page: title, three angles, calib; extremes stay in the line. */
    size_t n = format_checked(UI_PAGE_IMU, &s, MAX_LINES);
    assert(n == 5U);
    assert(strncmp(lines[0], "IMU", 3) == 0);
    assert(page_has(n, "359.9 deg") && page_has(n, "-180.0 deg") && page_has(n, "12.3 deg"));
    assert(page_has(n, "Calib: SYS 3  MAG 1"));
    printf("IMU page:\n"); print_page(n);

    /* SYSTEM page: battery, mode, arm block, a 100 h uptime, heap, presses. */
    n = format_checked(UI_PAGE_SYSTEM, &s, MAX_LINES);
    assert(n == 7U);
    assert(strncmp(lines[0], "BATTERY + SYSTEM", 16) == 0);
    assert(page_has(n, "12.35 V") && page_has(n, "1.50 A"));
    assert(page_has(n, "Mode: AUTO") && page_has(n, "Arm block: none"));
    assert(page_has(n, "Uptime: 100:02:03") && page_has(n, "Heap free: 12 KB") && page_has(n, "PE4 presses: 7"));
    printf("SYSTEM page:\n"); print_page(n);

    /* No data: same line counts, the marker instead of numbers. */
    s.imu_valid = false; s.battery_ok = false; s.mode = 'x'; s.arm_block = 4;
    n = format_checked(UI_PAGE_IMU, &s, MAX_LINES);
    assert(n == 5U && page_has(n, "IMU: NO DATA") && !page_has(n, "deg"));
    n = format_checked(UI_PAGE_SYSTEM, &s, MAX_LINES);
    assert(n == 7U && page_has(n, "BATT: NO DATA") && !page_has(n, " V "));
    assert(page_has(n, "Mode: ?") && page_has(n, "Arm block: 4"));
    s.mode = 'S'; n = format_checked(UI_PAGE_SYSTEM, &s, MAX_LINES); assert(page_has(n, "Mode: STOP"));
    s.mode = 'M'; n = format_checked(UI_PAGE_SYSTEM, &s, MAX_LINES); assert(page_has(n, "Mode: MANUAL"));
    s.mode = 'B'; n = format_checked(UI_PAGE_SYSTEM, &s, MAX_LINES); assert(page_has(n, "Mode: BACK"));

    /* Garbage values are cut at the line width, never overflow. */
    s.imu_valid = true; s.battery_ok = true;
    s.heading_deg = 3.0e38f; s.volts = -3.0e38f; s.amps = 3.0e38f;
    s.uptime_ms = UINT32_MAX; s.heap_free_bytes = UINT32_MAX; s.presses = UINT32_MAX;
    assert(format_checked(UI_PAGE_IMU, &s, MAX_LINES) == 5U);
    n = format_checked(UI_PAGE_SYSTEM, &s, MAX_LINES);
    assert(n == 7U && page_has(n, "Uptime: 1193:02:47"));

    /* Fewer lines than the page has: cut, the first ones intact. */
    n = format_checked(UI_PAGE_SYSTEM, &s, 3U);
    assert(n == 3U && strncmp(lines[0], "BATTERY", 7) == 0 && strncmp(lines[2], "Mode:", 5) == 0);
    assert(format_checked(UI_PAGE_IMU, &s, 0U) == 0U);

    /* A page out of range is the IMU page; titles. */
    n = format_checked(UI_PAGE_COUNT, &s, MAX_LINES);
    assert(n == 5U && strncmp(lines[0], "IMU", 3) == 0);
    assert(strcmp(UiPages_Title(UI_PAGE_IMU), "IMU") == 0);
    assert(strcmp(UiPages_Title(200U), "IMU") == 0);
    assert(strcmp(UiPages_Title(UI_PAGE_SYSTEM), "BATTERY + SYSTEM") == 0);
    assert(UiPages_Format(UI_PAGE_IMU, NULL, lines, MAX_LINES) == 0U);

    /* Fixed point, no printf %f: rounding half away from zero, sign, clamp, NaN. */
    char f[16];
    assert(strcmp(UiPages_Fixed(f, sizeof f, -180.0f, 1U), "-180.0") == 0);
    assert(strcmp(UiPages_Fixed(f, sizeof f, 12.345f, 2U), "12.35") == 0);
    assert(strcmp(UiPages_Fixed(f, sizeof f, 10.8f, 2U), "10.80") == 0);
    assert(strcmp(UiPages_Fixed(f, sizeof f, 0.05f, 1U), "0.1") == 0);
    assert(strcmp(UiPages_Fixed(f, sizeof f, -0.04f, 1U), "0.0") == 0);
    assert(strcmp(UiPages_Fixed(f, sizeof f, -1.25f, 2U), "-1.25") == 0);
    assert(strcmp(UiPages_Fixed(f, sizeof f, 3.0e38f, 1U), "999999.0") == 0);
    assert(strcmp(UiPages_Fixed(f, sizeof f, 0.0f / 0.0f, 2U), "0.00") == 0);
    assert(strcmp(UiPages_Fixed(f, sizeof f, 306.02f, 0U), "306") == 0);

    printf("ui_pages_test: PASS\n");
    return 0;
}
