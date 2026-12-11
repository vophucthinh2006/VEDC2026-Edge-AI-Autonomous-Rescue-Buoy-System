#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Text for the ST7735 status pages: uiTask copies a ui_snapshot_t under its mutex, then draws the
   lines this module formats with the 5x7 font. Pure C, no HAL or RTOS: host tests in Tests/. */
#define UI_LINE_CHARS 26 /* 160 px / 6 px per glyph */

enum { UI_PAGE_IMU, UI_PAGE_SYSTEM, UI_PAGE_COUNT };

typedef struct {
    bool imu_valid;
    float heading_deg, roll_deg, pitch_deg;
    uint8_t calib_sys, calib_mag;   /* BNO055 system and magnetometer calibration, 0..3 */
    bool battery_ok;
    float volts, amps;
    char mode;            /* 'A' auto, 'S' stop, 'M' manual, 'B' back, other = '?' */
    uint8_t arm_block;    /* 0 = none; else a code shown as number */
    uint32_t uptime_ms;
    uint32_t heap_free_bytes;
    uint32_t presses;     /* PE4 confirm presses */
} ui_snapshot_t;

/* Writes up to max_lines lines for page (out of range = UI_PAGE_IMU), returns how many it wrote.
   Every line is exactly UI_LINE_CHARS characters, space padded so a redraw covers the old text,
   then '\0'. A page always gives the same line count, data or not. */
size_t UiPages_Format(uint8_t page, const ui_snapshot_t *snap, char lines[][UI_LINE_CHARS + 1], size_t max_lines);
const char *UiPages_Title(uint8_t page);

/* value with `decimals` (0..3) digits after the point, rounded half away from zero, into buf: the
   integer arithmetic replaces printf's %f (newlib's float formatter mallocs and, in Proteus' CM4
   model, sometimes miscomputes and calls abort()). |value| is clamped to 999999. Returns buf. */
char *UiPages_Fixed(char *buf, size_t size, float value, unsigned decimals);
