#include "ui_pages.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    char (*lines)[UI_LINE_CHARS + 1];
    size_t max, n;
} ui_out_t;

/* Formats one line, cut at UI_LINE_CHARS and padded with spaces; past max_lines it writes nothing. */
__attribute__((format(printf, 2, 3)))
static void put(ui_out_t *out, const char *fmt, ...) {
    if (out->n >= out->max) return;
    char *line = out->lines[out->n++];
    va_list ap;
    va_start(ap, fmt);
    int len = vsnprintf(line, UI_LINE_CHARS + 1, fmt, ap);
    va_end(ap);
    if (len < 0) len = 0;
    if (len > UI_LINE_CHARS) len = UI_LINE_CHARS;
    memset(line + len, ' ', (size_t)(UI_LINE_CHARS - len));
    line[UI_LINE_CHARS] = '\0';
}

static const char *mode_name(char mode) {
    switch (mode) {
    case 'A': return "AUTO";
    case 'S': return "STOP";
    case 'M': return "MANUAL";
    case 'B': return "BACK";
    default:  return "?";
    }
}

const char *UiPages_Title(uint8_t page) {
    return page == UI_PAGE_SYSTEM ? "BATTERY + SYSTEM" : "IMU";
}

size_t UiPages_Format(uint8_t page, const ui_snapshot_t *snap, char lines[][UI_LINE_CHARS + 1], size_t max_lines) {
    if (snap == NULL || lines == NULL) return 0U;
    ui_out_t out = { lines, max_lines, 0U };
    put(&out, "%s  [%u/%u]", UiPages_Title(page), page == UI_PAGE_SYSTEM ? 2U : 1U, (unsigned)UI_PAGE_COUNT);

    if (page != UI_PAGE_SYSTEM) {
        if (snap->imu_valid) {
            put(&out, "Heading: %7.1f deg", (double)snap->heading_deg);
            put(&out, "Roll:    %7.1f deg", (double)snap->roll_deg);
            put(&out, "Pitch:   %7.1f deg", (double)snap->pitch_deg);
        } else {
            put(&out, "IMU: NO DATA");
            put(&out, "%s", "");
            put(&out, "%s", "");
        }
        put(&out, "Calib: SYS %u  MAG %u", (unsigned)snap->calib_sys, (unsigned)snap->calib_mag);
        return out.n;
    }

    if (snap->battery_ok) {
        put(&out, "Batt: %.2f V  %.2f A", (double)snap->volts, (double)snap->amps);
    } else {
        put(&out, "BATT: NO DATA");
    }
    put(&out, "Mode: %s", mode_name(snap->mode));
    if (snap->arm_block == 0U) {
        put(&out, "Arm block: none");
    } else {
        put(&out, "Arm block: %u", (unsigned)snap->arm_block);
    }
    unsigned long s = (unsigned long)(snap->uptime_ms / 1000U);
    put(&out, "Uptime: %02lu:%02lu:%02lu", s / 3600UL, (s / 60UL) % 60UL, s % 60UL);
    put(&out, "Heap free: %lu KB", (unsigned long)(snap->heap_free_bytes / 1024U));
    put(&out, "PE4 presses: %lu", (unsigned long)snap->presses);
    return out.n;
}
