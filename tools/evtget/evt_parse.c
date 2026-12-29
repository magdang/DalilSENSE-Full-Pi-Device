/* evt_parse.c - see evt_parse.h. Plain C (gcc or clang), builds anywhere (also on the Mac for tests).
 *
 * Event layouts (Prophesee documentation for EVT 2.0 / 2.1 / 3.0):
 *  EVT2  (32-bit): [31:28] type  0 CD_OFF, 1 CD_ON, 8 TIME_HIGH, 0xA EXT_TRIGGER, 0xE OTHERS
 *                  CD: [27:22] t LSB, [21:11] x, [10:0] y; TIME_HIGH: [27:0] = t[33:6]
 *  EVT21 (64-bit): [63:60] type  0 EVT_NEG, 1 EVT_POS, 8 EVT_TIME_HIGH, 0xA, 0xE OTHERS
 *                  CD: [59:54] t LSB, [53:43] x (multiple of 32), [42:32] y,
 *                      [31:0] valid mask (bit i = pixel x+i); TIME_HIGH: [59:32] = t[33:6]
 *  EVT3  (16-bit): [15:12] type  0 ADDR_Y, 2 ADDR_X, 3 VECT_BASE_X, 4 VECT_12, 5 VECT_8,
 *                  6 TIME_LOW (t[11:0]), 8 TIME_HIGH (t[23:12]), 0xA EXT_TRIGGER, 0xE OTHERS,
 *                  7 CONTINUED_4, 0xF CONTINUED_12
 *                  ADDR_X = 1 event; VECT_12 = up to 12 events (bit mask), VECT_8 = up to 8.
 */
#include "evt_parse.h"

#include <string.h>

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t rd64(const uint8_t *p) { return (uint64_t)rd32(p) | ((uint64_t)rd32(p + 4) << 32); }

static int popcount32(uint32_t v) {
    int n = 0;
    while (v) { v &= v - 1; n++; }
    return n;
}

const char *evt_format_name(evt_format_t f) {
    switch (f) {
    case EVT_FMT_EVT2: return "EVT2";
    case EVT_FMT_EVT21: return "EVT21";
    case EVT_FMT_EVT3: return "EVT3";
    }
    return "?";
}

const char *evt_format_version(evt_format_t f) {
    switch (f) {
    case EVT_FMT_EVT2: return "2.0";
    case EVT_FMT_EVT21: return "2.1";
    case EVT_FMT_EVT3: return "3.0";
    }
    return "?";
}

int evt_format_from_string(const char *s, evt_format_t *out) {
    if (!strcmp(s, "evt2") || !strcmp(s, "EVT2") || !strcmp(s, "0")) { *out = EVT_FMT_EVT2; return 0; }
    if (!strcmp(s, "evt21") || !strcmp(s, "EVT21") || !strcmp(s, "1")) { *out = EVT_FMT_EVT21; return 0; }
    if (!strcmp(s, "evt3") || !strcmp(s, "EVT3") || !strcmp(s, "2")) { *out = EVT_FMT_EVT3; return 0; }
    return -1;
}

size_t evt_word_size(evt_format_t f) {
    switch (f) {
    case EVT_FMT_EVT2: return 4;
    case EVT_FMT_EVT21: return 8;
    case EVT_FMT_EVT3: return 2;
    }
    return 1;
}

size_t evt_valid_length(evt_format_t f, const uint8_t *buf, size_t len) {
    size_t ws = evt_word_size(f);
    size_t n = len / ws;
    for (size_t i = 0; i < n; i++) {
        const uint8_t *p = buf + i * ws;
        switch (f) {
        case EVT_FMT_EVT3:
            if (rd16(p) == 0xE019) return i * ws;
            break;
        case EVT_FMT_EVT2: {
            uint32_t w = rd32(p);
            if ((w >> 28) == 0xE && (w & 0xFF) == 0x19) return i * ws;
            break;
        }
        case EVT_FMT_EVT21: {
            uint64_t w = rd64(p);
            if ((w >> 60) == 0xE && ((w >> 32) & 0xFFF) == 0x019) return i * ws;
            break;
        }
        }
    }
    return n * ws;
}

static void note_time(evt_scan_t *o, int64_t t) {
    if (o->first_time_us < 0) o->first_time_us = t;
    o->last_time_us = t;
    o->time_words++;
}

static void scan_high(evt_clock_t *clock, int64_t high, int64_t range) {
    if (clock->high >= 0 && high < clock->high - range / 2) clock->wrap += range;
    clock->high = high;
}

void evt_scan_stream(evt_format_t f, evt_clock_t *clock, const uint8_t *buf, size_t len, evt_scan_t *o) {
    memset(o, 0, sizeof(*o));
    o->first_time_us = o->last_time_us = -1;
    size_t ws = evt_word_size(f);
    size_t n = len / ws;

    if (f == EVT_FMT_EVT21) {
        for (size_t i = 0; i < n; i++) {
            uint64_t w = rd64(buf + i * 8);
            unsigned type = (unsigned)(w >> 60);
            if (type == 0 || type == 1) o->events += (uint64_t)popcount32((uint32_t)w);
            else if (type == 8) {
                scan_high(clock, (int64_t)((w >> 32) & 0x0FFFFFFFULL) << 6, 1LL << 34);
                note_time(o, clock->high + clock->wrap);
            }
        }
    } else if (f == EVT_FMT_EVT2) {
        for (size_t i = 0; i < n; i++) {
            uint32_t w = rd32(buf + i * 4);
            unsigned type = w >> 28;
            if (type == 0 || type == 1) o->events++;
            else if (type == 8) {
                scan_high(clock, (int64_t)(w & 0x0FFFFFFF) << 6, 1LL << 34);
                note_time(o, clock->high + clock->wrap);
            }
        }
    } else if (f == EVT_FMT_EVT3) {
        for (size_t i = 0; i < n; i++) {
            uint16_t w = rd16(buf + i * 2);
            unsigned type = w >> 12;
            switch (type) {
            case 0x2: o->events++; break;                                   /* EVT_ADDR_X */
            case 0x4: o->events += (uint64_t)popcount32(w & 0x0FFF); break; /* VECT_12 */
            case 0x5: o->events += (uint64_t)popcount32(w & 0x00FF); break; /* VECT_8 */
            case 0x8: scan_high(clock, (int64_t)(w & 0x0FFF) << 12, 1LL << 24); break;
            case 0x6:                                                       /* TIME_LOW */
                if (clock->high >= 0) note_time(o, clock->wrap + (clock->high | (w & 0x0FFF)));
                break;
            default: break;
            }
        }
    }
    if (o->last_time_us >= 0) clock->last = o->last_time_us;
    else if (len) o->first_time_us = o->last_time_us = clock->last;
}

void evt_scan(evt_format_t f, const uint8_t *buf, size_t len, evt_scan_t *o) {
    evt_clock_t clock = {.high = -1, .last = -1};
    evt_scan_stream(f, &clock, buf, len, o);
}

/* ------------------------------------------------------------ live picture */
void evt_view_init(evt_view_t *v, uint8_t *pix, int width, int height) {
    memset(v, 0, sizeof(*v));
    v->pix = pix;
    v->width = width;
    v->height = height;
    v->y = -1;
    evt_view_clear(v);
}

void evt_view_clear(evt_view_t *v) {
    memset(v->pix, EVT_VIEW_NONE, (size_t)v->width * (size_t)v->height);
    v->events = 0;
}

static void view_dot(evt_view_t *v, int x, int y, int on) {
    if (x < 0 || x >= v->width || y < 0 || y >= v->height) return;   /* not a pixel of this sensor */
    v->pix[(size_t)y * (size_t)v->width + (size_t)x] = on ? EVT_VIEW_ON : EVT_VIEW_OFF;
    v->events++;
}

void evt_view_paint(evt_view_t *v, evt_format_t f, const uint8_t *buf, size_t len) {
    size_t n = len / evt_word_size(f);

    if (f == EVT_FMT_EVT21) {                  /* one word = up to 32 pixels of one row */
        for (size_t i = 0; i < n; i++) {
            uint64_t w = rd64(buf + i * 8);
            unsigned type = (unsigned)(w >> 60);
            if (type > 1) continue;
            int x = (int)((w >> 43) & 0x7FF), y = (int)((w >> 32) & 0x7FF);
            for (uint32_t m = (uint32_t)w; m; m &= m - 1) view_dot(v, x + __builtin_ctz(m), y, (int)type);
        }
    } else if (f == EVT_FMT_EVT2) {            /* one word = one pixel */
        for (size_t i = 0; i < n; i++) {
            uint32_t w = rd32(buf + i * 4);
            unsigned type = w >> 28;
            if (type <= 1) view_dot(v, (int)((w >> 11) & 0x7FF), (int)(w & 0x7FF), (int)type);
        }
    } else {                                   /* EVT3: row, then single pixels or vectors of pixels */
        for (size_t i = 0; i < n; i++) {
            uint16_t w = rd16(buf + i * 2);
            switch (w >> 12) {
            case 0x0: v->y = w & 0x7FF; break;                                        /* EVT_ADDR_Y */
            case 0x2: view_dot(v, w & 0x7FF, v->y, (w >> 11) & 1); break;             /* EVT_ADDR_X: one pixel */
            case 0x3: v->x = w & 0x7FF; v->pol = (w >> 11) & 1; break;                /* VECT_BASE_X */
            case 0x4:                                                                 /* VECT_12 */
                for (unsigned m = w & 0x0FFFu; m; m &= m - 1) view_dot(v, v->x + __builtin_ctz(m), v->y, v->pol);
                v->x += 12;
                break;
            case 0x5:                                                                 /* VECT_8 */
                for (unsigned m = w & 0x00FFu; m; m &= m - 1) view_dot(v, v->x + __builtin_ctz(m), v->y, v->pol);
                v->x += 8;
                break;
            default: break;
            }
        }
    }
}
