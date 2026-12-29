/* test_parse.c - checks evt_parse.c on hand-built frames. Runs on the Mac or the Pi:
 *     make test
 */
#include "evt_parse.h"

#include <stdio.h>
#include <string.h>

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

static void put16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static void put32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (v >> (8 * i)) & 0xFF; }
static void put64(uint8_t *p, uint64_t v) { for (int i = 0; i < 8; i++) p[i] = (v >> (8 * i)) & 0xFF; }

static uint64_t w21(unsigned type, unsigned x, unsigned y, uint32_t mask) {
    return ((uint64_t)type << 60) | ((uint64_t)x << 43) | ((uint64_t)y << 32) | mask;
}

int main(void) {
    uint8_t buf[256];

    /* EVT21: TIME_HIGH(1000 -> 64000 us), 2 pixels ON, 1 pixel OFF, marker, then stale data */
    memset(buf, 0, sizeof buf);
    put64(buf + 0, ((uint64_t)8 << 60) | ((uint64_t)1000 << 32));
    put64(buf + 8, w21(1, 64, 10, 0x5));
    put64(buf + 16, w21(0, 288, 319, 0x80000000u));
    put64(buf + 24, ((uint64_t)0xE << 60) | ((uint64_t)0x019 << 32));   /* end of frame */
    put64(buf + 32, w21(1, 0, 0, 0xFFFFFFFFu));                         /* stale */
    {
        size_t v = evt_valid_length(EVT_FMT_EVT21, buf, sizeof buf);
        CHECK(v == 24, "evt21 valid length %zu, want 24", v);
        evt_scan_t s; evt_scan(EVT_FMT_EVT21, buf, v, &s);
        CHECK(s.events == 3, "evt21 events %llu, want 3", (unsigned long long)s.events);
        CHECK(s.last_time_us == 64000, "evt21 time %lld, want 64000", (long long)s.last_time_us);
    }
    /* the first frame decoded from the real camera on 2026-11-24 (EVT21) */
    {
        const uint8_t real[32] = {0x00,0x00,0x00,0x00,0x85,0x09,0x00,0x80, 0x00,0x40,0x00,0x00,0xa6,0x00,0x00,0x18,
                                  0x01,0x00,0x00,0x00,0x5c,0x00,0x04,0x08, 0x00,0x04,0x00,0x00,0xe6,0x00,0x83,0x1a};
        size_t v = evt_valid_length(EVT_FMT_EVT21, real, sizeof real);
        evt_scan_t s; evt_scan(EVT_FMT_EVT21, real, v, &s);
        CHECK(v == 32, "real evt21 valid length %zu, want 32", v);
        CHECK(s.events == 3, "real evt21 events %llu, want 3", (unsigned long long)s.events);
        CHECK(s.last_time_us == ((int64_t)0x80000985 & 0x0FFFFFFF) << 6, "real evt21 time %lld", (long long)s.last_time_us);
    }
    /* EVT2: TIME_HIGH(5 -> 320 us), ON, OFF, marker, stale */
    memset(buf, 0, sizeof buf);
    put32(buf + 0, (8u << 28) | 5);
    put32(buf + 4, (1u << 28) | (5u << 11) | 6);
    put32(buf + 8, (0u << 28) | (300u << 11) | 2);
    put32(buf + 12, (0xEu << 28) | 0x19);
    put32(buf + 16, (1u << 28) | 7);
    {
        size_t v = evt_valid_length(EVT_FMT_EVT2, buf, sizeof buf);
        CHECK(v == 12, "evt2 valid length %zu, want 12", v);
        evt_scan_t s; evt_scan(EVT_FMT_EVT2, buf, v, &s);
        CHECK(s.events == 2, "evt2 events %llu, want 2", (unsigned long long)s.events);
        CHECK(s.last_time_us == 320, "evt2 time %lld, want 320", (long long)s.last_time_us);
    }
    /* EVT3: TIME_HIGH(3), TIME_LOW(7) -> 3*4096+7, ADDR_Y, ADDR_X (1), VECT_BASE_X, VECT_12 (3 bits), marker, stale */
    memset(buf, 0, sizeof buf);
    put16(buf + 0, 0x8003);
    put16(buf + 2, 0x6007);
    put16(buf + 4, 0x0000 | 100);
    put16(buf + 6, 0x2000 | 0x800 | 50);
    put16(buf + 8, 0x3000 | 60);
    put16(buf + 10, 0x4000 | 0x007);
    put16(buf + 12, 0xE019);
    put16(buf + 14, 0x2000 | 1);
    {
        size_t v = evt_valid_length(EVT_FMT_EVT3, buf, sizeof buf);
        CHECK(v == 12, "evt3 valid length %zu, want 12", v);
        evt_scan_t s; evt_scan(EVT_FMT_EVT3, buf, v, &s);
        CHECK(s.events == 4, "evt3 events %llu, want 4", (unsigned long long)s.events);
        CHECK(s.last_time_us == 3 * 4096 + 7, "evt3 time %lld, want %d", (long long)s.last_time_us, 3 * 4096 + 7);
    }
    /* Split on whole words, including between TIME_HIGH and TIME_LOW on either side of the wrap. */
    {
        uint8_t stream[12];
        const uint16_t words[] = {0x8FFF, 0x6FFE, 0x2001, 0x8000, 0x6002, 0x2002};
        for (size_t i = 0; i < sizeof words / sizeof *words; i++) put16(stream + i * 2, words[i]);
        const int64_t wrap = 1LL << 24;
        evt_clock_t clock = {.high = -1, .last = -1};
        evt_scan_t s;
        evt_scan_stream(EVT_FMT_EVT3, &clock, stream, 2, &s);
        CHECK(s.time_words == 0 && s.last_time_us == -1, "evt3 split: TIME_HIGH alone supplied a timestamp");
        evt_scan_stream(EVT_FMT_EVT3, &clock, stream + 2, 4, &s);
        CHECK(s.events == 1 && s.time_words == 1 && s.first_time_us == wrap - 2 && s.last_time_us == wrap - 2,
              "evt3 split: TIME_LOW lost the previous buffer's TIME_HIGH");
        evt_scan_stream(EVT_FMT_EVT3, &clock, stream + 6, 2, &s);
        CHECK(s.time_words == 0 && s.last_time_us == wrap - 2, "evt3 wrap: last complete timestamp lost");
        evt_scan_stream(EVT_FMT_EVT3, &clock, stream + 8, 4, &s);
        CHECK(s.events == 1 && s.time_words == 1 && s.first_time_us == wrap + 2 && s.last_time_us == wrap + 2,
              "evt3 split: timestamp did not unwrap across buffers");
        evt_scan_stream(EVT_FMT_EVT3, &clock, stream + 10, 2, &s);
        CHECK(s.events == 1 && s.time_words == 0 && s.last_time_us == wrap + 2,
              "evt3 split: event-only buffer lost the previous timestamp");
    }
    /* live picture, EVT3: the same frame gives 4 dots; the row and the vector carry over to the next buffer */
    {
        static uint8_t pix[320 * 320];
        evt_view_t view;
        evt_view_init(&view, pix, 320, 320);
        CHECK(pix[0] == EVT_VIEW_NONE && pix[320 * 320 - 1] == EVT_VIEW_NONE, "evt3 view not cleared");
        evt_view_paint(&view, EVT_FMT_EVT3, buf, 12);
        CHECK(view.events == 4, "evt3 view events %llu, want 4", (unsigned long long)view.events);
        CHECK(pix[100 * 320 + 50] == EVT_VIEW_ON, "evt3 view: single ON pixel (50,100) is %d", pix[100 * 320 + 50]);
        CHECK(pix[100 * 320 + 60] == EVT_VIEW_OFF && pix[100 * 320 + 61] == EVT_VIEW_OFF && pix[100 * 320 + 62] == EVT_VIEW_OFF,
              "evt3 view: vector pixels 60..62 of row 100");
        CHECK(pix[100 * 320 + 63] == EVT_VIEW_NONE, "evt3 view: pixel 63 of row 100 painted");
        uint8_t more[8];
        put16(more + 0, 0x5000 | 0x081);          /* VECT_8, next buffer: columns 72 and 79 (60 + 12 + 0 / + 7), still row 100, OFF */
        put16(more + 2, 0x0000 | 319);            /* row 319 */
        put16(more + 4, 0x2000 | 0x800 | 319);    /* ON at (319,319) */
        put16(more + 6, 0x2000 | 0x800 | 320);    /* column 320 does not exist: ignored */
        evt_view_paint(&view, EVT_FMT_EVT3, more, sizeof more);
        CHECK(pix[100 * 320 + 72] == EVT_VIEW_OFF && pix[100 * 320 + 79] == EVT_VIEW_OFF, "evt3 view: vector did not carry over");
        CHECK(pix[319 * 320 + 319] == EVT_VIEW_ON, "evt3 view: corner pixel");
        CHECK(view.events == 7, "evt3 view events %llu, want 7", (unsigned long long)view.events);
        put16(more + 0, 0x2000 | 50);             /* OFF at (50, row 319): the last event at a pixel wins */
        put16(more + 2, 0x2000 | 0x800 | 50);     /* then ON at the same pixel */
        evt_view_paint(&view, EVT_FMT_EVT3, more, 4);
        CHECK(pix[319 * 320 + 50] == EVT_VIEW_ON, "evt3 view: last event should win");
        evt_view_clear(&view);
        CHECK(view.events == 0 && pix[100 * 320 + 50] == EVT_VIEW_NONE, "evt3 view: clear");
        put16(more + 0, 0x2000 | 0x800 | 7);      /* the row (319) is still known after a clear */
        evt_view_paint(&view, EVT_FMT_EVT3, more, 2);
        CHECK(pix[319 * 320 + 7] == EVT_VIEW_ON, "evt3 view: row lost by clear");

        /* a picture that starts before any row address: nothing is painted until the row is known */
        evt_view_init(&view, pix, 320, 320);
        put16(more + 0, 0x2000 | 0x800 | 5);
        evt_view_paint(&view, EVT_FMT_EVT3, more, 2);
        CHECK(view.events == 0, "evt3 view: painted without a row");

        /* EVT21: pixels 64 and 66 of row 10 ON, pixel 288 + 31 = 319 of row 319 OFF */
        uint8_t b21[16];
        put64(b21 + 0, w21(1, 64, 10, 0x5));
        put64(b21 + 8, w21(0, 288, 319, 0x80000000u));
        evt_view_init(&view, pix, 320, 320);
        evt_view_paint(&view, EVT_FMT_EVT21, b21, sizeof b21);
        CHECK(view.events == 3, "evt21 view events %llu, want 3", (unsigned long long)view.events);
        CHECK(pix[10 * 320 + 64] == EVT_VIEW_ON && pix[10 * 320 + 66] == EVT_VIEW_ON && pix[10 * 320 + 65] == EVT_VIEW_NONE, "evt21 view: row 10");
        CHECK(pix[319 * 320 + 319] == EVT_VIEW_OFF, "evt21 view: corner pixel");

        /* EVT2: ON at (5,6), OFF at (300,2) */
        uint8_t b2[8];
        put32(b2 + 0, (1u << 28) | (5u << 11) | 6);
        put32(b2 + 4, (0u << 28) | (300u << 11) | 2);
        evt_view_init(&view, pix, 320, 320);
        evt_view_paint(&view, EVT_FMT_EVT2, b2, sizeof b2);
        CHECK(view.events == 2 && pix[6 * 320 + 5] == EVT_VIEW_ON && pix[2 * 320 + 300] == EVT_VIEW_OFF, "evt2 view");
    }
    /* no marker: whole buffer, rounded to words */
    {
        size_t v = evt_valid_length(EVT_FMT_EVT21, buf, 20);
        CHECK(v == 16, "no-marker length %zu, want 16", v);
    }
    printf(fails ? "%d check(s) failed\n" : "all checks passed\n", fails);
    return fails ? 1 : 0;
}
