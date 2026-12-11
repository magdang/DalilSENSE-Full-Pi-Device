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
    /* no marker: whole buffer, rounded to words */
    {
        size_t v = evt_valid_length(EVT_FMT_EVT21, buf, 20);
        CHECK(v == 16, "no-marker length %zu, want 16", v);
    }
    printf(fails ? "%d check(s) failed\n" : "all checks passed\n", fails);
    return fails ? 1 : 0;
}
