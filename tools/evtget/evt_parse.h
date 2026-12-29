/* evt_parse.h - format-level helpers for Prophesee event streams (no V4L2, no I/O).
 *
 * The GenX320 driver on the Raspberry Pi 5 delivers fixed-size MIPI frames
 * (4096 x 391 bytes). Only the start of each frame is valid: the data ends at an
 * "end of frame" marker (an OTHERS event, sub-type 0x019); whatever follows is
 * left over from earlier frames and must be dropped. Markers, from Prophesee's
 * rpi-sensor-drivers README:
 *     EVT3  : 16-bit word 0xE019
 *     EVT21 : 64-bit word 0xEXXXX019XXXXXXXX
 *     EVT2  : 32-bit word 0xEXXXXX19
 * All words are little-endian.
 */
#ifndef EVT_PARSE_H
#define EVT_PARSE_H

#include <stddef.h>
#include <stdint.h>

typedef enum { EVT_FMT_EVT2 = 0, EVT_FMT_EVT21 = 1, EVT_FMT_EVT3 = 2 } evt_format_t;

/* Same numbering as the driver's "evt_format" control (0 EVT2, 1 EVT21, 2 EVT3). */
const char *evt_format_name(evt_format_t f);      /* "EVT2", "EVT21", "EVT3" */
const char *evt_format_version(evt_format_t f);   /* "2.0", "2.1", "3.0" (RAW header) */
int evt_format_from_string(const char *s, evt_format_t *out);  /* 0 ok, -1 unknown */
size_t evt_word_size(evt_format_t f);             /* 4, 8 or 2 bytes */

/* Number of valid bytes at the start of buf: up to (not including) the first
 * end-of-frame marker, or len rounded down to whole words if there is none. */
size_t evt_valid_length(evt_format_t f, const uint8_t *buf, size_t len);

/* Scan valid data for the camera's own time and count events.
 * last_time_us: sensor time (microseconds, from the last TIME_HIGH [+ TIME_LOW
 * for EVT3] word) or -1 if the chunk has no time word.
 * events: number of CD events (pixels) in the chunk. */
typedef struct {
    int64_t first_time_us;
    int64_t last_time_us;
    uint64_t events;
    uint64_t time_words;
} evt_scan_t;

void evt_scan(evt_format_t f, const uint8_t *buf, size_t len, evt_scan_t *out);

/* Initialize high and last to -1. Carry TIME_HIGH and wraps across buffer boundaries. */
typedef struct { int64_t high, last, wrap; } evt_clock_t;
void evt_scan_stream(evt_format_t f, evt_clock_t *clock, const uint8_t *buf, size_t len, evt_scan_t *out);

/* A picture of the events, for a live view. One byte per pixel: EVT_VIEW_NONE where nothing
 * happened, EVT_VIEW_ON where the brightness went up, EVT_VIEW_OFF where it went down (the last
 * event at a pixel wins). Feed it the valid data of each camera buffer, in order: an EVT3 row
 * address or vector can carry over from one buffer to the next, so that state is kept here. */
#define EVT_VIEW_NONE 128
#define EVT_VIEW_ON 255
#define EVT_VIEW_OFF 0

typedef struct {
    uint8_t *pix;       /* width * height bytes, owned by the caller */
    int width, height;
    uint64_t events;    /* events painted since the last evt_view_clear() */
    int y, x, pol;      /* EVT3 state: current row (-1 = not known yet), next vector column, vector polarity */
} evt_view_t;

void evt_view_init(evt_view_t *v, uint8_t *pix, int width, int height);   /* also clears the picture */
void evt_view_clear(evt_view_t *v);                                       /* start a new picture; keeps the EVT3 state */
void evt_view_paint(evt_view_t *v, evt_format_t f, const uint8_t *buf, size_t len);

#endif
