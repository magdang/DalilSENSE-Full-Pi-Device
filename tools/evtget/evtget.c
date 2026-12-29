/* evtget - record the Prophesee GenX320 event camera on a Raspberry Pi 5 (DalilSENSE).
 *
 * Reads the camera through V4L2 (memory-mapped buffers), keeps only the valid
 * part of each MIPI frame (up to the end-of-frame marker) and writes:
 *   <out>/events.raw   text header ("% ..." lines) + the raw event stream
 *   <out>/frames.csv   one line per camera buffer: when it arrived and where it is in events.raw
 *   <out>/run.json     settings, camera controls, counters, why it stopped
 * A separate writer thread does the disk writes, so a slow SD card never stalls capture.
 *
 *   evtget -o DIR [-s SECONDS] [-d /dev/video0] [-f auto|evt21|evt3|evt2] [--set-format evt3]
 *          [--view /dev/shm/evtget_view.bin] [--preview /dev/shm/evtget_latest.bin]
 *          [--ctrl bias_diff_on=35] [--erc 2000000] [--roi X,Y,W,H [--roni] | --roi off]
 *          [--min-free-gb 2] [--ring-mb 256] [-q]
 *   evtget -l --view /dev/shm/evtget_view.bin           # live only, nothing saved
 *
 * Live view, two ways (both replace a small file, best kept in RAM under /dev/shm):
 *   --view FILE      a picture of the events, 30 times a second (--view-fps). 32-byte header, then
 *                    width * height bytes: 128 no event, 255 brightness up, 0 brightness down.
 *                    Header, little-endian: "EVV1", u16 width, u16 height, u64 mono_ns (time of the
 *                    newest camera buffer in the picture, CLOCK_MONOTONIC), u32 events in the
 *                    picture, u32 picture number, 8 bytes zero. The dashboard shows these.
 *   --preview FILE   the raw event data since the last update, about 15 times a second; the reader
 *                    decodes it (evt_live.py does).
 *
 * Needs the camera's capture path set up first (Prophesee's rp5_setup_v4l.sh).
 * Build: make      Test the parser anywhere: make test
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <getopt.h>
#include <limits.h>
#include <linux/media.h>
#include <linux/videodev2.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/sysmacros.h>
#include <time.h>
#include <unistd.h>

#include "evt_parse.h"

#define EVTGET_VERSION "0.2"
#define SENSOR_W 320
#define SENSOR_H 320
#define MAX_BUFS 32
#define INDEX_CAP 65536

/* ------------------------------------------------------------------ helpers */
static volatile sig_atomic_t g_stop = 0;
static void on_signal(int sig) { (void)sig; g_stop = 1; }

static int64_t now_ns(clockid_t c) {
    struct timespec ts;
    clock_gettime(c, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static int xioctl(int fd, unsigned long req, void *arg) {
    int r;
    do { r = ioctl(fd, req, arg); } while (r == -1 && errno == EINTR);
    return r;
}

static void json_str(FILE *f, const char *s) {
    fputc('"', f);
    for (; *s; s++) {
        if (*s == '"' || *s == '\\') fputc('\\', f);
        if ((unsigned char)*s >= 0x20) fputc(*s, f);
    }
    fputc('"', f);
}

/* Write v as n little-endian bytes. */
static void put_le(uint8_t *p, uint64_t v, int n) {
    for (int i = 0; i < n; i++) p[i] = (uint8_t)(v >> (8 * i));
}

/* Replace the --view file with the picture: written under a temporary name, then renamed, so a
 * reader always finds a whole picture. Returns 0, or -1 if the file could not be written. */
static int write_view(const char *path, const char *tmp, const evt_view_t *v, int64_t mono_ns, uint32_t number) {
    uint8_t h[32] = {'E', 'V', 'V', '1'};
    put_le(h + 4, (uint64_t)v->width, 2);
    put_le(h + 6, (uint64_t)v->height, 2);
    put_le(h + 8, (uint64_t)mono_ns, 8);
    put_le(h + 16, v->events > 0xFFFFFFFFu ? 0xFFFFFFFFu : v->events, 4);
    put_le(h + 20, number, 4);
    FILE *f = fopen(tmp, "wb");
    if (!f) return -1;
    size_t px = (size_t)v->width * (size_t)v->height;
    int ok = fwrite(h, 1, sizeof h, f) == sizeof h && fwrite(v->pix, 1, px, f) == px;
    ok = fclose(f) == 0 && ok;
    return ok && rename(tmp, path) == 0 ? 0 : -1;
}

/* mkdir -p: create the folder and any missing parents. */
static int mkdir_p(const char *dir) {
    char tmp[1024];
    snprintf(tmp, sizeof tmp, "%s", dir);
    for (char *p = tmp + 1; *p; p++) {
        if (*p != '/') continue;
        *p = 0;
        if (mkdir(tmp, 0755) && errno != EEXIST) return -1;
        *p = '/';
    }
    return (mkdir(tmp, 0755) && errno != EEXIST) ? -1 : 0;
}

static void read_cmd(const char *cmd, char *out, size_t n) {
    out[0] = 0;
    FILE *p = popen(cmd, "r");
    if (!p) return;
    if (fgets(out, (int)n, p)) out[strcspn(out, "\r\n")] = 0;
    pclose(p);
}

/* ----------------------------------------------------- camera sub-device */
static dev_t device_number(const char *path) {
    struct stat st;
    return stat(path, &st) == 0 && S_ISCHR(st.st_mode) ? st.st_rdev : 0;
}

static int device_path(const char *pattern, dev_t number, char *path, size_t size) {
    glob_t nodes = {0};
    int found = 0;
    if (number && glob(pattern, 0, NULL, &nodes) == 0) {
        for (size_t i = 0; i < nodes.gl_pathc; i++) {
            if (strlen(nodes.gl_pathv[i]) >= size || device_number(nodes.gl_pathv[i]) != number) continue;
            strcpy(path, nodes.gl_pathv[i]);
            found = 1;
            break;
        }
    }
    globfree(&nodes);
    return found;
}

static int linked(int fd, const struct media_entity_desc *source, uint32_t sink) {
    if (!source->links) return 0;
    struct media_link_desc *links = calloc(source->links, sizeof *links);
    if (!links) return 0;
    struct media_links_enum list = {.entity = source->id, .links = links};
    int enabled = 0;
    if (xioctl(fd, MEDIA_IOC_ENUM_LINKS, &list) == 0) {
        for (unsigned i = 0; i < source->links; i++) {
            if (links[i].source.entity == source->id && links[i].sink.entity == sink &&
                (links[i].flags & MEDIA_LNK_FL_ENABLED)) enabled = 1;
        }
    }
    free(links);
    return enabled;
}

/* Match the enabled GenX320 -> CSI-2 -> channel 0 path configured by rp5_setup_v4l.sh. */
static int find_camera(dev_t wanted, dev_t *video, dev_t *sensor) {
    glob_t media = {0};
    int matches = 0;
    if (glob("/dev/media[0-9]*", 0, NULL, &media) == 0) {
        for (size_t i = 0; i < media.gl_pathc; i++) {
            int fd = open(media.gl_pathv[i], O_RDONLY | O_CLOEXEC);
            if (fd < 0) continue;
            struct media_entity_desc csi = {0}, capture = {0};
            struct media_entity_desc e = {.id = MEDIA_ENT_ID_FLAG_NEXT};
            while (xioctl(fd, MEDIA_IOC_ENUM_ENTITIES, &e) == 0) {
                if (!strcmp(e.name, "csi2")) csi = e;
                if (!strcmp(e.name, "rp1-cfe-csi2_ch0")) capture = e;
                e.id |= MEDIA_ENT_ID_FLAG_NEXT;
            }
            dev_t node = makedev(capture.dev.major, capture.dev.minor);
            if (node && (!wanted || node == wanted) && csi.id && linked(fd, &csi, capture.id)) {
                e = (struct media_entity_desc){.id = MEDIA_ENT_ID_FLAG_NEXT};
                while (xioctl(fd, MEDIA_IOC_ENUM_ENTITIES, &e) == 0) {
                    if (e.type == MEDIA_ENT_T_V4L2_SUBDEV_SENSOR && !strncmp(e.name, "genx320 ", 8) &&
                        linked(fd, &e, csi.id)) {
                        *video = node;
                        *sensor = makedev(e.dev.major, e.dev.minor);
                        matches++;
                    }
                    e.id |= MEDIA_ENT_ID_FLAG_NEXT;
                }
            }
            close(fd);
        }
    }
    globfree(&media);
    return matches;
}

/* Read / write one control through the extended API (works for 64-bit controls like erc_rate). */
static int ctrl_get(int fd, uint32_t id, uint32_t type, int64_t *v) {
    struct v4l2_ext_control c;
    struct v4l2_ext_controls cs;
    memset(&c, 0, sizeof c);
    memset(&cs, 0, sizeof cs);
    c.id = id;
    cs.count = 1;
    cs.controls = &c;
    if (xioctl(fd, VIDIOC_G_EXT_CTRLS, &cs)) return -1;
    *v = (type == V4L2_CTRL_TYPE_INTEGER64) ? c.value64 : c.value;
    return 0;
}

static int ctrl_set(int fd, uint32_t id, uint32_t type, int64_t v) {
    struct v4l2_ext_control c;
    struct v4l2_ext_controls cs;
    memset(&c, 0, sizeof c);
    memset(&cs, 0, sizeof cs);
    c.id = id;
    if (type == V4L2_CTRL_TYPE_INTEGER64) c.value64 = v; else c.value = (int32_t)v;
    cs.count = 1;
    cs.controls = &c;
    return xioctl(fd, VIDIOC_S_EXT_CTRLS, &cs);
}

/* Set erc_enable and erc_rate in ONE call. The GenX320 driver only applies a new rate
 * when both change together while streaming, and it resets the rate at every stream
 * start, so this must run after STREAMON. */
static int erc_apply(int fd, uint32_t en_id, uint32_t rate_id, int enable, int64_t rate) {
    struct v4l2_ext_control c[2];
    struct v4l2_ext_controls cs;
    memset(c, 0, sizeof c);
    memset(&cs, 0, sizeof cs);
    c[0].id = en_id;
    c[0].value = enable;
    c[1].id = rate_id;
    c[1].value64 = rate;
    cs.count = 2;
    cs.controls = c;
    return xioctl(fd, VIDIOC_S_EXT_CTRLS, &cs);
}

/* Region of interest. The GenX320 driver's "roi_set" control is a block of its own kind: a count and up to
 * 18 windows (struct roi_set in the driver's drivers/api.h, prophesee-ai/linux-sensor-drivers). The camera
 * then reports events only from inside the window, or with "roi_roni" = 1 only from outside it. The driver
 * keeps the block and writes it to the sensor at every stream start, so it is set before streaming.
 * A count of 0 switches the region off. Returns a short status; never fatal: a driver whose block has
 * another size is left alone. */
struct psee_roi { uint32_t x, y, width, height; };
struct psee_roi_set { uint32_t n; struct psee_roi rois[18]; };

static const char *roi_apply(int fd, int on, uint32_t x, uint32_t y, uint32_t w, uint32_t h, int roni) {
    struct v4l2_query_ext_ctrl q;
    uint32_t set_id = 0, roni_id = 0, roni_type = 0;
    memset(&q, 0, sizeof q);
    q.id = V4L2_CTRL_FLAG_NEXT_CTRL | V4L2_CTRL_FLAG_NEXT_COMPOUND;
    while (fd >= 0 && xioctl(fd, VIDIOC_QUERY_EXT_CTRL, &q) == 0) {
        if (!strcmp(q.name, "roi_set")) {
            if (q.elem_size != sizeof(struct psee_roi_set) || q.elems != 1) return "failed: this driver's roi_set has another layout";
            set_id = q.id;
        } else if (!strcmp(q.name, "roi_roni")) {
            roni_id = q.id;
            roni_type = q.type;
        }
        q.id |= V4L2_CTRL_FLAG_NEXT_CTRL | V4L2_CTRL_FLAG_NEXT_COMPOUND;
    }
    if (!set_id) return "failed: camera has no roi_set control";
    if (roni_id) {
        if (ctrl_set(fd, roni_id, roni_type, on && roni)) return "failed to set roi_roni";
    } else if (on && roni) {
        return "failed: camera has no roi_roni control";
    }
    struct psee_roi_set rs;
    struct v4l2_ext_control c;
    struct v4l2_ext_controls cs;
    memset(&rs, 0, sizeof rs);
    memset(&c, 0, sizeof c);
    memset(&cs, 0, sizeof cs);
    if (on) {
        rs.n = 1;
        rs.rois[0].x = x; rs.rois[0].y = y; rs.rois[0].width = w; rs.rois[0].height = h;
    }
    c.id = set_id;
    c.size = sizeof rs;
    c.ptr = &rs;
    cs.count = 1;
    cs.controls = &c;
    if (xioctl(fd, VIDIOC_S_EXT_CTRLS, &cs)) return on ? "failed to set the window" : "failed to switch off";
    return on ? (roni ? "set: events outside the window only" : "set: events inside the window only") : "off";
}

/* Find a control by name; returns 0 and fills id/type, or -1. */
static int ctrl_find(int fd, const char *name, uint32_t *id, uint32_t *type) {
    struct v4l2_queryctrl q;
    memset(&q, 0, sizeof q);
    q.id = V4L2_CTRL_FLAG_NEXT_CTRL;
    while (fd >= 0 && xioctl(fd, VIDIOC_QUERYCTRL, &q) == 0) {
        if (!strcmp((const char *)q.name, name)) { *id = q.id; *type = q.type; return 0; }
        q.id |= V4L2_CTRL_FLAG_NEXT_CTRL;
    }
    return -1;
}

/* Write every simple control of the sub-device as "name": value. */
static void dump_controls(FILE *f, int sfd) {
    struct v4l2_queryctrl q;
    memset(&q, 0, sizeof q);
    q.id = V4L2_CTRL_FLAG_NEXT_CTRL;
    int first = 1;
    fprintf(f, "{");
    while (sfd >= 0 && xioctl(sfd, VIDIOC_QUERYCTRL, &q) == 0) {
        if (!(q.flags & V4L2_CTRL_FLAG_DISABLED) && q.type != V4L2_CTRL_TYPE_CTRL_CLASS &&
            (q.type == V4L2_CTRL_TYPE_INTEGER || q.type == V4L2_CTRL_TYPE_BOOLEAN || q.type == V4L2_CTRL_TYPE_INTEGER64 ||
             q.type == V4L2_CTRL_TYPE_MENU || q.type == V4L2_CTRL_TYPE_INTEGER_MENU)) {
            int64_t v;
            if (ctrl_get(sfd, q.id, q.type, &v) == 0) {
                fprintf(f, "%s\n    ", first ? "" : ",");
                json_str(f, (const char *)q.name);
                fprintf(f, ": %lld", (long long)v);
                first = 0;
            }
        }
        q.id |= V4L2_CTRL_FLAG_NEXT_CTRL;
    }
    fprintf(f, "%s}", first ? "" : "\n  ");
}

/* ------------------------------------------------------------ write queue */
typedef struct {
    uint32_t seq;
    int64_t mono_ns, wall_ms;
    uint32_t length;
    uint64_t events;
    int64_t first_time_us, last_time_us;
} index_rec_t;

static struct {
    pthread_mutex_t mu;
    pthread_cond_t cv;
    uint8_t *data;
    size_t cap, head, tail, used;          /* byte ring */
    index_rec_t *idx;
    size_t ihead, itail, iused;            /* index ring */
    int done;
} Q = {.mu = PTHREAD_MUTEX_INITIALIZER, .cv = PTHREAD_COND_INITIALIZER};

/* Returns 0 if queued, 1 if only a zero-length index row fit, or -1 if even the index was full. */
static int queue_push(const uint8_t *src, size_t len, const index_rec_t *rec) {
    pthread_mutex_lock(&Q.mu);
    if (Q.iused == INDEX_CAP) {
        pthread_mutex_unlock(&Q.mu);
        return -1;
    }
    int dropped = Q.cap - Q.used < len;
    if (dropped) len = 0;
    size_t first = len < Q.cap - Q.head ? len : Q.cap - Q.head;
    memcpy(Q.data + Q.head, src, first);
    memcpy(Q.data, src + first, len - first);
    Q.head = (Q.head + len) % Q.cap;
    Q.used += len;
    Q.idx[Q.ihead] = *rec;
    Q.idx[Q.ihead].length = (uint32_t)len;
    if (dropped) {
        Q.idx[Q.ihead].events = 0;
        Q.idx[Q.ihead].first_time_us = Q.idx[Q.ihead].last_time_us = -1;
    }
    Q.ihead = (Q.ihead + 1) % INDEX_CAP;
    Q.iused++;
    pthread_cond_signal(&Q.cv);
    pthread_mutex_unlock(&Q.mu);
    return dropped;
}

typedef struct {
    FILE *raw, *csv;
    _Atomic uint64_t written;
    _Atomic int error;
    off_t raw_end, csv_end;
} writer_t;

static int write_all(int fd, const void *data, size_t len) {
    const uint8_t *p = data;
    while (len) {
        ssize_t n = write(fd, p, len);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return n < 0 ? errno : EIO;
        p += n;
        len -= (size_t)n;
    }
    return 0;
}

static void *writer_main(void *arg) {
    writer_t *w = arg;
    int raw = fileno(w->raw), csv = fileno(w->csv);
    for (;;) {
        pthread_mutex_lock(&Q.mu);
        while (!Q.iused && !Q.done) pthread_cond_wait(&Q.cv, &Q.mu);
        if (!Q.iused) { pthread_mutex_unlock(&Q.mu); break; }
        index_rec_t r = Q.idx[Q.itail];
        size_t tail = Q.tail;
        size_t first = r.length < Q.cap - tail ? r.length : Q.cap - tail;
        pthread_mutex_unlock(&Q.mu);

        char line[256];
        int n = snprintf(line, sizeof line, "%u,%lld,%lld,%llu,%u,%llu,%lld,%lld\n", r.seq, (long long)r.mono_ns,
                         (long long)r.wall_ms, (unsigned long long)w->raw_end, r.length,
                         (unsigned long long)r.events, (long long)r.first_time_us, (long long)r.last_time_us);
        int error = n < 0 || n >= (int)sizeof line ? EIO : write_all(raw, Q.data + tail, first);
        if (!error) error = write_all(raw, Q.data, r.length - first);
        if (!error) error = write_all(csv, line, (size_t)n);
        if (error) {
            if (ftruncate(raw, w->raw_end) != 0) perror("error: truncate events.raw");
            if (ftruncate(csv, w->csv_end) != 0) perror("error: truncate frames.csv");
            w->error = error;
            return NULL;
        }
        w->raw_end += r.length;
        w->csv_end += n;
        w->written += r.length;

        pthread_mutex_lock(&Q.mu);
        Q.tail = (Q.tail + r.length) % Q.cap;
        Q.used -= r.length;
        Q.itail = (Q.itail + 1) % INDEX_CAP;
        Q.iused--;
        pthread_mutex_unlock(&Q.mu);
    }
    return NULL;
}

static int storage_error(int error) { return error == ENOSPC || error == EDQUOT; }

static int open_output(writer_t *w, const char *dir) {
    char raw[1024], csv[1024];
    snprintf(raw, sizeof raw, "%s/events.raw", dir);
    snprintf(csv, sizeof csv, "%s/frames.csv", dir);
    w->raw = fopen(raw, "wbx");
    if (!w->raw) return errno;
    w->csv = fopen(csv, "wx");
    if (w->csv) return 0;
    int error = errno;
    fclose(w->raw);
    if (unlink(raw) != 0) perror("error: remove unpaired events.raw");
    return error;
}

static uint32_t sequence_gap(int64_t previous, uint32_t sequence) {
    uint32_t delta = sequence - (uint32_t)previous;
    return previous >= 0 && delta > 1 && delta < (1U << 31) ? delta - 1 : 0;
}

typedef struct {
    int64_t at;
    uint64_t events, bytes;
} status_sample_t;

static int write_status(const char *path, const char *tmp, evt_format_t fmt, int64_t start, int64_t now,
                        int recording, uint64_t frames, uint64_t events, uint64_t written, uint64_t dropped,
                        uint64_t overflows, long long erc, status_sample_t *prev, const char *stop_reason, int result) {
    double dt = (now - prev->at) / 1e9;
    double eps = dt > 0 && !stop_reason ? (events - prev->events) / dt : 0;
    double mbps = dt > 0 && !stop_reason ? (written - prev->bytes) / dt / 1e6 : 0;
    FILE *f = fopen(tmp, "w");
    if (!f) return -1;
    fprintf(f, "{\"recording\": %s, \"format\": \"%s\", \"elapsed_s\": %.1f, \"buffers\": %llu, "
               "\"events\": %llu, \"events_per_s\": %.0f, \"mb_per_s\": %.3f, \"mb_written\": %.1f, "
               "\"dropped\": %llu, \"queue_full\": %llu, \"erc\": %lld",
            recording ? "true" : "false", evt_format_name(fmt), (now - start) / 1e9,
            (unsigned long long)frames, (unsigned long long)events, eps, mbps, written / 1e6,
            (unsigned long long)dropped, (unsigned long long)overflows, erc);
    if (stop_reason) fprintf(f, ", \"stop_reason\": \"%s\", \"exit_code\": %d", stop_reason, result);
    fputs("}\n", f);
    int ok = !ferror(f);
    if (fclose(f) != 0) ok = 0;
    if (!ok || rename(tmp, path) != 0) return -1;
    *prev = (status_sample_t){.at = now, .events = events, .bytes = written};
    return 0;
}

/* ------------------------------------------------------------------ main */
static void usage(const char *argv0) {
    fprintf(stderr,
            "usage: %s -o DIR [options]   |   %s -l --view FILE\n"
            "  -o DIR             output folder (created)\n"
            "  -s SECONDS         stop after this many seconds (default: until Ctrl+C / SIGTERM)\n"
            "  -d DEVICE          override discovery of the GenX320 capture node\n"
            "  -f FMT             auto|evt21|evt3|evt2: auto reads the linked GenX320's format\n"
            "                     Use -d with an explicit -f for a verified GenX320 outside that route.\n"
            "  --set-format FMT   switch the camera to evt21|evt3|evt2 before streaming\n"
            "  --view FILE        live view: 30 times/s, write a picture of the events since the last one to FILE\n"
            "                     (e.g. /dev/shm/...; 32-byte header + 320x320 bytes, see the top of evtget.c)\n"
            "  --view-fps N       pictures per second for --view (default 30, 1 to 120)\n"
            "  --preview FILE     ~15 times/s, write all event data since the last update to FILE (e.g. /dev/shm/...)\n"
            "  --status FILE      once a second, write a small JSON status to FILE (for the dashboard)\n"
            "  -l                 live only: save nothing (use with --view or --preview)\n"
            "  --min-free-gb N    stop cleanly when free space drops below N GB (default 2)\n"
            "  --ring-mb N        write queue size (default 256)\n"
            "  --no-header        events.raw without the text header\n"
            "  --erc RATE         cap the camera at RATE events/s (0 = no cap); applied after streaming starts\n"
            "  --ctrl NAME=VALUE  set a camera control first (repeatable), e.g. --ctrl bias_diff_on=35\n"
            "  --roi X,Y,W,H      region of interest: only events from this window (X+W and Y+H at most 319); --roi off = whole sensor\n"
            "  --roni             with --roi: drop the events inside the window instead (region of non-interest)\n"
            "  -q                 quiet\n"
            "  -H, -w PORT        accepted for the dashboard; ignored\n"
            "Exit codes: 0 clean; 1 failure; 2 wrong options; 3 data dropped; 4 camera missing or busy; 5 low storage.\n",
            argv0, argv0);
}

int main(int argc, char **argv) {
    const char *dev = NULL, *outdir = NULL, *preview = NULL, *fmt_arg = "auto", *set_fmt = NULL, *status_path = NULL;
    const char *view_path = NULL;
    double seconds = 0, min_free_gb = 2.0, view_fps = 30.0;
    int live_only = 0, quiet = 0, header = 1, nbufs = 8;
    size_t ring_mb = 256;
    const char *ctrls[32];
    long long erc_req = -1;
    int nctrls = 0;
    const char *roi_arg = NULL;
    unsigned roi_x = 0, roi_y = 0, roi_w = 0, roi_h = 0;
    int roi_on = 0, roni = 0;

    static const struct option longopts[] = {
        {"set-format", required_argument, 0, 1}, {"preview", required_argument, 0, 2},
        {"min-free-gb", required_argument, 0, 3}, {"ring-mb", required_argument, 0, 4},
        {"no-header", no_argument, 0, 5},        {"buffers", required_argument, 0, 6},
        {"ctrl", required_argument, 0, 7},        {"erc", required_argument, 0, 8},
        {"status", required_argument, 0, 9},     {"view", required_argument, 0, 10},
        {"view-fps", required_argument, 0, 11},  {"roi", required_argument, 0, 12},
        {"roni", no_argument, 0, 13},
        {"help", no_argument, 0, 'h'},           {0, 0, 0, 0}};
    int c;
    while ((c = getopt_long(argc, argv, "o:s:d:f:lqHw:h", longopts, NULL)) != -1) {
        switch (c) {
        case 'o': outdir = optarg; break;
        case 's': seconds = atof(optarg); break;
        case 'd': dev = optarg; break;
        case 'f': fmt_arg = optarg; break;
        case 'l': live_only = 1; break;
        case 'q': quiet = 1; break;
        case 'H': case 'w': break;
        case 1: set_fmt = optarg; break;
        case 2: preview = optarg; break;
        case 3: min_free_gb = atof(optarg); break;
        case 4: ring_mb = (size_t)atol(optarg); break;
        case 5: header = 0; break;
        case 6: nbufs = atoi(optarg); break;
        case 7: if (nctrls < 32) ctrls[nctrls++] = optarg; break;
        case 8: erc_req = atoll(optarg); break;
        case 9: status_path = optarg; break;
        case 10: view_path = optarg; break;
        case 11: view_fps = atof(optarg); break;
        case 12: roi_arg = optarg; break;
        case 13: roni = 1; break;
        default: usage(argv[0]); return c == 'h' ? 0 : 2;
        }
    }
    if (!live_only && !outdir) { usage(argv[0]); return 2; }
    if (!(seconds >= 0 && seconds < (double)INT64_MAX / 1e9) || !isfinite(min_free_gb) || min_free_gb < 0 ||
        ring_mb > (SIZE_MAX >> 20) || erc_req == LLONG_MAX) {
        fprintf(stderr, "error: duration, free space threshold, queue size or rate cap out of range\n");
        return 2;
    }
    if (nbufs < 2 || nbufs > MAX_BUFS) nbufs = 8;
    if (!(view_fps >= 1 && view_fps <= 120)) { fprintf(stderr, "error: --view-fps must be between 1 and 120\n"); return 2; }
    if (ring_mb < 16) ring_mb = 16;
    if (roi_arg && strcmp(roi_arg, "off")) {
        char extra;
        if (sscanf(roi_arg, "%u,%u,%u,%u%c", &roi_x, &roi_y, &roi_w, &roi_h, &extra) != 4 || !roi_w || !roi_h ||
            roi_w >= SENSOR_W || roi_h >= SENSOR_H || roi_x >= SENSOR_W - roi_w || roi_y >= SENSOR_H - roi_h) {
            fprintf(stderr, "error: --roi wants X,Y,W,H with W and H at least 1, X+W and Y+H at most %d, or 'off'; got '%s'\n", SENSOR_W - 1, roi_arg);
            return 2;
        }
        roi_on = 1;
    }

    int auto_fmt = !strcmp(fmt_arg, "auto");
    evt_format_t fmt, want;
    if ((!auto_fmt && evt_format_from_string(fmt_arg, &fmt)) ||
        (set_fmt && evt_format_from_string(set_fmt, &want))) {
        fprintf(stderr, "error: use evt21, evt3 or evt2 for an explicit event format\n");
        return 2;
    }
    if (set_fmt && !auto_fmt && want != fmt) {
        fprintf(stderr, "error: -f and --set-format disagree\n");
        return 2;
    }

    /* --- identify the capture path before touching any sensor controls --- */
    dev_t node = dev ? device_number(dev) : 0, sensor = 0;
    if (dev && !node) { fprintf(stderr, "error: %s is not an available character device\n", dev); return 4; }
    int matches = find_camera(node, &node, &sensor);
    char detected[64];
    if (matches > 1 || (!matches && (!dev || auto_fmt))) {
        fprintf(stderr, "error: %s\n", matches > 1 ? "multiple GenX320 routes found; select a capture node with -d" :
                "no enabled GenX320 capture route found; run rp5_setup_v4l.sh or supply a verified -d and explicit -f");
        return 4;
    }
    if (!dev) {
        if (!device_path("/dev/video[0-9]*", node, detected, sizeof detected)) {
            fprintf(stderr, "error: GenX320 capture node is unavailable\n");
            return 4;
        }
        dev = detected;
    }
    int fd = open(dev, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        int e = errno;
        fprintf(stderr, "error: open %s: %s\n", dev, strerror(e));
        return e == ENOENT || e == ENODEV || e == ENXIO || e == EBUSY ? 4 : 1;
    }
    struct stat st;
    if (fstat(fd, &st) || !S_ISCHR(st.st_mode) || st.st_rdev != node) {
        fprintf(stderr, "error: capture device changed while opening %s\n", dev);
        return 4;
    }
    struct v4l2_capability cap = {0};
    if (xioctl(fd, VIDIOC_QUERYCAP, &cap)) { fprintf(stderr, "error: %s is not a V4L2 device\n", dev); return 1; }
    uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
    int mplane = !(caps & V4L2_CAP_VIDEO_CAPTURE) && (caps & V4L2_CAP_VIDEO_CAPTURE_MPLANE);
    enum v4l2_buf_type btype = mplane ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE : V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (!(caps & V4L2_CAP_STREAMING) || !((caps & V4L2_CAP_VIDEO_CAPTURE) || mplane)) {
        fprintf(stderr, "error: %s cannot stream video capture\n", dev);
        return 1;
    }
    struct v4l2_format capture_fmt = {.type = btype};
    if (xioctl(fd, VIDIOC_G_FMT, &capture_fmt)) { perror("error: G_FMT"); return 1; }
    const struct v4l2_pix_format *pix = &capture_fmt.fmt.pix;
    const struct v4l2_pix_format_mplane *mp = &capture_fmt.fmt.pix_mp;
    uint32_t width = mplane ? mp->width : pix->width, height = mplane ? mp->height : pix->height;
    uint32_t fourcc = mplane ? mp->pixelformat : pix->pixelformat;
    uint32_t stride = mplane ? mp->plane_fmt[0].bytesperline : pix->bytesperline;
    uint32_t image_bytes = mplane ? mp->plane_fmt[0].sizeimage : pix->sizeimage;
    if ((mplane && mp->num_planes != 1) || fourcc != V4L2_PIX_FMT_GREY || !width || !height ||
        stride != width || (uint64_t)width * height > image_bytes) {
        fprintf(stderr, "error: %s needs single-plane, tightly packed GREY capture; check rp5_setup_v4l.sh\n", dev);
        return 1;
    }

    char subdev[64] = "";
    int sfd = device_path("/dev/v4l-subdev[0-9]*", sensor, subdev, sizeof subdev) ? open(subdev, O_RDWR | O_CLOEXEC) : -1;
    if (sfd >= 0 && (fstat(sfd, &st) || !S_ISCHR(st.st_mode) || st.st_rdev != sensor)) {
        close(sfd);
        sfd = -1;
    }
    if (sfd < 0) subdev[0] = '\0';
    uint32_t fmt_id = 0, fmt_type;
    if (set_fmt && (ctrl_find(sfd, "evt_format", &fmt_id, &fmt_type) || ctrl_set(sfd, fmt_id, fmt_type, want))) {
        fprintf(stderr, "error: cannot set evt_format on the linked GenX320 sub-device\n");
        return 1;
    }
    for (int k = 0; k < nctrls; k++) {
        char name[64];
        const char *eq = strchr(ctrls[k], '=');
        uint32_t cid, ctype;
        if (!eq || (size_t)(eq - ctrls[k]) >= sizeof name) { fprintf(stderr, "error: --ctrl wants NAME=VALUE, got '%s'\n", ctrls[k]); return 2; }
        memcpy(name, ctrls[k], (size_t)(eq - ctrls[k]));
        name[eq - ctrls[k]] = 0;
        if (ctrl_find(sfd, name, &cid, &ctype)) { fprintf(stderr, "error: camera has no control '%s' (see v4l2-ctl -d %s -l)\n", name, subdev[0] ? subdev : "/dev/v4l-subdevN"); return 2; }
        if (ctrl_set(sfd, cid, ctype, strtoll(eq + 1, NULL, 0))) { fprintf(stderr, "error: cannot set %s: %s\n", ctrls[k], strerror(errno)); return 1; }
    }
    const char *roi_status = "not requested";
    if (roi_arg) {
        roi_status = roi_apply(sfd, roi_on, roi_x, roi_y, roi_w, roi_h, roni);
        if (!quiet || strncmp(roi_status, "failed", 6) == 0) fprintf(stderr, "evtget: region of interest %s: %s\n", roi_arg, roi_status);
    }
    if (auto_fmt || set_fmt) {
        int64_t value;
        int readable = !ctrl_find(sfd, "evt_format", &fmt_id, &fmt_type) && !ctrl_get(sfd, fmt_id, fmt_type, &value);
        if (auto_fmt && (!readable || value < EVT_FMT_EVT2 || value > EVT_FMT_EVT3)) {
            fprintf(stderr, "error: cannot read a supported evt_format on the linked GenX320; use -f with the known format\n");
            return 1;
        }
        if (set_fmt && readable && value != (int64_t)want) {
            fprintf(stderr, "error: GenX320 evt_format did not match --set-format after configuration\n");
            return 1;
        }
        if (auto_fmt) fmt = (evt_format_t)value;
    }

    struct v4l2_requestbuffers req = {.count = (uint32_t)nbufs, .type = btype, .memory = V4L2_MEMORY_MMAP};
    if (xioctl(fd, VIDIOC_REQBUFS, &req)) { int e = errno; fprintf(stderr, "error: REQBUFS: %s\n", strerror(e)); return e == EBUSY ? 4 : 1; }
    if (req.count < 2 || req.count > MAX_BUFS) { fprintf(stderr, "error: unexpected buffer count %u\n", req.count); return 1; }
    void *bufp[MAX_BUFS];
    size_t bufl[MAX_BUFS];
    size_t frame_bytes = 0;
    for (uint32_t i = 0; i < req.count; i++) {
        struct v4l2_buffer b;
        struct v4l2_plane pl[1];
        memset(&b, 0, sizeof b);
        memset(pl, 0, sizeof pl);
        b.type = btype; b.memory = V4L2_MEMORY_MMAP; b.index = i;
        if (mplane) { b.m.planes = pl; b.length = 1; }
        if (xioctl(fd, VIDIOC_QUERYBUF, &b)) { fprintf(stderr, "error: QUERYBUF: %s\n", strerror(errno)); return 1; }
        bufl[i] = mplane ? pl[0].length : b.length;
        if (b.index != i || (mplane && b.length != 1) || bufl[i] < image_bytes) {
            fprintf(stderr, "error: invalid QUERYBUF metadata for buffer %u\n", i);
            return 1;
        }
        off_t off = mplane ? pl[0].m.mem_offset : b.m.offset;
        bufp[i] = mmap(NULL, bufl[i], PROT_READ | PROT_WRITE, MAP_SHARED, fd, off);
        if (bufp[i] == MAP_FAILED) { fprintf(stderr, "error: mmap: %s\n", strerror(errno)); return 1; }
        if (bufl[i] > frame_bytes) frame_bytes = bufl[i];
        if (xioctl(fd, VIDIOC_QBUF, &b)) { fprintf(stderr, "error: QBUF: %s\n", strerror(errno)); return 1; }
    }

    /* --- output files --- */
    writer_t W = {0};
    char path[1024];
    char status_tmp[1100];
    if (status_path) snprintf(status_tmp, sizeof status_tmp, "%s.tmp", status_path);
    uint64_t header_len = 0;
    if (!live_only) {
        if (!*outdir || strlen(outdir) >= sizeof path - sizeof "/frames.csv") {
            fprintf(stderr, "error: invalid output directory path\n");
            return 2;
        }
        if (mkdir_p(outdir)) { fprintf(stderr, "error: mkdir %s: %s\n", outdir, strerror(errno)); return 1; }
        struct statvfs vf;
        if (statvfs(outdir, &vf) != 0) { perror("error: check free space"); return 1; }
        if ((double)vf.f_bavail * vf.f_frsize < min_free_gb * 1e9) {
            fprintf(stderr, "error: free space below --min-free-gb\n");
            if (status_path) {
                int64_t now = now_ns(CLOCK_MONOTONIC);
                status_sample_t sample = {.at = now};
                if (write_status(status_path, status_tmp, fmt, now, now, 0, 0, 0, 0, 0, 0, erc_req, &sample, "low_disk", 5))
                    perror("error: save final status");
            }
            return 5;
        }
        Q.cap = ring_mb << 20;
        Q.data = malloc(Q.cap);
        Q.idx = calloc(INDEX_CAP, sizeof(index_rec_t));
        if (!Q.data || !Q.idx) { fprintf(stderr, "error: out of memory for the write queue\n"); return 1; }
        int e = open_output(&W, outdir);
        if (e) { fprintf(stderr, "error: create events.raw and frames.csv: %s\n", strerror(e)); return storage_error(e) ? 5 : 1; }
        if (fputs("seq,mono_ns,wall_ms,offset,length,events,first_sensor_us,last_sensor_us\n", W.csv) == EOF) e = errno;
        if (!e && header) {
            time_t t = time(NULL);
            char date[32];
            strftime(date, sizeof date, "%Y-%m-%d %H:%M:%S", localtime(&t));
            int n = fprintf(W.raw,
                            "%% date %s\n%% evt %s\n%% format %s;height=320;width=320\n%% geometry 320x320\n"
                            "%% camera_integrator_name Prophesee\n%% sensor_name GenX320\n%% recorder evtget %s\n%% end\n",
                            date, evt_format_version(fmt), evt_format_name(fmt), EVTGET_VERSION);
            if (n < 0) e = errno;
        }
        if (fflush(W.raw) != 0 && !e) e = errno;
        if (fflush(W.csv) != 0 && !e) e = errno;
        W.raw_end = ftello(W.raw);
        if (W.raw_end < 0 && !e) e = errno;
        W.csv_end = ftello(W.csv);
        if (W.csv_end < 0 && !e) e = errno;
        if (e) { fprintf(stderr, "error: write output headers: %s\n", strerror(e)); return storage_error(e) ? 5 : 1; }
        header_len = (uint64_t)W.raw_end;
    }
    pthread_t wt;

    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);

    /* Under-voltage / throttling flags. The sysfs file needs no special permission;
     * vcgencmd needs access to /dev/vcio. */
    const char *throttled_cmd =
        "vcgencmd get_throttled 2>/dev/null | grep throttled= || "
        "(for h in /sys/class/hwmon/hwmon*; do [ \"$(cat $h/name 2>/dev/null)\" = rpi_volt ] && "
        "echo under_voltage_now=$(cat $h/in0_lcrit_alarm); done)";
    char throttled_start[64];
    read_cmd(throttled_cmd, throttled_start, sizeof throttled_start);

    if (xioctl(fd, VIDIOC_STREAMON, &btype)) {
        int e = errno;
        fprintf(stderr, "error: STREAMON: %s (run rp5_setup_v4l.sh?)\n", strerror(e));
        return e == EBUSY || e == ENODEV ? 4 : 1;
    }
    if (!live_only && pthread_create(&wt, NULL, writer_main, &W)) {
        fprintf(stderr, "error: cannot start event writer\n");
        xioctl(fd, VIDIOC_STREAMOFF, &btype);
        return 1;
    }
    const int64_t start_mono = now_ns(CLOCK_MONOTONIC), start_wall = now_ns(CLOCK_REALTIME);
    const char *erc_status = "not requested";
    if (erc_req >= 0) {
        uint32_t en_id, en_t, rate_id, rate_t;
        if (ctrl_find(sfd, "erc_enable", &en_id, &en_t) || ctrl_find(sfd, "erc_rate", &rate_id, &rate_t)) {
            erc_status = "failed: camera has no erc controls";
        } else if (erc_req == 0) {
            erc_status = erc_apply(sfd, en_id, rate_id, 0, 10000000) ? "failed to disable" : "disabled";
        } else {
            /* two different values, so the driver sees the rate change and applies it */
            int bad = erc_apply(sfd, en_id, rate_id, 1, erc_req + 1) | erc_apply(sfd, en_id, rate_id, 1, erc_req);
            erc_status = bad ? "failed to apply" : "applied after stream start";
        }
        if (!quiet) fprintf(stderr, "evtget: rate cap %lld events/s: %s\n", erc_req, erc_status);
    }
    if (!quiet)
        fprintf(stderr, "evtget: %s, %s, %u buffers of %zu bytes -> %s\n", dev, evt_format_name(fmt), req.count, frame_bytes,
                live_only ? "(live only)" : outdir);

    uint64_t frames = 0, events = 0, payload = 0, dropped = 0, overflows = 0, bad_ts = 0, empty_polls = 0;
    int64_t last_seq = -1, last_preview = 0, last_status = start_mono, last_disk = 0;
    evt_clock_t sensor_clock = {.high = -1, .last = -1};
    const char *stop_reason = "signal";
    char preview_tmp[1100];
    if (preview) snprintf(preview_tmp, sizeof preview_tmp, "%s.tmp", preview);
    /* preview: concatenate the valid data of every buffer since the last write (capped) */
    const size_t pv_cap = 8u << 20;
    uint8_t *pv = preview ? malloc(pv_cap) : NULL;
    size_t pv_len = 0;
    status_sample_t status = {.at = start_mono};
    int64_t last_status_attempt = 0;
    /* view: paint every buffer's events into one picture; write it and start a new one view_fps times a second */
    char view_tmp[1100];
    evt_view_t view = {0};
    const int64_t view_period = (int64_t)(1e9 / view_fps);
    int64_t next_view = 0;
    uint32_t view_number = 0;
    if (view_path) {
        snprintf(view_tmp, sizeof view_tmp, "%s.tmp", view_path);
        uint8_t *px = malloc((size_t)SENSOR_W * SENSOR_H);
        if (px) evt_view_init(&view, px, SENSOR_W, SENSOR_H);
    }
    int allocation_failed = (view_path && !view.pix) || (preview && !pv);
    if (allocation_failed) { fprintf(stderr, "error: out of memory for the live preview\n"); stop_reason = "capture_error"; }
    while (!g_stop && !allocation_failed) {
        int64_t now = now_ns(CLOCK_MONOTONIC);
        if (status_path && (!last_status_attempt || now - last_status_attempt >= 1000000000LL)) {
            if (write_status(status_path, status_tmp, fmt, start_mono, now, !live_only, frames, events,
                             W.written, dropped, overflows, erc_req, &status, NULL, 0) && !last_status_attempt)
                perror("error: save status");
            last_status_attempt = now;
        }
        if (!quiet && now - last_status > 5000000000LL) {
            double secs = (now - start_mono) / 1e9;
            fprintf(stderr, "evtget: %.0f s  %llu buffers  %.2f M events/s  %.2f MB/s  dropped %llu  queue-full %llu\n", secs,
                    (unsigned long long)frames, events / secs / 1e6, W.written / secs / 1e6,
                    (unsigned long long)dropped, (unsigned long long)overflows);
            last_status = now;
        }
        if (seconds > 0 && now - start_mono >= (int64_t)(seconds * 1e9)) { stop_reason = "time_limit"; break; }
        if (!live_only && now - last_disk > 1000000000LL) {
            struct statvfs vf;
            last_disk = now;
            if (statvfs(outdir, &vf) != 0) { perror("error: check free space"); stop_reason = "storage_check_error"; break; }
            if ((double)vf.f_bavail * vf.f_frsize < min_free_gb * 1e9) { stop_reason = "low_disk"; break; }
        }
        if (W.error) { stop_reason = "write_error"; break; }

        struct pollfd pfd = {.fd = fd, .events = POLLIN};
        int pr = poll(&pfd, 1, 200);
        if (pr < 0 && errno == EINTR) continue;
        if (pr < 0) { perror("error: poll"); stop_reason = "capture_error"; break; }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            fprintf(stderr, "error: capture poll events 0x%x\n", pfd.revents);
            stop_reason = "capture_error";
            break;
        }
        if (pr == 0) { if (++empty_polls == 25) fprintf(stderr, "warn: no camera data for 5 s\n"); continue; }
        if (!(pfd.revents & POLLIN)) continue;
        empty_polls = 0;

        struct v4l2_buffer b;
        struct v4l2_plane pl[1];
        memset(&b, 0, sizeof b);
        memset(pl, 0, sizeof pl);
        b.type = btype; b.memory = V4L2_MEMORY_MMAP;
        if (mplane) { b.m.planes = pl; b.length = 1; }
        if (xioctl(fd, VIDIOC_DQBUF, &b)) {
            if (errno == EAGAIN) continue;
            fprintf(stderr, "error: DQBUF: %s\n", strerror(errno));
            stop_reason = "capture_error";
            break;
        }
        dropped += sequence_gap(last_seq, b.sequence);
        last_seq = b.sequence;
        if (b.index >= req.count || (mplane && b.length != 1)) {
            fprintf(stderr, "error: invalid DQBUF metadata for buffer %u\n", b.index);
            stop_reason = "capture_error";
            break;
        }
        const int64_t mono_after = now_ns(CLOCK_MONOTONIC), wall_after = now_ns(CLOCK_REALTIME);
        size_t offset = mplane ? pl[0].data_offset : 0;
        size_t used = mplane ? pl[0].bytesused : b.bytesused;
        if (used > bufl[b.index] || offset > used || (used - offset) % evt_word_size(fmt) ||
            (b.flags & V4L2_BUF_FLAG_ERROR)) {
            dropped++;
            if (xioctl(fd, VIDIOC_QBUF, &b)) { perror("error: QBUF"); stop_reason = "capture_error"; break; }
            continue;
        }
        const uint8_t *data = (const uint8_t *)bufp[b.index] + offset;
        used -= offset;
        int64_t buf_ns = 0;
        if (b.timestamp.tv_sec >= 0 && b.timestamp.tv_sec <= mono_after / 1000000000LL &&
            b.timestamp.tv_usec >= 0 && b.timestamp.tv_usec < 1000000)
            buf_ns = (int64_t)b.timestamp.tv_sec * 1000000000LL + (int64_t)b.timestamp.tv_usec * 1000LL;
        if ((b.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) != V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC ||
            buf_ns <= 0 || buf_ns > mono_after) { bad_ts++; buf_ns = mono_after; }

        size_t valid = evt_valid_length(fmt, data, used);
        evt_scan_t s;
        evt_scan_stream(fmt, &sensor_clock, data, valid, &s);

        index_rec_t rec = {.seq = b.sequence, .mono_ns = buf_ns,
                           .wall_ms = (wall_after - (mono_after - buf_ns)) / 1000000LL,
                           .events = s.events,
                           .first_time_us = s.first_time_us, .last_time_us = s.last_time_us};
        if (!live_only) {
            if (queue_push(data, valid, &rec)) {
                overflows++;
            } else {
                payload += valid;
            }
        }
        if (pv && pv_len + valid <= pv_cap) {
            memcpy(pv + pv_len, data, valid);
            pv_len += valid;
        }
        if (pv && mono_after - last_preview > 66000000LL) {
            FILE *pf = fopen(preview_tmp, "wb");
            if (pf) {
                int ok = fwrite(pv, 1, pv_len, pf) == pv_len;
                if (fclose(pf) == 0 && ok) rename(preview_tmp, preview);
            }
            pv_len = 0;
            last_preview = mono_after;
        }
        if (view.pix) {
            evt_view_paint(&view, fmt, data, valid);
            if (mono_after >= next_view) {
                write_view(view_path, view_tmp, &view, buf_ns, view_number++);
                evt_view_clear(&view);
                /* keep to the timetable, so the average rate is exact; start again after a pause */
                next_view += view_period;
                if (next_view <= mono_after) next_view = mono_after + view_period;
            }
        }
        frames++;
        events += s.events;
        if (xioctl(fd, VIDIOC_QBUF, &b)) { perror("error: QBUF"); stop_reason = "capture_error"; break; }
    }
    if (xioctl(fd, VIDIOC_STREAMOFF, &btype)) {
        perror("error: STREAMOFF");
        if (strcmp(stop_reason, "low_disk")) stop_reason = "capture_error";
    }
    const int64_t stop_mono = now_ns(CLOCK_MONOTONIC), stop_wall = now_ns(CLOCK_REALTIME);
    if (!live_only) {
        pthread_mutex_lock(&Q.mu);
        Q.done = 1;
        pthread_cond_signal(&Q.cv);
        pthread_mutex_unlock(&Q.mu);
        pthread_join(wt, NULL);
        FILE *files[] = {W.raw, W.csv};
        for (size_t i = 0; i < sizeof files / sizeof *files; i++) {
            int synced;
            do { synced = fsync(fileno(files[i])); } while (synced != 0 && errno == EINTR);
            if (synced != 0 && !W.error) W.error = errno;
            if (fclose(files[i]) != 0 && !W.error) W.error = errno;
        }
    }
    if (W.error) {
        fprintf(stderr, "error: write recording: %s\n", strerror(W.error));
        stop_reason = "write_error";
    }
    int result = !strcmp(stop_reason, "low_disk") || storage_error(W.error) ? 5 :
                 W.error || !strcmp(stop_reason, "capture_error") || !strcmp(stop_reason, "storage_check_error") ? 1 :
                 dropped || overflows ? 3 : 0;

    char throttled_end[64];
    read_cmd(throttled_cmd, throttled_end, sizeof throttled_end);
    double dur = (stop_mono - start_mono) / 1e9;

    if (!live_only) {
        snprintf(path, sizeof path, "%s/run.json", outdir);
        char tmp[1100];
        snprintf(tmp, sizeof tmp, "%s.tmp.%ld", path, (long)getpid());
        FILE *j = fopen(tmp, "w");
        int failed = !j;
        if (j) {
            fprintf(j, "{\n  \"tool\": \"evtget\",\n  \"version\": \"%s\",\n  \"device\": ", EVTGET_VERSION);
            json_str(j, dev);
            fprintf(j, ",\n  \"subdev\": ");
            json_str(j, subdev);
            fprintf(j, ",\n  \"format\": \"%s\",\n  \"width\": 320,\n  \"height\": 320,\n", evt_format_name(fmt));
            fprintf(j, "  \"raw_header_bytes\": %llu,\n", (unsigned long long)header_len);
            fprintf(j, "  \"start_wall_ms\": %lld,\n  \"start_mono_ns\": %lld,\n", (long long)(start_wall / 1000000), (long long)start_mono);
            fprintf(j, "  \"stop_wall_ms\": %lld,\n  \"stop_mono_ns\": %lld,\n", (long long)(stop_wall / 1000000), (long long)stop_mono);
            fprintf(j, "  \"duration_s\": %.3f,\n  \"stop_reason\": \"%s\",\n", dur, stop_reason);
            fprintf(j, "  \"buffers_received\": %llu,\n  \"buffers_dropped_by_driver\": %llu,\n  \"buffers_dropped_queue_full\": %llu,\n",
                    (unsigned long long)frames, (unsigned long long)dropped, (unsigned long long)overflows);
            fprintf(j, "  \"buffers_without_monotonic_timestamp\": %llu,\n", (unsigned long long)bad_ts);
            fprintf(j, "  \"events\": %llu,\n  \"payload_bytes\": %llu,\n  \"bytes_written\": %llu,\n", (unsigned long long)events,
                    (unsigned long long)payload, (unsigned long long)W.written);
            fprintf(j, "  \"write_error\": %d,\n  \"frame_buffer_bytes\": %zu,\n  \"v4l2_buffers\": %u,\n  \"queue_mb\": %zu,\n", W.error,
                    frame_bytes, req.count, ring_mb);
            fprintf(j, "  \"erc_requested\": %lld,\n  \"erc_status\": ", erc_req);
            json_str(j, erc_status);
            fprintf(j, ",\n  \"roi_requested\": ");
            json_str(j, roi_arg ? roi_arg : "not requested");
            fprintf(j, ",\n  \"roi_keeps\": ");
            json_str(j, !roi_on ? "whole sensor" : (roni ? "outside the window" : "inside the window"));
            fprintf(j, ",\n  \"roi_status\": ");
            json_str(j, roi_status);
            fprintf(j, ",\n");
            fprintf(j, "  \"min_free_gb\": %.1f,\n  \"throttled_start\": ", min_free_gb);
            json_str(j, throttled_start);
            fprintf(j, ",\n  \"throttled_end\": ");
            json_str(j, throttled_end);
            fprintf(j, ",\n  \"camera_controls\": ");
            dump_controls(j, sfd);
            fprintf(j, "\n}\n");
            failed = ferror(j);
            if (fclose(j) != 0) failed = 1;
            if (!failed && rename(tmp, path) != 0) failed = 1;
        }
        if (failed) {
            int e = errno;
            perror("error: save run.json");
            unlink(tmp);
            if (result == 0 || result == 3) stop_reason = "metadata_error";
            if (result != 5) result = storage_error(e) ? 5 : 1;
        }
    }
    if (status_path && write_status(status_path, status_tmp, fmt, start_mono, stop_mono, 0, frames, events,
                                    W.written, dropped, overflows, erc_req, &status, stop_reason, result))
        perror("error: save final status");
    if (!quiet)
        fprintf(stderr, "evtget: stopped (%s) after %.1f s: %llu buffers, %llu events, %.1f MB, dropped %llu, queue-full %llu\n", stop_reason, dur,
                (unsigned long long)frames, (unsigned long long)events, W.written / 1e6, (unsigned long long)dropped, (unsigned long long)overflows);
    return result;
}
