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
#include <getopt.h>
#include <linux/videodev2.h>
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
/* Find the sub-device that has the driver's "evt_format" control. */
static int find_subdev(char *path, size_t n, uint32_t *fmt_id) {
    for (int i = 0; i < 64; i++) {
        char p[64];
        snprintf(p, sizeof p, "/dev/v4l-subdev%d", i);
        int fd = open(p, O_RDWR);
        if (fd < 0) continue;
        struct v4l2_queryctrl q;
        memset(&q, 0, sizeof q);
        q.id = V4L2_CTRL_FLAG_NEXT_CTRL;
        while (xioctl(fd, VIDIOC_QUERYCTRL, &q) == 0) {
            if (!strcmp((const char *)q.name, "evt_format")) {
                snprintf(path, n, "%s", p);
                *fmt_id = q.id;
                return fd;
            }
            q.id |= V4L2_CTRL_FLAG_NEXT_CTRL;
        }
        close(fd);
    }
    return -1;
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
    uint64_t offset;        /* byte offset of this buffer's data in events.raw */
    uint32_t length;        /* bytes written (0 if dropped because the queue was full) */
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

/* Returns 0 if queued, -1 if there was no room (the caller counts an overflow). */
static int queue_push(const uint8_t *src, size_t len, const index_rec_t *rec) {
    pthread_mutex_lock(&Q.mu);
    if (Q.cap - Q.used < len || Q.iused == INDEX_CAP) {
        pthread_mutex_unlock(&Q.mu);
        return -1;
    }
    size_t first = len < Q.cap - Q.head ? len : Q.cap - Q.head;
    memcpy(Q.data + Q.head, src, first);
    memcpy(Q.data, src + first, len - first);
    Q.head = (Q.head + len) % Q.cap;
    Q.used += len;
    Q.idx[Q.ihead] = *rec;
    Q.ihead = (Q.ihead + 1) % INDEX_CAP;
    Q.iused++;
    pthread_cond_signal(&Q.cv);
    pthread_mutex_unlock(&Q.mu);
    return 0;
}

typedef struct { FILE *raw, *csv; uint64_t written; int error; } writer_t;

static void *writer_main(void *arg) {
    writer_t *w = arg;
    for (;;) {
        pthread_mutex_lock(&Q.mu);
        while (!Q.used && !Q.iused && !Q.done) pthread_cond_wait(&Q.cv, &Q.mu);
        if (!Q.used && !Q.iused && Q.done) { pthread_mutex_unlock(&Q.mu); break; }
        size_t n = Q.used < Q.cap - Q.tail ? Q.used : Q.cap - Q.tail;   /* contiguous part */
        const uint8_t *p = Q.data + Q.tail;
        size_t ni = Q.iused;
        size_t it = Q.itail;
        pthread_mutex_unlock(&Q.mu);

        if (n && w->raw && fwrite(p, 1, n, w->raw) != n) w->error = errno ? errno : EIO;
        w->written += n;
        for (size_t k = 0; k < ni; k++) {
            const index_rec_t *r = &Q.idx[(it + k) % INDEX_CAP];
            if (w->csv)
                fprintf(w->csv, "%u,%lld,%lld,%llu,%u,%llu,%lld,%lld\n", r->seq, (long long)r->mono_ns,
                        (long long)r->wall_ms, (unsigned long long)r->offset, r->length,
                        (unsigned long long)r->events, (long long)r->first_time_us, (long long)r->last_time_us);
        }

        pthread_mutex_lock(&Q.mu);
        Q.tail = (Q.tail + n) % Q.cap;
        Q.used -= n;
        Q.itail = (Q.itail + ni) % INDEX_CAP;
        Q.iused -= ni;
        pthread_mutex_unlock(&Q.mu);
    }
    return NULL;
}

/* ------------------------------------------------------------------ main */
static void usage(const char *argv0) {
    fprintf(stderr,
            "usage: %s -o DIR [options]   |   %s -l --view FILE\n"
            "  -o DIR             output folder (created)\n"
            "  -s SECONDS         stop after this many seconds (default: until Ctrl+C / SIGTERM)\n"
            "  -d DEVICE          capture device (default /dev/video0)\n"
            "  -f FMT             auto|evt21|evt3|evt2: format of the data (auto = read the camera)\n"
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
            "  -H, -w PORT        accepted for the dashboard; ignored\n",
            argv0, argv0);
}

int main(int argc, char **argv) {
    const char *dev = "/dev/video0", *outdir = NULL, *preview = NULL, *fmt_arg = "auto", *set_fmt = NULL, *status_path = NULL;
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
    if (nbufs < 2 || nbufs > MAX_BUFS) nbufs = 8;
    if (!(view_fps >= 1 && view_fps <= 120)) { fprintf(stderr, "error: --view-fps must be between 1 and 120\n"); return 2; }
    if (ring_mb < 16) ring_mb = 16;
    if (roi_arg && strcmp(roi_arg, "off")) {
        char extra;
        if (sscanf(roi_arg, "%u,%u,%u,%u%c", &roi_x, &roi_y, &roi_w, &roi_h, &extra) != 4 || !roi_w || !roi_h ||
            roi_x + roi_w > (unsigned)(SENSOR_W - 1) || roi_y + roi_h > (unsigned)(SENSOR_H - 1)) {
            fprintf(stderr, "error: --roi wants X,Y,W,H with W and H at least 1, X+W and Y+H at most %d, or 'off'; got '%s'\n", SENSOR_W - 1, roi_arg);
            return 2;
        }
        roi_on = 1;
    }

    /* --- camera format: set it (optional) and find out what it is --- */
    char subdev[64] = "";
    uint32_t fmt_id = 0;
    int sfd = find_subdev(subdev, sizeof subdev, &fmt_id);
    evt_format_t fmt = EVT_FMT_EVT21;
    if (set_fmt) {
        evt_format_t want;
        if (evt_format_from_string(set_fmt, &want)) { fprintf(stderr, "error: unknown format '%s'\n", set_fmt); return 2; }
        struct v4l2_control ctl = {.id = fmt_id, .value = (int)want};
        if (sfd < 0 || xioctl(sfd, VIDIOC_S_CTRL, &ctl)) {
            fprintf(stderr, "error: cannot set evt_format=%d on %s: %s\n", (int)want, sfd < 0 ? "(no sub-device)" : subdev, strerror(errno));
            return 1;
        }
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
    if (!strcmp(fmt_arg, "auto")) {
        struct v4l2_control ctl = {.id = fmt_id};
        if (sfd >= 0 && xioctl(sfd, VIDIOC_G_CTRL, &ctl) == 0 && ctl.value >= 0 && ctl.value <= 2) fmt = (evt_format_t)ctl.value;
        else fprintf(stderr, "warn: could not read the camera's evt_format; assuming EVT21 (use -f)\n");
    } else if (evt_format_from_string(fmt_arg, &fmt)) {
        fprintf(stderr, "error: unknown format '%s'\n", fmt_arg);
        return 2;
    }

    /* --- capture device --- */
    int fd = open(dev, O_RDWR | O_NONBLOCK);
    if (fd < 0) { fprintf(stderr, "error: open %s: %s\n", dev, strerror(errno)); return 1; }
    struct v4l2_capability cap;
    memset(&cap, 0, sizeof cap);
    if (xioctl(fd, VIDIOC_QUERYCAP, &cap)) { fprintf(stderr, "error: %s is not a V4L2 device\n", dev); return 1; }
    uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
    int mplane = !(caps & V4L2_CAP_VIDEO_CAPTURE) && (caps & V4L2_CAP_VIDEO_CAPTURE_MPLANE);
    enum v4l2_buf_type btype = mplane ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE : V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (!(caps & V4L2_CAP_STREAMING) || !((caps & V4L2_CAP_VIDEO_CAPTURE) || mplane)) {
        fprintf(stderr, "error: %s cannot stream video capture\n", dev);
        return 1;
    }

    struct v4l2_requestbuffers req = {.count = (uint32_t)nbufs, .type = btype, .memory = V4L2_MEMORY_MMAP};
    if (xioctl(fd, VIDIOC_REQBUFS, &req) || req.count < 2) { fprintf(stderr, "error: REQBUFS: %s (camera busy?)\n", strerror(errno)); return 1; }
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
        off_t off = mplane ? pl[0].m.mem_offset : b.m.offset;
        bufp[i] = mmap(NULL, bufl[i], PROT_READ | PROT_WRITE, MAP_SHARED, fd, off);
        if (bufp[i] == MAP_FAILED) { fprintf(stderr, "error: mmap: %s\n", strerror(errno)); return 1; }
        if (bufl[i] > frame_bytes) frame_bytes = bufl[i];
        if (xioctl(fd, VIDIOC_QBUF, &b)) { fprintf(stderr, "error: QBUF: %s\n", strerror(errno)); return 1; }
    }

    /* --- output files --- */
    writer_t W = {0};
    char path[1024];
    uint64_t header_len = 0;
    if (!live_only) {
        if (mkdir_p(outdir)) { fprintf(stderr, "error: mkdir %s: %s\n", outdir, strerror(errno)); return 1; }
        snprintf(path, sizeof path, "%s/events.raw", outdir);
        W.raw = fopen(path, "wb");
        snprintf(path, sizeof path, "%s/frames.csv", outdir);
        W.csv = fopen(path, "w");
        if (!W.raw || !W.csv) { fprintf(stderr, "error: cannot create files in %s\n", outdir); return 1; }
        setvbuf(W.raw, NULL, _IOFBF, 4 << 20);
        fprintf(W.csv, "seq,mono_ns,wall_ms,offset,length,events,first_sensor_us,last_sensor_us\n");
        if (header) {
            time_t t = time(NULL);
            char date[32];
            strftime(date, sizeof date, "%Y-%m-%d %H:%M:%S", localtime(&t));
            int n = fprintf(W.raw,
                            "%% date %s\n%% evt %s\n%% format %s;height=320;width=320\n%% geometry 320x320\n"
                            "%% camera_integrator_name Prophesee\n%% sensor_name GenX320\n%% recorder evtget %s\n%% end\n",
                            date, evt_format_version(fmt), evt_format_name(fmt), EVTGET_VERSION);
            header_len = n > 0 ? (uint64_t)n : 0;
        }
    }
    Q.cap = ring_mb << 20;
    Q.data = malloc(Q.cap);
    Q.idx = calloc(INDEX_CAP, sizeof(index_rec_t));
    if (!Q.data || !Q.idx) { fprintf(stderr, "error: out of memory for the write queue\n"); return 1; }
    pthread_t wt;
    pthread_create(&wt, NULL, writer_main, &W);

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

    if (xioctl(fd, VIDIOC_STREAMON, &btype)) { fprintf(stderr, "error: STREAMON: %s (run rp5_setup_v4l.sh?)\n", strerror(errno)); return 1; }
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
    int64_t sensor_wrap = 0, prev_sensor_raw = -1;
    const char *stop_reason = "signal";
    char preview_tmp[1100], status_tmp[1100];
    if (preview) snprintf(preview_tmp, sizeof preview_tmp, "%s.tmp", preview);
    if (status_path) snprintf(status_tmp, sizeof status_tmp, "%s.tmp", status_path);
    /* preview: concatenate the valid data of every buffer since the last write (capped) */
    const size_t pv_cap = 8u << 20;
    uint8_t *pv = preview ? malloc(pv_cap) : NULL;
    size_t pv_len = 0;
    int64_t last_status_file = start_mono;
    uint64_t ev_at_last_status = 0, pay_at_last_status = 0;
    /* view: paint every buffer's events into one picture; write it and start a new one view_fps times a second */
    char view_tmp[1100];
    evt_view_t view = {0};
    const int64_t view_period = (int64_t)(1e9 / view_fps);
    int64_t next_view = 0;
    uint32_t view_number = 0;
    if (view_path) {
        snprintf(view_tmp, sizeof view_tmp, "%s.tmp", view_path);
        uint8_t *px = malloc((size_t)SENSOR_W * SENSOR_H);
        if (!px) { fprintf(stderr, "error: out of memory for the live view\n"); return 1; }
        evt_view_init(&view, px, SENSOR_W, SENSOR_H);
    }

    while (!g_stop) {
        int64_t now = now_ns(CLOCK_MONOTONIC);
        if (seconds > 0 && now - start_mono >= (int64_t)(seconds * 1e9)) { stop_reason = "time_limit"; break; }
        if (!live_only && now - last_disk > 1000000000LL) {
            struct statvfs vf;
            last_disk = now;
            if (statvfs(outdir, &vf) == 0 && (double)vf.f_bavail * vf.f_frsize < min_free_gb * 1e9) { stop_reason = "low_disk"; break; }
        }
        if (W.error) { stop_reason = "write_error"; break; }

        struct pollfd pfd = {.fd = fd, .events = POLLIN};
        int pr = poll(&pfd, 1, 200);
        if (pr <= 0) { if (pr == 0 && ++empty_polls == 25) fprintf(stderr, "warn: no camera data for 5 s\n"); continue; }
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
        const int64_t mono_after = now_ns(CLOCK_MONOTONIC), wall_after = now_ns(CLOCK_REALTIME);
        const uint8_t *data = bufp[b.index];
        size_t used = mplane ? pl[0].bytesused : b.bytesused;
        int64_t buf_ns = (int64_t)b.timestamp.tv_sec * 1000000000LL + (int64_t)b.timestamp.tv_usec * 1000LL;
        if ((b.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) != V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC || buf_ns <= 0) { bad_ts++; buf_ns = mono_after; }
        if (last_seq >= 0 && b.sequence > (uint32_t)last_seq + 1) dropped += b.sequence - (uint32_t)last_seq - 1;
        last_seq = b.sequence;

        size_t valid = evt_valid_length(fmt, data, used);
        evt_scan_t s;
        evt_scan(fmt, data, valid, &s);
        /* The camera's time counter wraps (EVT3: every 2^24 us = 16.8 s; EVT2/2.1: 2^34 us).
         * Unwrap it so frames.csv has one continuous sensor time per recording. */
        if (s.first_time_us >= 0) {
            const int64_t range = (fmt == EVT_FMT_EVT3) ? (1LL << 24) : (1LL << 34);
            if (prev_sensor_raw >= 0 && s.first_time_us < prev_sensor_raw - range / 2) sensor_wrap += range;
            s.first_time_us += sensor_wrap;
            if (s.last_time_us + sensor_wrap < s.first_time_us - range / 2) sensor_wrap += range;  /* wrapped inside */
            prev_sensor_raw = s.last_time_us;
            s.last_time_us += sensor_wrap;
        }

        index_rec_t rec = {.seq = b.sequence, .mono_ns = buf_ns,
                           .wall_ms = (wall_after - (mono_after - buf_ns)) / 1000000LL,
                           .offset = header_len + payload, .length = (uint32_t)valid, .events = s.events,
                           .first_time_us = s.first_time_us, .last_time_us = s.last_time_us};
        if (!live_only) {
            if (queue_push(data, valid, &rec)) {
                overflows++;
                rec.length = 0;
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
                fwrite(pv, 1, pv_len, pf);
                fclose(pf);
                rename(preview_tmp, preview);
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
        if (status_path && mono_after - last_status_file > 1000000000LL) {
            double dt = (mono_after - last_status_file) / 1e9;
            FILE *sf = fopen(status_tmp, "w");
            if (sf) {
                fprintf(sf, "{\"recording\": %s, \"format\": \"%s\", \"elapsed_s\": %.1f, \"buffers\": %llu, "
                            "\"events\": %llu, \"events_per_s\": %.0f, \"mb_per_s\": %.3f, \"mb_written\": %.1f, "
                            "\"dropped\": %llu, \"queue_full\": %llu, \"erc\": %lld}\n",
                        live_only ? "false" : "true", evt_format_name(fmt), (mono_after - start_mono) / 1e9,
                        (unsigned long long)frames, (unsigned long long)events, (events - ev_at_last_status) / dt,
                        (payload - pay_at_last_status) / dt / 1e6, payload / 1e6, (unsigned long long)dropped,
                        (unsigned long long)overflows, erc_req);
                fclose(sf);
                rename(status_tmp, status_path);
            }
            last_status_file = mono_after;
            ev_at_last_status = events;
            pay_at_last_status = payload;
        }
        xioctl(fd, VIDIOC_QBUF, &b);

        if (!quiet && mono_after - last_status > 5000000000LL) {
            double secs = (mono_after - start_mono) / 1e9;
            fprintf(stderr, "evtget: %.0f s  %llu buffers  %.2f M events/s  %.2f MB/s  dropped %llu  queue-full %llu\n", secs,
                    (unsigned long long)frames, events / secs / 1e6, payload / secs / 1e6, (unsigned long long)dropped,
                    (unsigned long long)overflows);
            last_status = mono_after;
        }
    }
    if (g_stop) stop_reason = "signal";

    xioctl(fd, VIDIOC_STREAMOFF, &btype);
    const int64_t stop_mono = now_ns(CLOCK_MONOTONIC), stop_wall = now_ns(CLOCK_REALTIME);
    pthread_mutex_lock(&Q.mu);
    Q.done = 1;
    pthread_cond_signal(&Q.cv);
    pthread_mutex_unlock(&Q.mu);
    pthread_join(wt, NULL);
    if (W.raw) { fflush(W.raw); fsync(fileno(W.raw)); fclose(W.raw); }
    if (W.csv) { fflush(W.csv); fsync(fileno(W.csv)); fclose(W.csv); }

    char throttled_end[64];
    read_cmd(throttled_cmd, throttled_end, sizeof throttled_end);
    double dur = (stop_mono - start_mono) / 1e9;

    if (!live_only) {
        snprintf(path, sizeof path, "%s/run.json", outdir);
        FILE *j = fopen(path, "w");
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
            fclose(j);
        }
    }
    if (!quiet)
        fprintf(stderr, "evtget: stopped (%s) after %.1f s: %llu buffers, %llu events, %.1f MB, dropped %llu, queue-full %llu\n", stop_reason, dur,
                (unsigned long long)frames, (unsigned long long)events, payload / 1e6, (unsigned long long)dropped, (unsigned long long)overflows);
    return (dropped || overflows || W.error) ? 3 : 0;
}
