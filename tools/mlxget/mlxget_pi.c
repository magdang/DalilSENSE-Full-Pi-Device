/* mlxget_pi: record and preview the MLX90640 thermal cameras behind a TCA9548A mux on the Raspberry Pi 5.
 *
 * The Pi's counterpart of the Jetson's `mlxget`: same wiring (one mux at 0x70 on /dev/i2c-1, a camera at 0x33 on each
 * port), same Melexis code and a Pi-adapted bus driver (jetson/), same readings (4 images/s, emissivity 0.95, room = sensor
 * temperature - 8) and the same files. New here: times on the kernel clock of evtget and rgbget_pi (frames.csv), a
 * picture and a status file for the Pi's dashboard, and care for cameras that are missing, lost or stuck.
 * README.md has the wiring, the options and the reasons.
 */
#include <errno.h>
#include <getopt.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <time.h>
#include <unistd.h>

#include "MLX90640_API.h"
#include "MLX90640_I2C_Driver.h"

#define VERSION "0.1"
#define I2C_DEVICE "/dev/i2c-1"
#define MUX_ADDR 0x70
#define MLX_ADDR 0x33
#define COLS 32
#define ROWS 24
#define PIXELS (COLS * ROWS)
#define RATE_4HZ 0x03
#define EMISSIVITY 0.95f
#define SETTLE 3                    /* readings of each half of the sensor before its image is used, see update() */
#define TRANSFER_BUDGET_NS 400000000LL   /* a camera's 1.6 kB calibration takes 150 ms at 100 kHz, 40 ms at 400 kHz */
#define READY_TIMEOUT_NS 600000000LL /* a half image is due every 250 ms */
#define PLAUSIBLE_MIN (-50.0f)      /* the limits of the Jetson's --probe */
#define PLAUSIBLE_MAX 500.0f
#define QUEUE_MAX 64

enum { EXIT_DROPPED = 3, EXIT_NO_CAMERA = 4, EXIT_LOW_STORAGE = 5 };

typedef struct {
    int port;
    paramsMLX90640 params;
    uint16_t raw[834];
    float to[PIXELS], min, max, avg, ta;
    int64_t mono_ns, wall_ms, preview_ns, last_ready;
    int view_state, connected, ok;              /* ok: this round brought an image that can be used */
    int halves[2], failures;
    int64_t retry_at, retry_wait;
    int index;
    uint64_t read_errors, implausible;
} cam_t;

static cam_t cams[8];
static int n_cams;

/* ------------------------------------------------------------------ helpers */
static volatile sig_atomic_t g_stop = 0;
static void on_signal(int sig) { (void)sig; g_stop = 1; }

static int64_t now_ns(clockid_t c) {
    struct timespec ts;
    clock_gettime(c, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

/* Write v as n little-endian bytes; returns the place after them. */
static uint8_t *put_le(uint8_t *p, uint64_t v, int n) {
    for (int i = 0; i < n; i++) p[i] = (uint8_t)(v >> (8 * i));
    return p + n;
}

static uint8_t *put_float(uint8_t *p, float f) {
    uint32_t u;
    memcpy(&u, &f, sizeof u);
    return put_le(p, u, 4);
}

static void json_str(FILE *f, const char *s) {
    fputc('"', f);
    for (; *s; s++) {
        if (*s == '"' || *s == '\\') fputc('\\', f);
        if ((unsigned char)*s >= 0x20) fputc(*s, f);
    }
    fputc('"', f);
}

/* mkdir -p: create the folder and any missing parents. */
static int mkdir_p(const char *dir) {
    char tmp[1024];
    if (snprintf(tmp, sizeof tmp, "%s", dir) >= (int)sizeof tmp || !*dir) {
        errno = ENAMETOOLONG;
        return -1;
    }
    for (char *p = tmp + 1; *p; p++) {
        if (*p != '/') continue;
        *p = 0;
        if (mkdir(tmp, 0755) && errno != EEXIST) return -1;
        *p = '/';
    }
    return (mkdir(tmp, 0755) && errno != EEXIST) ? -1 : 0;
}

/* Open FILE.tmp for a file that readers must only ever see whole; finish() renames it into place. */
static FILE *begin(const char *path, char *tmp, size_t n) {
    if (snprintf(tmp, n, "%s.tmp.%ld", path, (long)getpid()) >= (int)n) {
        errno = ENAMETOOLONG;
        return NULL;
    }
    return fopen(tmp, "wb");
}
static int finish(FILE *f, const char *tmp, const char *path, int error) {
    if (!error && ferror(f)) error = errno ? errno : EIO;
    if (fclose(f) != 0 && !error) error = errno;
    if (!error && rename(tmp, path) != 0) error = errno;
    if (!error) return 0;
    unlink(tmp);
    errno = error;
    return -1;
}

static int storage_exit(int error) {
    return error == ENOSPC || error == EDQUOT ? EXIT_LOW_STORAGE : 1;
}

static int check_storage(const char *out, double min_gb) {
    if (min_gb == 0) return 0;
    struct statvfs fs;
    char path[1024];
    snprintf(path, sizeof path, "%s", out);
    while (statvfs(path, &fs) != 0) {
        if (errno != ENOENT || !strcmp(path, ".") || !strcmp(path, "/")) return 1;
        char *slash = strrchr(path, '/');
        if (!slash) strcpy(path, ".");
        else if (slash == path) path[1] = '\0';
        else *slash = '\0';
    }
    return (double)fs.f_bavail * fs.f_frsize < min_gb * 1e9 ? EXIT_LOW_STORAGE : 0;
}

/* ------------------------------------------------------------------ colours */
/* The Jetson's display colours: OpenCV's JET map, from the image's coldest to its warmest pixel. */
static uint8_t jet_part(double v) { return (uint8_t)lrint(255.0 * (v < 0 ? 0 : v > 1 ? 1 : v)); }

static void paint(const float *to, float min, float max, uint8_t *rgb) {
    for (int i = 0; i < PIXELS; i++) {
        double x = max > min ? (double)lrint((to[i] - min) * 255.0 / (max - min)) / 255.0 : 0.0;
        *rgb++ = jet_part(fmin(4 * x - 1.5, 4.5 - 4 * x));
        *rgb++ = jet_part(fmin(4 * x - 0.5, 3.5 - 4 * x));
        *rgb++ = jet_part(fmin(4 * x + 0.5, 2.5 - 4 * x));
    }
}

/* ------------------------------------------------------------------ files, written by a thread of their own */
typedef struct {
    float to[PIXELS], min, max, avg, ta;
    int port, index;
    int64_t mono_ns, wall_ms;
} job_t;

static struct {
    pthread_mutex_t mu;
    pthread_cond_t cv;
    job_t q[QUEUE_MAX];
    int head, count, done, error;
    uint64_t dropped, saved, bytes, saved_by_port[8];
    const char *dir;
    int tif;
    FILE *csv;
} W = {.mu = PTHREAD_MUTEX_INITIALIZER, .cv = PTHREAD_COND_INITIALIZER};

/* The Jetson's data_capture file (save_thermal_json in its tool.cpp), byte for byte. */
static long write_json(FILE *f, const job_t *j) {
    char when[40];
    time_t sec = (time_t)(j->wall_ms / 1000);
    struct tm tm;
    strftime(when, sizeof when, "%Y-%m-%d %H:%M:%S", localtime_r(&sec, &tm));
    fprintf(f, "{\n  \"mux_port\": %d,\n  \"frame_index\": %d,\n  \"timestamp\": \"%s.%03d\",\n", j->port, j->index, when,
            (int)(j->wall_ms % 1000));
    fprintf(f, "  \"unix_time\": %ld,\n  \"unix_time_ms\": %lld,\n  \"avg\": %f,\n  \"data\": [\n", (long)sec, (long long)j->wall_ms, j->avg);
    for (int i = 0; i < PIXELS; i++) fprintf(f, "    %.2f%s", j->to[i], i < PIXELS - 1 ? ",\n" : "\n");
    fprintf(f, "  ]\n}\n");
    return ftell(f);
}

/* The Jetson's color_capture file: 32 x 24 display colours, uncompressed TIFF. Not temperatures any more. */
static long write_tif(FILE *f, const job_t *j) {
    enum { TAGS = 12, IFD = 8, AFTER = IFD + 2 + TAGS * 12 + 4, BITS = AFTER, DATE = BITS + 6, DATE_LEN = 24, DATA = DATE + DATE_LEN };
    uint8_t b[DATA + PIXELS * 3] = {'I', 'I', 42, 0, IFD};
    const uint32_t tag[TAGS][4] = {     /* number, type (2 text, 3 short, 4 long), count, value or place */
        {256, 3, 1, COLS}, {257, 3, 1, ROWS}, {258, 3, 3, BITS}, {259, 3, 1, 1}, {262, 3, 1, 2}, {273, 4, 1, DATA}, {274, 3, 1, 1},
        {277, 3, 1, 3}, {278, 3, 1, ROWS}, {279, 4, 1, PIXELS * 3}, {284, 3, 1, 1}, {306, 2, DATE_LEN, DATE}};
    uint8_t *p = put_le(b + IFD, TAGS, 2);
    for (int i = 0; i < TAGS; i++) p = put_le(put_le(put_le(put_le(p, tag[i][0], 2), tag[i][1], 2), tag[i][2], 4), tag[i][3], 4);
    for (int i = 0; i < 3; i++) put_le(b + BITS + 2 * i, 8, 2);
    char when[40], text[64];
    time_t sec = (time_t)(j->wall_ms / 1000);
    struct tm tm;
    strftime(when, sizeof when, "%Y:%m:%d %H:%M:%S", localtime_r(&sec, &tm));
    snprintf(text, sizeof text, "%s.%03d", when, (int)(j->wall_ms % 1000));
    memcpy(b + DATE, text, DATE_LEN - 1);
    paint(j->to, j->min, j->max, b + DATA);
    return fwrite(b, 1, sizeof b, f) == sizeof b ? (long)sizeof b : -1;
}

static void *writer(void *unused) {
    (void)unused;
    for (;;) {
        pthread_mutex_lock(&W.mu);
        while (!W.count && !W.done) pthread_cond_wait(&W.cv, &W.mu);
        if (!W.count) { pthread_mutex_unlock(&W.mu); return NULL; }
        static job_t j;
        j = W.q[W.head];
        W.head = (W.head + 1) % QUEUE_MAX;
        W.count--;
        pthread_mutex_unlock(&W.mu);

        char name[96], path[1200], tmp[1280];
        snprintf(name, sizeof name, "%s_capture_%d_%d_%lld.%s", W.tif ? "color" : "data", j.port, j.index, (long long)j.wall_ms,
                 W.tif ? "tif" : "json");
        snprintf(path, sizeof path, "%s/%s", W.dir, name);
        FILE *f = begin(path, tmp, sizeof tmp);
        long bytes = f ? (W.tif ? write_tif(f, &j) : write_json(f, &j)) : -1;
        int error = bytes < 0 ? (errno ? errno : EIO) : 0;
        if (f && finish(f, tmp, path, error) != 0) error = errno;
        if (!error) {
            off_t offset = ftello(W.csv);
            if (offset < 0 ||
                fprintf(W.csv, "%d,%d,%lld,%lld,%.2f,%.2f,%.2f,%.2f,%s\n",
                        j.index, j.port, (long long)j.mono_ns, (long long)j.wall_ms,
                        j.min, j.max, j.avg, j.ta, name) < 0) {
                error = errno ? errno : EIO;
                if (offset >= 0 && ftruncate(fileno(W.csv), offset) != 0)
                    perror("error: cannot roll back frames.csv");
                if (unlink(path) != 0) perror("error: cannot remove unindexed thermal image");
            }
        }
        pthread_mutex_lock(&W.mu);
        if (error) {
            fprintf(stderr, "error: cannot write %s: %s\n", path, strerror(error));
            W.error = error;
            pthread_mutex_unlock(&W.mu);
            return NULL;
        } else {
            W.saved++;
            W.saved_by_port[j.port]++;
            W.bytes += (uint64_t)bytes;
        }
        pthread_mutex_unlock(&W.mu);
    }
}

static void save(cam_t *c, int64_t mono_ns, int64_t wall_ms) {
    pthread_mutex_lock(&W.mu);
    if (W.error) { pthread_mutex_unlock(&W.mu); return; }
    if (W.count == QUEUE_MAX) W.dropped++;
    else {
        job_t *j = &W.q[(W.head + W.count++) % QUEUE_MAX];
        memcpy(j->to, c->to, sizeof j->to);
        j->min = c->min; j->max = c->max; j->avg = c->avg; j->ta = c->ta;
        j->port = c->port; j->index = c->index++;
        j->mono_ns = mono_ns; j->wall_ms = wall_ms;
        pthread_cond_signal(&W.cv);
    }
    pthread_mutex_unlock(&W.mu);
}

/* ------------------------------------------------------------------ cameras */
/* Which of the eight ports have a camera: found[port] = 1. Returns how many. */
static int scan(int found[8]) {
    int n = 0;
    uint16_t v;
    for (int p = 0; p < 8 && !g_stop; p++) {
        MLX90640_I2CSetDeadline(now_ns(CLOCK_MONOTONIC) + TRANSFER_BUDGET_NS);
        MLX90640_I2CSetPort((uint8_t)p);
        found[p] = MLX90640_I2CRead(MLX_ADDR, MLX90640_STATUS_REG, 1, &v) == 0;
        n += found[p];
    }
    MLX90640_I2CSetDeadline(0);
    return n;
}

/* Read a camera's calibration and set its rate; the settling (see update) starts again. */
static int connect_cam(cam_t *c) {
    uint16_t ee[832];
    c->connected = c->ok = 0;
    c->failures = 0;
    MLX90640_I2CSetPort((uint8_t)c->port);
    MLX90640_I2CSetDeadline(now_ns(CLOCK_MONOTONIC) + TRANSFER_BUDGET_NS);
    int read = MLX90640_DumpEE(MLX_ADDR, ee);
    MLX90640_I2CSetDeadline(0);
    if (read != 0) return -1;
    int e = MLX90640_ExtractParameters(ee, &c->params);
    if (e != 0) {
        fprintf(stderr, "warn: port %d: calibration data not valid (%d)\n", c->port, e);
        return -1;
    }
    MLX90640_I2CSetDeadline(now_ns(CLOCK_MONOTONIC) + TRANSFER_BUDGET_NS);
    int rate = MLX90640_SetRefreshRate(MLX_ADDR, RATE_4HZ);
    MLX90640_I2CSetDeadline(0);
    if (rate != 0) return -1;
    c->last_ready = now_ns(CLOCK_MONOTONIC);
    c->preview_ns = 0;
    memset(c->to, 0, sizeof c->to);
    c->halves[0] = c->halves[1] = 0;
    return c->connected = 1, 0;
}

/* Give up on a camera for a while: 5 s, then twice as long each time, at most a minute. */
static void lose(cam_t *c, const char *why) {
    fprintf(stderr, "warn: thermal camera on port %d %s\n", c->port, why);
    c->connected = c->ok = 0;
    c->preview_ns = 0;
    c->retry_wait = c->retry_wait ? (c->retry_wait * 2 > 60 ? 60 : c->retry_wait * 2) : 5;
    c->retry_at = now_ns(CLOCK_MONOTONIC) + c->retry_wait * 1000000000LL;
}

static void read_cam(cam_t *c) {
    c->ok = 0;
    if (!c->connected) return;
    MLX90640_I2CSetPort((uint8_t)c->port);
    int read = MLX90640_I2CTryFrame(MLX_ADDR, c->raw, now_ns(CLOCK_MONOTONIC) + TRANSFER_BUDGET_NS);
    int64_t now = now_ns(CLOCK_MONOTONIC);
    if (read == MLX90640_FRAME_NOT_READY) {
        if (now - c->last_ready >= READY_TIMEOUT_NS) {
            c->read_errors++;
            lose(c, "answers but sends no image");
        }
        return;
    }
    if (read >= 0) {
        c->last_ready = c->mono_ns = now;
        c->wall_ms = now_ns(CLOCK_REALTIME) / 1000000;
        c->ok = 1;
        c->failures = 0;
        return;
    }
    c->preview_ns = 0;
    if (g_stop) return;
    c->read_errors++;
    if (++c->failures >= 4) lose(c, "does not answer any more");
}

/* Turn a new half image into temperatures. The sensor sends its image in two halves (a chess pattern), and after its
 * rate is written the first readings are old or far off (0, -34 or 180 degrees in the Jetson's recordings of
 * 2026-11-19). In all ten camera runs there, the image is right once each half was read three times. */
static void update(cam_t *c) {
    if (!c->ok) return;
    c->ta = MLX90640_GetTa(c->raw, &c->params);
    float values[PIXELS];
    memcpy(values, c->to, sizeof values);
    MLX90640_CalculateTo(c->raw, &c->params, EMISSIVITY, c->ta - 8.0f, values);
    int mode = !!(c->raw[832] & MLX90640_CTRL_MEAS_MODE_MASK);
    MLX90640_BadPixelsCorrection(c->params.brokenPixels, values, mode, &c->params);
    MLX90640_BadPixelsCorrection(c->params.outlierPixels, values, mode, &c->params);
    int *half = &c->halves[c->raw[833] & 1];
    if (*half < SETTLE) (*half)++;
    if (c->halves[0] < SETTLE || c->halves[1] < SETTLE) {
        memcpy(c->to, values, sizeof values);
        c->ok = 0;
        return;
    }
    float min = INFINITY, max = -INFINITY, sum = 0;
    int bad = 0;
    for (int i = 0; i < PIXELS; i++) {
        float v = values[i];
        if (!(v > PLAUSIBLE_MIN && v < PLAUSIBLE_MAX)) bad = 1;      /* also true for not-a-number */
        if (v < min) min = v;
        if (v > max) max = v;
        sum += v;
    }
    if (bad) { c->implausible++; c->ok = 0; c->preview_ns = 0; return; }
    memcpy(c->to, values, sizeof values);
    c->preview_ns = c->mono_ns;
    c->min = min; c->max = max; c->avg = sum / PIXELS;
    c->retry_wait = 0;
}

/* ------------------------------------------------------------------ for the dashboard */
static int preview_state(const cam_t *c, int64_t now) {
    if (!c->connected) return 0;
    return c->preview_ns && now - c->preview_ns < READY_TIMEOUT_NS ? 1 : 2;
}

static void write_view(const char *path, int64_t mono_ns, uint32_t number) {
    static uint8_t b[32 + 8 * (12 + PIXELS * 3)];
    char tmp[1100];
    memset(b, 0, sizeof b);
    memcpy(b, "THV1", 4);
    uint8_t *p = put_le(put_le(put_le(b + 4, (uint64_t)n_cams, 2), COLS, 2), ROWS, 2) + 2;
    put_le(put_le(p, (uint64_t)mono_ns, 8), number, 4);
    p = b + 32;
    for (int k = 0; k < n_cams; k++, p += 12 + PIXELS * 3) {
        cam_t *c = &cams[k];
        p[0] = (uint8_t)c->port;
        p[1] = (uint8_t)c->view_state;
        if (c->view_state != 1) continue;
        put_float(put_float(p + 4, c->min), c->max);
        paint(c->to, c->min, c->max, p + 12);
    }
    FILE *f = begin(path, tmp, sizeof tmp);
    if (!f) return;
    fwrite(b, 1, (size_t)(p - b), f);
    finish(f, tmp, path, 0);
}

static void put_ports(FILE *f, const int found[8]) {
    fputc('[', f);
    for (int p = 0, n = 0; p < 8; p++) if (found[p]) fprintf(f, "%s%d", n++ ? ", " : "", p);
    fputc(']', f);
}

static void write_status(const char *path, const char *mode, const char *error, double fps, const int found[8]) {
    char tmp[1100];
    FILE *f = path ? begin(path, tmp, sizeof tmp) : NULL;
    if (!f) return;
    fprintf(f, "{\"mode\": \"%s\", \"t_wall_ms\": %lld", mode, (long long)(now_ns(CLOCK_REALTIME) / 1000000));
    if (error) { fprintf(f, ", \"error\": "); json_str(f, error); }
    if (found) {
        uint64_t odd = 0;
        for (int k = 0; k < n_cams; k++) odd += cams[k].implausible;
        pthread_mutex_lock(&W.mu);
        fprintf(f, ", \"fps\": %.1f, \"format\": \"%s\", \"saved\": %llu, \"dropped\": %llu, \"mb_written\": %.1f, \"not_plausible\": %llu", fps,
                W.tif ? "tif" : "json", (unsigned long long)W.saved, (unsigned long long)W.dropped, W.bytes / 1e6, (unsigned long long)odd);
        pthread_mutex_unlock(&W.mu);
        fprintf(f, ", \"ports_with_a_camera\": ");
        put_ports(f, found);
        fprintf(f, ", \"cameras\": [");
        int64_t now = now_ns(CLOCK_MONOTONIC);
        for (int k = 0; k < n_cams; k++) {
            cam_t *c = &cams[k];
            int state = preview_state(c, now);
            int settling = c->connected && (c->halves[0] < SETTLE || c->halves[1] < SETTLE);
            fprintf(f, "%s{\"port\": %d, \"state\": \"%s\"", k ? ", " : "", c->port,
                     !c->connected ? "no camera" : settling ? "starting" :
                     state == 1 ? "ok" : "no image");
            if (state == 1) fprintf(f, ", \"min_c\": %.1f, \"max_c\": %.1f", c->min, c->max);
            fprintf(f, ", \"read_errors\": %llu}", (unsigned long long)c->read_errors);
        }
        fputc(']', f);
    }
    fprintf(f, "}\n");
    finish(f, tmp, path, 0);
}

/* ------------------------------------------------------------------ main */
static void usage(const char *me) {
    printf("Usage: %s (-l | -o DIR) [options]\n"
           "Record or preview MLX90640 thermal cameras behind a TCA9548A mux (0x70) on " I2C_DEVICE ".\n\n"
           "  -o, --out DIR        record into DIR until Ctrl-C\n"
           "  -l, --live           no files, only --view and --status\n"
           "  -s, --seconds N      stop after N seconds\n"
           "      --ports LIST     mux ports of the cameras, from left to right (default 2,5,4)\n"
           "      --format F       json = temperatures (default), tif = display colours only\n"
           "      --view FILE      replace FILE with new pictures or camera states\n"
           "      --status FILE    once a second, write a small JSON status to FILE\n"
           "      --min-free-gb N  stop recording below this much free disk (default 2)\n"
           "      --probe          list the mux ports that have a camera, then exit\n"
           "Exit codes: 0 clean; 1 failure; 2 wrong options; 3 dropped images; 4 no camera; 5 low storage.\n", me);
}

static int parse_nonnegative(const char *text, double *value) {
    char *end;
    errno = 0;
    *value = strtod(text, &end);
    return errno || end == text || *end || !isfinite(*value) || *value < 0;
}

/* "2,5,4" -> cams[]; the order is kept. 0, or -1 if it is not one to eight different digits 0..7 with commas. */
static int parse_ports(const char *s) {
    n_cams = 0;
    for (;;) {
        if (*s < '0' || *s > '7') return -1;
        for (int k = 0; k < n_cams; k++) if (cams[k].port == *s - '0') return -1;
        cams[n_cams++].port = *s++ - '0';
        if (!*s) return 0;
        if (*s++ != ',') return -1;
    }
}

int main(int argc, char **argv) {
    const char *out = NULL, *ports = "2,5,4", *format = "json", *view = NULL, *status = NULL;
    double seconds = 0, min_free_gb = 2.0;
    int live = 0, probe = 0, opt;
    static const struct option longopts[] = {
        {"out", required_argument, 0, 'o'}, {"live", no_argument, 0, 'l'}, {"seconds", required_argument, 0, 's'},
        {"ports", required_argument, 0, 1}, {"format", required_argument, 0, 2}, {"view", required_argument, 0, 3},
        {"status", required_argument, 0, 4}, {"min-free-gb", required_argument, 0, 5}, {"probe", no_argument, 0, 6},
        {"help", no_argument, 0, 'h'}, {0, 0, 0, 0}};
    while ((opt = getopt_long(argc, argv, "o:ls:h", longopts, NULL)) != -1) {
        switch (opt) {
        case 'o': out = optarg; break;
        case 'l': live = 1; break;
        case 's':
            if (parse_nonnegative(optarg, &seconds)) { fputs("error: invalid --seconds\n", stderr); return 2; }
            break;
        case 1: ports = optarg; break;
        case 2: format = optarg; break;
        case 3: view = optarg; break;
        case 4: status = optarg; break;
        case 5:
            if (parse_nonnegative(optarg, &min_free_gb)) { fputs("error: invalid --min-free-gb\n", stderr); return 2; }
            break;
        case 6: probe = 1; break;
        case 'h': usage(argv[0]); return 0;
        default: return 2;
        }
    }
    if (optind != argc || (probe && (out || live)) || (out && (!*out || strlen(out) > 950))) {
        fputs("error: invalid output path or extra arguments\n", stderr);
        return 2;
    }
    if (parse_ports(ports)) { fprintf(stderr, "error: --ports must be different digits from 0 to 7 with commas, like 2,5,4\n"); return 2; }
    if (strcmp(format, "json") && strcmp(format, "tif")) { fprintf(stderr, "error: --format must be json or tif\n"); return 2; }
    if (!probe && !live == !out) { fprintf(stderr, "error: give either -l (live only) or -o DIR (record)\n"); return 2; }

    struct sigaction sa = {.sa_handler = on_signal, .sa_flags = SA_RESTART};
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    setvbuf(stdout, NULL, _IOLBF, 0);

    /* ---- find the cameras */
    char error[256] = "";
    int found[8] = {0}, connected = 0;
    if (access(I2C_DEVICE, R_OK | W_OK))
        snprintf(error, sizeof error, errno == EACCES ? "no permission to use " I2C_DEVICE " (is this user in the group i2c?)"
                                                      : "I2C is off on this Pi: there is no " I2C_DEVICE);
    else {
        MLX90640_I2CSetDeadline(now_ns(CLOCK_MONOTONIC) + TRANSFER_BUDGET_NS);
        int mux = MLX90640_I2CInit() == 0 ? MLX90640_I2CProbeMux() : -1;
        MLX90640_I2CSetDeadline(0);
        if (mux < 0) {
            if (g_stop) return 0;
            const char *message = "Could not open or lock the thermal bus.";
            fprintf(stderr, "%s\n", message);
            write_status(status, "off", message, 0, NULL);
            return 1;
        }
        if (!mux) {
            snprintf(error, sizeof error, "the thermal mux does not answer (address 0x%02X on " I2C_DEVICE "): check its cable and power", MUX_ADDR);
            fprintf(stderr, "%s\n", error);
            write_status(status, "off", error, 0, NULL);
            return EXIT_NO_CAMERA;
        }
        int n = scan(found);
        if (g_stop) return 0;
        if (probe) {
            for (int p = 0; p < 8; p++) printf("  port %d: %s\n", p, found[p] ? "camera" : "-");
            return n ? 0 : EXIT_NO_CAMERA;
        }
        for (int k = 0; k < n_cams; k++) {
            if (g_stop) return 0;
            if (found[cams[k].port] && connect_cam(&cams[k]) == 0) connected++;
            else lose(&cams[k], "not found");
        }
        if (!connected) {
            int at = snprintf(error, sizeof error, "no thermal camera on mux ports ");
            for (int k = 0; k < n_cams; k++) at += snprintf(error + at, sizeof error - (size_t)at, "%s%d", k ? ", " : "", cams[k].port);
            for (int p = 0, first = 1; p < 8; p++)
                if (found[p]) { at += snprintf(error + at, sizeof error - (size_t)at, "%s%d", first ? " (found on: " : ", ", p); first = 0; }
            if (n) snprintf(error + at, sizeof error - (size_t)at, ")");
        }
    }
    if (error[0]) {
        fprintf(stderr, "error: %s\n", error);
        write_status(status, "off", error, 0, NULL);
        return EXIT_NO_CAMERA;
    }

    /* ---- files */
    pthread_t writer_thread;
    sigset_t stop_signals, before;
    sigemptyset(&stop_signals);
    sigaddset(&stop_signals, SIGINT);
    sigaddset(&stop_signals, SIGTERM);
    W.tif = !strcmp(format, "tif");
    int failure = 0;
    if (out) {
        failure = check_storage(out, min_free_gb);
        if (failure) {
            const char *message = failure == EXIT_LOW_STORAGE ? "disk almost full" : "cannot check free storage";
            fprintf(stderr, "%s\n", message);
            write_status(status, "off", message, 0, NULL);
            return failure;
        }
        char path[1100];
        snprintf(path, sizeof path, "%s/frames.csv", out);
        if (mkdir_p(out) || !(W.csv = fopen(path, "wx"))) {
            int exit_code = storage_exit(errno);
            snprintf(error, sizeof error, "cannot write to %s: %s", out, strerror(errno));
            fprintf(stderr, "error: %s\n", error);
            write_status(status, "off", error, 0, NULL);
            return exit_code;
        }
        /* Unbuffered so a failed row cannot be written again after truncation. */
        if (setvbuf(W.csv, NULL, _IONBF, 0) != 0 ||
            fputs("idx,port,mono_ns,wall_ms,min_c,max_c,avg_c,sensor_c,file\n", W.csv) == EOF) {
            int exit_code = storage_exit(errno);
            fclose(W.csv);
            unlink(path);
            write_status(status, "off", "cannot write frames.csv", 0, NULL);
            return exit_code;
        }
        W.dir = out;
        pthread_sigmask(SIG_BLOCK, &stop_signals, &before);     /* signals go to the main thread */
        int created = pthread_create(&writer_thread, NULL, writer, NULL);
        pthread_sigmask(SIG_SETMASK, &before, NULL);
        if (created) {
            fclose(W.csv);
            write_status(status, "off", "cannot start thermal writer", 0, NULL);
            return 1;
        }
    }
    const char *mode = out ? "recording" : "live", *reason = "signal";
    const int64_t start_mono = now_ns(CLOCK_MONOTONIC), start_wall = now_ns(CLOCK_REALTIME);
    int64_t last_status = start_mono;
    int64_t next_view = start_mono;
    int64_t view_stamp = start_mono;
    uint32_t rounds = 0, rounds_then = 0;
    write_status(status, mode, NULL, 0, found);
    printf("mlxget_pi: %d of %d cameras, 4 images/s each, %s\n", connected, n_cams, out ? out : "live only");

    /* ---- one round = one (half) image from every camera, one after the other */
    while (!g_stop) {
        int64_t now = now_ns(CLOCK_MONOTONIC);
        if (seconds > 0 && (now - start_mono) / 1e9 >= seconds) { reason = "time is up"; break; }

        int any = 0, active = 0;
        for (int k = 0; k < n_cams && !g_stop; k++) {
            cam_t *c = &cams[k];
            if (!c->connected && now >= c->retry_at) {
                if (connect_cam(c) == 0) {
                    found[c->port] = 1;
                    fprintf(stderr, "mlxget_pi: thermal camera on port %d is back\n", c->port);
                }
                else lose(c, "still not found");
            }
            read_cam(c);
            if (!c->connected) found[c->port] = 0;
            update(c);
            if (out && c->ok) save(c, c->mono_ns, c->wall_ms);
            any |= c->ok;
            active += c->connected;
        }
        const int64_t mono = now_ns(CLOCK_MONOTONIC);
        if (mono >= next_view || (out && !active)) {
            int changed = next_view == start_mono;
            int64_t newest = view_stamp;
            for (int k = 0; k < n_cams; k++) {
                cam_t *c = &cams[k];
                int state = preview_state(c, mono);
                changed |= state != c->view_state;
                c->view_state = state;
                if (state == 1 && c->preview_ns > newest) newest = c->preview_ns;
            }
            if (newest > view_stamp) {
                rounds++;
                changed = 1;
            }
            view_stamp = newest;
            if (view && changed) write_view(view, view_stamp, rounds);
            next_view = mono + 225000000;
        }
        if (out && !active && !g_stop) {
            failure = EXIT_NO_CAMERA;
            reason = "all thermal cameras lost";
            fprintf(stderr, "error: %s\n", reason);
            break;
        }

        if (mono - last_status >= 1000000000LL) {
            write_status(status, mode, NULL, (rounds - rounds_then) / ((mono - last_status) / 1e9), found);
            last_status = mono;
            rounds_then = rounds;
            if (out && (failure = check_storage(out, min_free_gb))) {
                reason = failure == EXIT_LOW_STORAGE ? "disk almost full" : "cannot check free storage";
                break;
            }
        }
        pthread_mutex_lock(&W.mu);
        int write_error = W.error;
        pthread_mutex_unlock(&W.mu);
        if (write_error) { failure = storage_exit(write_error); reason = "write error"; break; }
        if (!any && !g_stop) usleep(5000);
    }

    /* ---- finish */
    if (out) {
        pthread_mutex_lock(&W.mu);
        W.done = 1;
        pthread_cond_signal(&W.cv);
        pthread_mutex_unlock(&W.mu);
        pthread_join(writer_thread, NULL);
        if (fclose(W.csv) != 0 && !W.error) W.error = errno ? errno : EIO;
        if (W.error) { failure = storage_exit(W.error); reason = "write error"; }
        const int64_t stop_mono = now_ns(CLOCK_MONOTONIC), stop_wall = now_ns(CLOCK_REALTIME);
        uint64_t odd = 0;
        for (int k = 0; k < n_cams; k++) odd += cams[k].implausible;
        char path[1100], tmp[1200];
        snprintf(path, sizeof path, "%s/run.json", out);
        FILE *j = begin(path, tmp, sizeof tmp);
        if (j) {
            fprintf(j, "{\n  \"recorder\": \"mlxget_pi\",\n  \"version\": \"" VERSION "\",\n  \"camera\": \"MLX90640\",\n  \"size\": [32, 24],\n");
            fprintf(j, "  \"bus\": \"" I2C_DEVICE "\",\n  \"mux_address\": \"0x%02X\",\n  \"format\": \"%s\",\n", MUX_ADDR, format);
            fprintf(j, "  \"refresh_hz\": 4,\n  \"emissivity\": %.2f,\n  \"reflected_temperature\": \"sensor temperature - 8\",\n", EMISSIVITY);
            fprintf(j, "  \"cameras\": [");
            for (int k = 0; k < n_cams; k++)
                fprintf(j, "%s\n    {\"port\": %d, \"place_from_left\": %d, \"saved\": %llu, \"read_errors\": %llu, \"images_not_plausible\": %llu}",
                        k ? "," : "", cams[k].port, k + 1, (unsigned long long)W.saved_by_port[cams[k].port],
                        (unsigned long long)cams[k].read_errors, (unsigned long long)cams[k].implausible);
            fprintf(j, "\n  ],\n  \"ports_with_a_camera\": ");
            put_ports(j, found);
            fprintf(j, ",\n  \"frames_saved\": %llu,\n  \"frames_dropped_queue_full\": %llu,\n  \"images_not_plausible\": %llu,\n",
                    (unsigned long long)W.saved, (unsigned long long)W.dropped, (unsigned long long)odd);
            fprintf(j, "  \"mb_written\": %.2f,\n  \"start_wall_ms\": %lld,\n  \"start_mono_ns\": %lld,\n", W.bytes / 1e6,
                    (long long)(start_wall / 1000000), (long long)start_mono);
            fprintf(j, "  \"stop_wall_ms\": %lld,\n  \"stop_mono_ns\": %lld,\n", (long long)(stop_wall / 1000000), (long long)stop_mono);
            fprintf(j, "  \"duration_s\": %.1f,\n  \"stop_reason\": \"%s\",\n", (stop_mono - start_mono) / 1e9, reason);
            fprintf(j, "  \"timestamp_basis\": \"per_camera_after_read\",\n");
            fprintf(j, "  \"clock\": \"mono_ns = CLOCK_MONOTONIC and wall_ms = Unix ms, both sampled after each camera read. "
                       "Sensor exposure timing on the Pi has not been calibrated.\"\n}\n");
        }
        if ((!j || finish(j, tmp, path, 0) != 0) && !failure) {
            failure = storage_exit(errno);
            reason = "could not save run.json";
        }
        printf("mlxget_pi: %llu images saved, %llu dropped, %s\n", (unsigned long long)W.saved, (unsigned long long)W.dropped, reason);
    }
    write_status(status, "off", failure ? reason : NULL, 0, NULL);
    return failure ? failure : W.dropped ? EXIT_DROPPED : 0;
}
