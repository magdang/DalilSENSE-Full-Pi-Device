/* mlxget_pi: record and preview the MLX90640 thermal cameras behind a TCA9548A mux on the Raspberry Pi 5.
 *
 * The Pi's counterpart of the Jetson's `mlxget`: same wiring (one mux at 0x70 on /dev/i2c-1, a camera at 0x33 on each
 * port), same driver and Melexis code (jetson/, unchanged), same readings (4 images/s, emissivity 0.95, room = sensor
 * temperature - 8) and the same files. New here: times on the kernel clock of evtget and rgbget_pi (frames.csv), a
 * picture and a status file for the Pi's dashboard, and care for cameras that are missing, lost or stuck.
 * README.md has the wiring, the options and the reasons.
 */
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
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
#define READY_TIMEOUT_NS 600000000LL /* a half image is due every 250 ms */
#define PLAUSIBLE_MIN (-50.0f)      /* the limits of the Jetson's --probe */
#define PLAUSIBLE_MAX 500.0f
#define QUEUE_MAX 64

enum { EXIT_DROPPED = 3, EXIT_NO_CAMERA = 4 };

typedef struct {
    int port;
    paramsMLX90640 params;
    uint16_t raw[834];
    float to[PIXELS], min, max, avg, ta;
    int connected, ok;              /* ok: this round brought an image that can be used */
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
    snprintf(tmp, sizeof tmp, "%s", dir);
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
    snprintf(tmp, n, "%s.tmp", path);
    return fopen(tmp, "wb");
}
static void finish(FILE *f, const char *tmp, const char *path) {
    if (fclose(f) == 0) rename(tmp, path);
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
    fwrite(b, 1, sizeof b, f);
    return (long)sizeof b;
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

        char name[96], path[1200];
        snprintf(name, sizeof name, "%s_capture_%d_%d_%lld.%s", W.tif ? "color" : "data", j.port, j.index, (long long)j.wall_ms,
                 W.tif ? "tif" : "json");
        snprintf(path, sizeof path, "%s/%s", W.dir, name);
        FILE *f = fopen(path, "wb");
        long bytes = f ? (W.tif ? write_tif(f, &j) : write_json(f, &j)) : 0;
        int bad = !f || ferror(f);
        if (f && fclose(f)) bad = 1;
        if (!bad) {
            fprintf(W.csv, "%d,%d,%lld,%lld,%.2f,%.2f,%.2f,%.2f,%s\n", j.index, j.port, (long long)j.mono_ns, (long long)j.wall_ms,
                    j.min, j.max, j.avg, j.ta, name);
            bad = fflush(W.csv) != 0;
        }
        pthread_mutex_lock(&W.mu);
        if (bad) {
            if (!W.error) fprintf(stderr, "error: cannot write %s: %s\n", path, strerror(errno));
            W.error = 1;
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
/* Does the mux answer? Selects no port. The Jetson's driver only prints a line when it does not. */
static int mux_answers(void) {
    int fd = open(I2C_DEVICE, O_RDWR);
    if (fd < 0) return 0;
    uint8_t none = 0;
    struct i2c_msg m = {.addr = MUX_ADDR, .flags = 0, .len = 1, .buf = &none};
    struct i2c_rdwr_ioctl_data d = {.msgs = &m, .nmsgs = 1};
    flock(fd, LOCK_EX);
    int ok = ioctl(fd, I2C_RDWR, &d) >= 0;
    flock(fd, LOCK_UN);
    close(fd);
    return ok;
}

/* Which of the eight ports have a camera: found[port] = 1. Returns how many. */
static int scan(int found[8]) {
    int n = 0;
    uint16_t v;
    for (int p = 0; p < 8; p++) {
        MLX90640_I2CSetPort((uint8_t)p);
        found[p] = MLX90640_I2CRead(MLX_ADDR, MLX90640_STATUS_REG, 1, &v) == 0;
        n += found[p];
    }
    return n;
}

/* Read a camera's calibration and set its rate; the settling (see update) starts again. */
static int connect_cam(cam_t *c) {
    uint16_t ee[832];
    c->connected = c->ok = 0;
    c->failures = 0;
    MLX90640_I2CSetPort((uint8_t)c->port);
    if (MLX90640_DumpEE(MLX_ADDR, ee) != 0) return -1;
    int e = MLX90640_ExtractParameters(ee, &c->params);
    if (e != 0) {
        fprintf(stderr, "warn: port %d: calibration data not valid (%d)\n", c->port, e);
        return -1;
    }
    if (MLX90640_SetRefreshRate(MLX_ADDR, RATE_4HZ) != 0) return -1;
    c->halves[0] = c->halves[1] = 0;
    return c->connected = 1, 0;
}

/* Give up on a camera for a while: 5 s, then twice as long each time, at most a minute. */
static void lose(cam_t *c, const char *why) {
    fprintf(stderr, "warn: thermal camera on port %d %s\n", c->port, why);
    c->connected = c->ok = 0;
    c->retry_wait = c->retry_wait ? (c->retry_wait * 2 > 60 ? 60 : c->retry_wait * 2) : 5;
    c->retry_at = now_ns(CLOCK_MONOTONIC) + c->retry_wait * 1000000000LL;
}

/* Wait until the camera has a new half image: 0; -1 it does not answer; -2 it takes too long. The Melexis code waits
 * for ever and asks without a pause; so it is only called once there is something to fetch. */
static int wait_ready(void) {
    int64_t end = now_ns(CLOCK_MONOTONIC) + READY_TIMEOUT_NS;
    for (;;) {
        uint16_t status;
        if (MLX90640_I2CRead(MLX_ADDR, MLX90640_STATUS_REG, 1, &status) != 0) return -1;
        if (MLX90640_GET_DATA_READY(status)) return 0;
        if (now_ns(CLOCK_MONOTONIC) > end) return -2;
        usleep(2000);
    }
}

static void read_cam(cam_t *c) {
    c->ok = 0;
    if (!c->connected) return;
    MLX90640_I2CSetPort((uint8_t)c->port);
    int r = wait_ready();
    if (r == -2) { c->read_errors++; lose(c, "answers but sends no image"); return; }
    if (r == 0 && MLX90640_GetFrameData(MLX_ADDR, c->raw) >= 0) { c->ok = 1; c->failures = 0; return; }
    c->read_errors++;
    if (++c->failures >= 4) lose(c, "does not answer any more");
}

/* Turn a new half image into temperatures. The sensor sends its image in two halves (a chess pattern), and after its
 * rate is written the first readings are old or far off (0, -34 or 180 degrees in the Jetson's recordings of
 * 2026-11-19). In all ten camera runs there, the image is right once each half was read three times. */
static void update(cam_t *c) {
    if (!c->ok) return;
    c->ta = MLX90640_GetTa(c->raw, &c->params);
    MLX90640_CalculateTo(c->raw, &c->params, EMISSIVITY, c->ta - 8.0f, c->to);
    MLX90640_BadPixelsCorrection(c->params.brokenPixels, c->to, 1, &c->params);
    MLX90640_BadPixelsCorrection(c->params.outlierPixels, c->to, 1, &c->params);
    c->halves[c->raw[833] & 1]++;
    if (c->halves[0] < SETTLE || c->halves[1] < SETTLE) { c->ok = 0; return; }
    float min = INFINITY, max = -INFINITY, sum = 0;
    int bad = 0;
    for (int i = 0; i < PIXELS; i++) {
        float v = c->to[i];
        if (!(v > PLAUSIBLE_MIN && v < PLAUSIBLE_MAX)) bad = 1;      /* also true for not-a-number */
        if (v < min) min = v;
        if (v > max) max = v;
        sum += v;
    }
    if (bad) { c->implausible++; c->ok = 0; return; }
    c->min = min; c->max = max; c->avg = sum / PIXELS;
    c->retry_wait = 0;
}

/* ------------------------------------------------------------------ for the dashboard */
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
        p[1] = c->ok ? 1 : c->connected ? 2 : 0;
        if (!c->ok) continue;
        put_float(put_float(p + 4, c->min), c->max);
        paint(c->to, c->min, c->max, p + 12);
    }
    FILE *f = begin(path, tmp, sizeof tmp);
    if (!f) return;
    fwrite(b, 1, (size_t)(p - b), f);
    finish(f, tmp, path);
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
        for (int k = 0; k < n_cams; k++) {
            cam_t *c = &cams[k];
            int settling = c->connected && (c->halves[0] < SETTLE || c->halves[1] < SETTLE);
            fprintf(f, "%s{\"port\": %d, \"state\": \"%s\"", k ? ", " : "", c->port,
                    !c->connected ? "no camera" : settling ? "starting" : c->ok ? "ok" : "no image");
            if (c->ok) fprintf(f, ", \"min_c\": %.1f, \"max_c\": %.1f", c->min, c->max);
            fprintf(f, ", \"read_errors\": %llu}", (unsigned long long)c->read_errors);
        }
        fputc(']', f);
    }
    fprintf(f, "}\n");
    finish(f, tmp, path);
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
           "      --view FILE      replace FILE with the newest pictures, 4 times a second\n"
           "      --status FILE    once a second, write a small JSON status to FILE\n"
           "      --min-free-gb N  stop recording below this much free disk (default 2)\n"
           "      --probe          list the mux ports that have a camera, then exit\n"
           "Exit code: 0 clean; 2 wrong options; 3 images were dropped (disk too slow); 4 no camera.\n", me);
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
        case 's': seconds = atof(optarg); break;
        case 1: ports = optarg; break;
        case 2: format = optarg; break;
        case 3: view = optarg; break;
        case 4: status = optarg; break;
        case 5: min_free_gb = atof(optarg); break;
        case 6: probe = 1; break;
        case 'h': usage(argv[0]); return 0;
        default: return 2;
        }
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
    else if (!mux_answers())
        snprintf(error, sizeof error, "the thermal mux does not answer (address 0x%02X on " I2C_DEVICE "): check its cable and power", MUX_ADDR);
    else {
        MLX90640_I2CInit();
        int n = scan(found);
        if (probe) {
            for (int p = 0; p < 8; p++) printf("  port %d: %s\n", p, found[p] ? "camera" : "-");
            return n ? 0 : EXIT_NO_CAMERA;
        }
        for (int k = 0; k < n_cams; k++) {
            if (connect_cam(&cams[k]) == 0) connected++;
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
    if (out) {
        char path[1100];
        snprintf(path, sizeof path, "%s/frames.csv", out);
        if (mkdir_p(out) || !(W.csv = fopen(path, "w"))) {
            snprintf(error, sizeof error, "cannot write to %s: %s", out, strerror(errno));
            fprintf(stderr, "error: %s\n", error);
            write_status(status, "off", error, 0, NULL);
            return 1;
        }
        fprintf(W.csv, "idx,port,mono_ns,wall_ms,min_c,max_c,avg_c,sensor_c,file\n");
        W.dir = out;
        pthread_sigmask(SIG_BLOCK, &stop_signals, &before);     /* signals go to the main thread */
        pthread_create(&writer_thread, NULL, writer, NULL);
        pthread_sigmask(SIG_SETMASK, &before, NULL);
    }
    const char *mode = out ? "recording" : "live", *reason = "signal";
    const int64_t start_mono = now_ns(CLOCK_MONOTONIC), start_wall = now_ns(CLOCK_REALTIME);
    int64_t last_status = start_mono;
    uint32_t rounds = 0, rounds_then = 0;
    write_status(status, mode, NULL, 0, found);
    printf("mlxget_pi: %d of %d cameras, 4 images/s each, %s\n", connected, n_cams, out ? out : "live only");

    /* ---- one round = one (half) image from every camera, one after the other */
    while (!g_stop) {
        int64_t now = now_ns(CLOCK_MONOTONIC);
        if (seconds > 0 && now - start_mono >= (int64_t)(seconds * 1e9)) { reason = "time is up"; break; }

        int any = 0;
        pthread_sigmask(SIG_BLOCK, &stop_signals, &before);     /* as on the Jetson: a signal must not cut a transfer */
        for (int k = 0; k < n_cams; k++) {
            cam_t *c = &cams[k];
            if (!c->connected && now >= c->retry_at) {
                scan(found);
                if (connect_cam(c) == 0) fprintf(stderr, "mlxget_pi: thermal camera on port %d is back\n", c->port);
                else lose(c, "still not found");
            }
            read_cam(c);
            any |= c->ok;
        }
        pthread_sigmask(SIG_SETMASK, &before, NULL);
        /* one time stamp per round, after its last camera, as on the Jetson: its 0.4 s correction was measured so */
        const int64_t mono = now_ns(CLOCK_MONOTONIC), wall_ms = now_ns(CLOCK_REALTIME) / 1000000;
        for (int k = 0; k < n_cams; k++) {
            update(&cams[k]);
            if (out && cams[k].ok) save(&cams[k], mono, wall_ms);
        }
        if (view) write_view(view, mono, rounds);
        rounds++;

        if (mono - last_status >= 1000000000LL) {
            write_status(status, mode, NULL, (rounds - rounds_then) / ((mono - last_status) / 1e9), found);
            last_status = mono;
            rounds_then = rounds;
            struct statvfs fs;
            if (out && statvfs(out, &fs) == 0 && (double)fs.f_bavail * (double)fs.f_frsize < min_free_gb * 1e9) {
                reason = "disk almost full";
                break;
            }
            pthread_mutex_lock(&W.mu);
            int failed = W.error;
            pthread_mutex_unlock(&W.mu);
            if (failed) { reason = "write error"; break; }
        }
        if (!any) usleep(100000);       /* nobody answers: do not ask again at once */
    }

    /* ---- finish */
    if (out) {
        pthread_mutex_lock(&W.mu);
        W.done = 1;
        pthread_cond_signal(&W.cv);
        pthread_mutex_unlock(&W.mu);
        pthread_join(writer_thread, NULL);
        fclose(W.csv);
        const int64_t stop_mono = now_ns(CLOCK_MONOTONIC), stop_wall = now_ns(CLOCK_REALTIME);
        uint64_t odd = 0;
        for (int k = 0; k < n_cams; k++) odd += cams[k].implausible;
        char path[1100];
        snprintf(path, sizeof path, "%s/run.json", out);
        FILE *j = fopen(path, "w");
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
            fprintf(j, "  \"clock\": \"mono_ns = CLOCK_MONOTONIC (the clock of evtget and rgbget_pi) and wall_ms = Unix ms, both when "
                       "the round's last camera was read. The scene is about 0.4 s older (Jetson, 2026-11-19); sync.csv corrects that.\"\n}\n");
            fclose(j);
        }
        printf("mlxget_pi: %llu images saved, %llu dropped, %s\n", (unsigned long long)W.saved, (unsigned long long)W.dropped, reason);
    }
    write_status(status, "off", NULL, 0, NULL);
    return W.dropped ? EXIT_DROPPED : W.error ? 1 : 0;
}
