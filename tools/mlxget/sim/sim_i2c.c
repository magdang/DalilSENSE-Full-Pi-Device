/* A simulated I2C bus with a TCA9548A mux and MLX90640 cameras, for tests without hardware (mlxget_sim).
 *
 * It answers the same messages the real parts get from the Jetson's driver: mux select at 0x70, then register reads and
 * writes at 0x33. Each camera has calibration data in the sensor's own layout (values after the worked example in
 * Melexis' data sheet) and delivers half an image (a chess pattern) per period, raw numbers that the Melexis code turns
 * back into the scene's temperatures. As on the real cameras (Jetson recordings of 2026-11-19), the first new reading
 * of each half after the refresh rate is written is far off.
 *
 * Settings (environment):
 *   SIM_PORTS=2,5,4      mux ports with a camera
 *   SIM_NO_BUS=1         no /dev/i2c-1          SIM_NO_MUX=1   nothing answers at 0x70
 *   SIM_LOST=5:3-6       the camera on port 5 does not answer from second 3 to 6 (after the start)
 *   SIM_STUCK=4:2-9      the camera on port 4 answers but finishes no image in that time
 *   SIM_NAN=5:3-4        the camera on port 5 delivers raw numbers that make no sense in that time
 *   SIM_LOCK_BUSY=1      another process holds the bus lock
 *   SIM_STILL=1          nothing moves (the scene of sim_scene at t = 0)
 */
#define SIM_I2C_C
#include "sim_redirect.h"

#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "MLX90640_API.h"
#include "linux/i2c-dev.h"

#define FD 1000
#define BUS_HZ 400000.0

typedef struct {
    int fitted, ready, sub, bad[2], started;
    double next;
    uint16_t ee[832], ram[832], ctrl;
    paramsMLX90640 params;
} sim_cam_t;

static sim_cam_t C[8];
static uint8_t mux_reg;
static int set_up, locked;
static double t0;

static double now_s(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec / 1e9;
}

/* "5:3-6" in the environment variable `name`: is that so for this port now? -1 means all ports. */
static int during(const char *name, int port) {
    const char *s = getenv(name);
    int p;
    double a, b, t = now_s() - t0;
    return s && sscanf(s, "%d:%lf-%lf", &p, &a, &b) == 3 && (p == port || p == -1) && t >= a && t < b;
}

/* The temperature a camera sees at column x, row y: a room at 20 + port degrees and a warm 8 x 6 patch of 34 degrees. */
static double sim_scene(int port, int x, int y, double t) {
    int px = getenv("SIM_STILL") ? 4 + port : (int)(12 + 11 * sin(t * 1.2 + port)), py = 9;
    return x >= px && x < px + 8 && y >= py && y < py + 6 ? 34.0 : 20.0 + port;
}

static void make_eeprom(uint16_t *ee, int port) {
    static const uint16_t head[48] = {   /* 0x2410 .. 0x243F */
        0x4210, 0xFFBB, 0x0202, 0xF202, 0xF2F2, 0xE2E2, 0xD1E1, 0xB1D1, 0xF10F, 0xF00F, 0xE0EF, 0xE0EF, 0xE1E1, 0xF1F1, 0xF2F1, 0x0F10,
        0x79A6, 0x2F44, 0xFFEE, 0x2210, 0x3333, 0x2233, 0x0112, 0xEEFF, 0xFFEE, 0x1100, 0x2210, 0x3333, 0x2233, 0x0112, 0xFF00, 0xEEFF,
        0x18EF, 0x2FF1, 0x5952, 0x9D68, 0x5454, 0x0994, 0x6956, 0x5354, 0x2363, 0xE446, 0xFBB5, 0x044B, 0xF020, 0x9797, 0x9797, 0x2889};
    memset(ee, 0, 832 * sizeof *ee);
    memcpy(ee + 16, head, sizeof head);
    for (int i = 0; i < 768; i++)   /* offset, sensitivity and kta differ a little from pixel to pixel; bit 0 = outlier, stays 0 */
        ee[64 + i] = (uint16_t)((((i * 7 + port) % 9) << 10) | (((i * 5 + port) % 23) << 4) | ((i % 3) << 1));
    ee[64] |= 0x0010;               /* an all-zero pixel would mean "broken" */
}

/* Fill one half of the camera's memory with the raw numbers for the scene, found by trying: the Melexis code is asked
 * what each raw number means until it says the wanted temperature. */
static void expose(sim_cam_t *c, int port, int sub, double t, int bad) {
    static uint16_t f[834];
    static float to[768];
    int lo[768], hi[768], nonsense = during("SIM_NAN", port);
    memcpy(f, c->ram, sizeof c->ram);
    f[768] = 0x4BF2; f[776] = 0xFFCA; f[778] = 0x1881; f[800] = 0x06AF; f[808] = 0xFFC8; f[810] = 0xCCC5;
    f[832] = c->ctrl;
    f[833] = (uint16_t)sub;
    float tr = MLX90640_GetTa(f, &c->params) - 8.0f;
    for (int i = 0; i < 768; i++) { lo[i] = -3000; hi[i] = 12000; }
    for (int step = 0; step < 15; step++) {
        for (int i = 0; i < 768; i++) f[i] = (uint16_t)(int16_t)((lo[i] + hi[i]) / 2);
        MLX90640_CalculateTo(f, &c->params, 0.95f, tr, to);
        for (int i = 0; i < 768; i++) {
            if ((i / 32 + i) % 2 != sub) continue;
            double want = sim_scene(port, i % 32, i / 32, t) + (bad ? 130.0 : 0.0);
            if (to[i] >= want) hi[i] = (lo[i] + hi[i]) / 2; else lo[i] = (lo[i] + hi[i]) / 2;   /* not-a-number counts as too cold */
        }
    }
    for (int i = 0; i < 768; i++)
        if ((i / 32 + i) % 2 == sub) c->ram[i] = nonsense ? 0x9000 : (uint16_t)(int16_t)hi[i];
    memcpy(c->ram + 768, f + 768, 64 * sizeof *f);
}

static void start(void) {
    if (set_up) return;
    set_up = 1;
    t0 = now_s();
    const char *ports = getenv("SIM_PORTS");
    for (const char *p = ports ? ports : "2,5,4"; *p; p++) {
        if (*p < '0' || *p > '7') continue;
        sim_cam_t *c = &C[*p - '0'];
        c->fitted = 1;
        c->ctrl = 0x1901;             /* the sensor's own start value: 2 Hz, chess pattern */
        make_eeprom(c->ee, *p - '0');
        if (MLX90640_ExtractParameters(c->ee, &c->params)) { fprintf(stderr, "sim: calibration data not accepted\n"); exit(99); }
    }
}

/* Let the camera's time pass: a new half image when its period is over. */
static void run_camera(sim_cam_t *c, int port) {
    double t = now_s(), period = 2.0 / (1 << ((c->ctrl >> 7) & 7));
    if (!c->started) { c->started = 1; c->next = t + period * (0.2 + 0.1 * port); }
    if (t < c->next || during("SIM_STUCK", port)) return;
    c->sub ^= 1;
    expose(c, port, c->sub, t - t0, c->bad[c->sub]);
    c->bad[c->sub] = 0;
    c->ready = 1;
    while (c->next <= t) c->next += period;
}

static uint16_t read_reg(sim_cam_t *c, int port, unsigned a) {
    if (a == 0x8000) { run_camera(c, port); return (uint16_t)(0x0030 | (c->ready << 3) | c->sub); }
    if (a == 0x800D) return c->ctrl;
    if (a >= 0x2400 && a < 0x2740) return c->ee[a - 0x2400];
    if (a >= 0x0400 && a < 0x0740) return c->ram[a - 0x0400];
    return 0;
}

static void write_reg(sim_cam_t *c, unsigned a, uint16_t v) {
    if (a == 0x8000 && !(v & 8)) c->ready = 0;
    if (a == 0x800D) { c->ctrl = v; c->bad[0] = c->bad[1] = 1; }
}

int sim_access(const char *path, int mode) {
    if (strcmp(path, "/dev/i2c-1")) return access(path, mode);
    if (getenv("SIM_NO_BUS")) { errno = ENOENT; return -1; }
    return 0;
}
int sim_open(const char *path, int flags) {
    if (strcmp(path, "/dev/i2c-1")) return open(path, flags);
    start();
    return sim_access(path, 0) ? -1 : FD;
}
int sim_close(int fd) {
    if (fd != FD) return close(fd);
    locked = 0;
    return 0;
}
int sim_flock(int fd, int op) {
    if (fd != FD) return flock(fd, op);
    if (op != LOCK_UN && getenv("SIM_LOCK_BUSY")) { errno = EWOULDBLOCK; return -1; }
    locked = op != LOCK_UN;
    return 0;
}

int sim_ioctl(int fd, unsigned long req, void *arg) {
    struct i2c_rdwr_ioctl_data *d = arg;
    unsigned reg = 0, bytes = 0;
    if (fd != FD || req != I2C_RDWR || !locked) { errno = EINVAL; return -1; }
    for (uint32_t k = 0; k < d->nmsgs; k++) {
        struct i2c_msg *m = &d->msgs[k];
        bytes += m->len + 1u;
        if (m->addr == 0x70 && !getenv("SIM_NO_MUX")) {
            if (!(m->flags & I2C_M_RD) && m->len) mux_reg = m->buf[0];
            continue;
        }
        int port = -1;
        for (int p = 0; p < 8 && m->addr == 0x33; p++)
            if ((mux_reg >> p & 1) && C[p].fitted && !during("SIM_LOST", p)) port = p;
        if (port < 0) { errno = EIO; return -1; }      /* nobody answers */
        if (!(m->flags & I2C_M_RD)) {
            reg = (unsigned)m->buf[0] << 8 | m->buf[1];
            if (m->len == 4) write_reg(&C[port], reg, (uint16_t)(m->buf[2] << 8 | m->buf[3]));
        } else {
            for (int i = 0; i < m->len / 2; i++) {
                uint16_t v = read_reg(&C[port], port, reg + (unsigned)i);
                m->buf[2 * i] = (uint8_t)(v >> 8);
                m->buf[2 * i + 1] = (uint8_t)v;
            }
        }
    }
    usleep((useconds_t)(bytes * 9 / BUS_HZ * 1e6));     /* the time the bytes take on the wire */
    return (int)d->nmsgs;
}
