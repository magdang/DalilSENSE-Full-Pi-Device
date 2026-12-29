/**
 * MLX90640 I2C Driver for Jetson Nano
 * Uses TCA9548A/PCA9548A I2C mux; cameras on mux ports 1 and 2.
 */

#include <stdio.h>
#include <stdint.h>
#include <fcntl.h>
#include <unistd.h>
#include <string.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <sys/file.h>
#include <time.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include "MLX90640_I2C_Driver.h"

#define I2C_DEVICE "/dev/i2c-1"
#define MUX_ADDR   0x70

static int i2c_fd = -1;
static uint8_t current_mux_port = 0; /* caller sets the real port via MLX90640_I2CSetPort */
static int64_t deadline_ns;
static int try_frame;

void MLX90640_I2CSetDeadline(int64_t ns) { deadline_ns = ns; }

static int64_t monotonic_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000 + ts.tv_nsec;
}

/* A transfer already in the kernel is still subject to the adapter's timeout. */
static int transfer(struct i2c_rdwr_ioctl_data *d)
{
    if (deadline_ns && monotonic_ns() >= deadline_ns) {
        errno = ETIMEDOUT;
        return -1;
    }
    int rc = ioctl(i2c_fd, I2C_RDWR, d);
    if (rc < 0) return -1;
    if ((uint32_t)rc != d->nmsgs) {
        errno = EIO;
        return -1;
    }
    if (deadline_ns && monotonic_ns() >= deadline_ns) {
        errno = ETIMEDOUT;
        return -1;
    }
    return 0;
}

/* Select mux port so subsequent I2C traffic goes to that bus. */
static int mux_select(uint8_t port)
{
    uint8_t port_val;
    struct i2c_msg msg;
    struct i2c_rdwr_ioctl_data msgset;

    if (i2c_fd < 0) return -1;
    if (port > 7) return -1;

    port_val = (uint8_t)(1 << port);
    msg.addr = MUX_ADDR;
    msg.flags = 0;
    msg.len = 1;
    msg.buf = &port_val;

    msgset.msgs = &msg;
    msgset.nmsgs = 1;

    if (transfer(&msgset) != 0) {
        fprintf(stderr, "error: mux select port %d failed - %s\n", port, strerror(errno));
        return -1;
    }
    return 0;
}

/* Advisory bus lock. The IMU process (9dof) may share this same TCA9548A,
 * so the [mux_select + transfer] sequence must be atomic against it. Both
 * programs flock() the same /dev/i2c-1 fd. flock is not recursive, so only
 * the public entry points lock; internal helpers run already-locked. */
static int mux_lock(void)
{
    int64_t until = monotonic_ns() + 200000000;
    if (deadline_ns && deadline_ns < until) until = deadline_ns;
    while (i2c_fd >= 0 && monotonic_ns() < until) {
        if (flock(i2c_fd, LOCK_EX | LOCK_NB) == 0) return 0;
        if (errno != EWOULDBLOCK && errno != EINTR) return -1;
        usleep(2000);
    }
    errno = i2c_fd < 0 ? EBADF : ETIMEDOUT;
    return -1;
}

static int mux_unlock(int result)
{
    int error = errno, rc;
    do { rc = flock(i2c_fd, LOCK_UN); } while (rc < 0 && errno == EINTR);
    if (rc < 0) {
        error = errno;
        close(i2c_fd);
        i2c_fd = -1;
        errno = error;
        return -1;
    }
    errno = error;
    return result;
}

void MLX90640_I2CSetPort(uint8_t port)
{
    if (port <= 7)
        current_mux_port = port;
}

int MLX90640_I2CInit(void)
{
    if (i2c_fd >= 0) close(i2c_fd);

    i2c_fd = open(I2C_DEVICE, O_RDWR);
    if (i2c_fd < 0) {
        fprintf(stderr, "error: could not open %s - %s\n", I2C_DEVICE, strerror(errno));
        return -1;
    }

    current_mux_port = 0;
    /* The first transaction selects its port with the bus lock held. */
    printf("i2c initialized on %s (mux at 0x%02X)\n", I2C_DEVICE, MUX_ADDR);
    return 0;
}

int MLX90640_I2CProbeMux(void)
{
    if (mux_lock() != 0) return -1;
    uint8_t none = 0;
    struct i2c_msg msg = {.addr = MUX_ADDR, .len = 1, .buf = &none};
    struct i2c_rdwr_ioctl_data d = {.msgs = &msg, .nmsgs = 1};
    return mux_unlock(transfer(&d) == 0);
}

void MLX90640_I2CFreqSet(int freq)
{
    // On Jetson Nano, frequency is managed by the kernel.
    // To set to 400kHz, run: sudo sh -c 'echo 400000 > /sys/class/i2c-adapter/i2c-1/bus_clk_rate'
    printf("i2c frequency setting to %d hz requested (set via sysfs on jetson)\n", freq);
}

static int i2c_read_unlocked(uint8_t slaveAddr, uint16_t startAddress, uint16_t nMemAddressRead, uint16_t *data)
{
    if (mux_select(current_mux_port) != 0) return -1;

    uint8_t addr_buf[2];
    addr_buf[0] = startAddress >> 8;
    addr_buf[1] = startAddress & 0xFF;

    // Buffer to hold raw bytes (2 bytes per 16-bit word)
    uint8_t rx_buf[nMemAddressRead * 2];

    struct i2c_msg msgs[2];
    struct i2c_rdwr_ioctl_data msgset;

    // Message 1: Write the register address
    msgs[0].addr = slaveAddr;
    msgs[0].flags = 0; // Write
    msgs[0].len = 2;
    msgs[0].buf = addr_buf;

    // Message 2: Read data with REPEATED START
    msgs[1].addr = slaveAddr;
    msgs[1].flags = I2C_M_RD; // Read
    msgs[1].len = nMemAddressRead * 2;
    msgs[1].buf = rx_buf;

    msgset.msgs = msgs;
    msgset.nmsgs = 2;

    if (transfer(&msgset) != 0) {
        return -1; // NACK or communication failure
    }

    // Convert Big-Endian from sensor to Little-Endian for Jetson Nano
    for (int i = 0; i < nMemAddressRead; i++) {
        data[i] = (uint16_t)((rx_buf[i * 2] << 8) | rx_buf[i * 2 + 1]);
    }

    return 0;
}

int MLX90640_I2CRead(uint8_t slaveAddr, uint16_t startAddress, uint16_t nMemAddressRead, uint16_t *data)
{
    if (mux_lock() != 0) return -1;
    int rc = i2c_read_unlocked(slaveAddr, startAddress, nMemAddressRead, data);
    if (mux_unlock(rc) != 0) return -1;
    /* The vendor frame reader propagates this result instead of looping for data. */
    if (try_frame && startAddress == MLX90640_STATUS_REG && nMemAddressRead == 1 &&
        !MLX90640_GET_DATA_READY(data[0]))
        return MLX90640_FRAME_NOT_READY;
    return 0;
}

int MLX90640_I2CTryFrame(uint8_t slaveAddr, uint16_t *frame, int64_t deadline)
{
    MLX90640_I2CSetDeadline(deadline);
    try_frame = 1;
    int result = MLX90640_GetFrameData(slaveAddr, frame);
    try_frame = 0;
    MLX90640_I2CSetDeadline(0);
    return result;
}

int MLX90640_I2CWrite(uint8_t slaveAddr, uint16_t writeAddress, uint16_t data)
{
    if (mux_lock() != 0) return -1;
    int rc = 0;
    if (mux_select(current_mux_port) != 0) return mux_unlock(-1);

    uint8_t tx_buf[4];
    uint16_t dataCheck;

    tx_buf[0] = writeAddress >> 8;
    tx_buf[1] = writeAddress & 0xFF;
    tx_buf[2] = data >> 8;
    tx_buf[3] = data & 0xFF;

    struct i2c_msg msg;
    struct i2c_rdwr_ioctl_data msgset;

    msg.addr = slaveAddr;
    msg.flags = 0; // Write
    msg.len = 4;
    msg.buf = tx_buf;

    msgset.msgs = &msg;
    msgset.nmsgs = 1;

    // Perform Write
    if (transfer(&msgset) != 0) {
        return mux_unlock(-1);
    }

    // Per specs 2.1.4: Read back and verify (unlocked: we already hold the lock)
    if (i2c_read_unlocked(slaveAddr, writeAddress, 1, &dataCheck) != 0) {
        return mux_unlock(-1);
    }

    if (dataCheck != data) {
        rc = -2; // Data mismatch
    }

    return mux_unlock(rc);
}

int MLX90640_I2CGeneralReset(void)
{
    if (mux_lock() != 0) return -1;
    if (mux_select(current_mux_port) != 0) return mux_unlock(-1);

    uint8_t reset_cmd = 0x06;
    struct i2c_msg msg;
    struct i2c_rdwr_ioctl_data msgset;

    msg.addr = 0x00; // General call address
    msg.flags = 0;
    msg.len = 1;
    msg.buf = &reset_cmd;

    msgset.msgs = &msg;
    msgset.nmsgs = 1;

    if (transfer(&msgset) != 0) {
        return mux_unlock(-1);
    }

    if (mux_unlock(0) != 0) return -1;
    usleep(50000); // 50ms delay for sensor reboot
    return 0;
}
