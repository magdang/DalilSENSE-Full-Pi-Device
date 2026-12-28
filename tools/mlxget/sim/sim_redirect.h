/* Only for mlxget_sim: included before every source, so that the Jetson's unchanged driver (and mlxget_pi.c) talks to
 * the simulated bus in sim_i2c.c instead of /dev/i2c-1. The system headers come first and stay as they are. */
#ifndef SIM_REDIRECT_H
#define SIM_REDIRECT_H
#include <fcntl.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <unistd.h>
int sim_open(const char *path, int flags);
int sim_close(int fd);
int sim_access(const char *path, int mode);
int sim_flock(int fd, int op);
int sim_ioctl(int fd, unsigned long req, void *arg);
#ifndef SIM_I2C_C
#define open(path, flags) sim_open(path, flags)
#define close(fd) sim_close(fd)
#define access(path, mode) sim_access(path, mode)
#define flock(fd, op) sim_flock(fd, op)
#define ioctl(fd, req, arg) sim_ioctl(fd, req, arg)
#endif
#endif
