/* Only for mlxget_sim: the few names of the Linux header that the Jetson's driver uses. */
#ifndef SIM_LINUX_I2C_H
#define SIM_LINUX_I2C_H
#include <stdint.h>
#define I2C_M_RD 0x0001
struct i2c_msg { uint16_t addr, flags, len; uint8_t *buf; };
#endif
