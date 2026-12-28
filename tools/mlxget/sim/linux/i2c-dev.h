/* Only for mlxget_sim: see i2c.h. */
#ifndef SIM_LINUX_I2C_DEV_H
#define SIM_LINUX_I2C_DEV_H
#include "i2c.h"
#define I2C_RDWR 0x0707
struct i2c_rdwr_ioctl_data { struct i2c_msg *msgs; uint32_t nmsgs; };
#endif
