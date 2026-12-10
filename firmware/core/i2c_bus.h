#ifndef FW_I2C_BUS_H
#define FW_I2C_BUS_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void i2cb_init(unsigned sda, unsigned scl, unsigned hz);
bool i2cb_write(uint8_t addr, uint8_t reg, uint8_t val);
bool i2cb_read(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n);
void i2cb_recover(void);   /* 9 SCL pulses + STOP, then re-init */

#endif
