#include "i2c_bus.h"

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"

#define BUS i2c1
#define TIMEOUT_US 3000

static unsigned sda_pin, scl_pin, bus_hz;

void i2cb_init(unsigned sda, unsigned scl, unsigned hz) {
    sda_pin = sda;
    scl_pin = scl;
    bus_hz = hz;
    i2c_init(BUS, hz);
    gpio_set_function(sda, GPIO_FUNC_I2C);
    gpio_set_function(scl, GPIO_FUNC_I2C);
}

bool i2cb_write(uint8_t addr, uint8_t reg, uint8_t val) {
    uint8_t b[2] = {reg, val};
    return i2c_write_timeout_us(BUS, addr, b, 2, false, TIMEOUT_US) == 2;
}

bool i2cb_read(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n) {
    if (i2c_write_timeout_us(BUS, addr, &reg, 1, true, TIMEOUT_US) != 1) return false;
    return i2c_read_timeout_us(BUS, addr, buf, n, false, TIMEOUT_US + (unsigned)n * 30) == (int)n;
}

void i2cb_recover(void) {
    i2c_deinit(BUS);
    gpio_init(scl_pin);
    gpio_init(sda_pin);
    gpio_set_dir(sda_pin, GPIO_IN);
    gpio_pull_up(sda_pin);
    gpio_set_dir(scl_pin, GPIO_OUT);
    for (int i = 0; i < 9; i++) {
        gpio_put(scl_pin, 0);
        busy_wait_us(5);
        gpio_put(scl_pin, 1);
        busy_wait_us(5);
    }
    gpio_set_dir(sda_pin, GPIO_OUT);   /* STOP: SDA low -> high while SCL high */
    gpio_put(sda_pin, 0);
    busy_wait_us(5);
    gpio_put(sda_pin, 1);
    busy_wait_us(5);
    i2cb_init(sda_pin, scl_pin, bus_hz);
}
