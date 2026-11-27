#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stdint.h>
#include <stddef.h>

enum i2c_bus_status_t{
    I2C_BUS_OK = 0,
    I2C_BUS_ERR,
    I2C_BUS_TIMEOUT,
};


struct i2c_bus_t{
    void *ctx;
    i2c_bus_status_t (*mem_read)(void *ctx, uint8_t addr, uint8_t reg,
                                 uint8_t *buf, size_t len);
    i2c_bus_status_t (*mem_write)(void *ctx, uint8_t addr, uint8_t reg,
                                  const uint8_t *buf, size_t len);
};




/* Helper per non scrivere bus->mem_read(bus->ctx, ...) nei driver. */
static inline i2c_bus_status_t i2c_bus_read(const i2c_bus_t *bus, uint8_t addr,
                                            uint8_t reg, uint8_t *buf, size_t len)
{
    return bus->mem_read(bus->ctx, addr, reg, buf, len);
}

static inline i2c_bus_status_t i2c_bus_write(const i2c_bus_t *bus, uint8_t addr,
                                             uint8_t reg, const uint8_t *buf, size_t len)
{
    return bus->mem_write(bus->ctx, addr, reg, buf, len);
}

#endif /* I2C_BUS_H */
