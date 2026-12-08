#ifndef TOF_H
#define TOF_H

#include "pasqualo-firmware/interfaces/i2c_bus.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    const i2c_bus_t *bus;
    uint8_t addr;
    uint32_t (*millis)(void);
    uint8_t stop_variable;   /* read in data init, written back before every range start */
    uint32_t last_sample_ms; /* millis() of the last sample, to detect a stuck sensor */
} tof_t;


i2c_bus_status_t tof_init(tof_t *dev, const i2c_bus_t *bus, uint8_t addr, uint32_t (*millis)(void));

i2c_bus_status_t tof_set_address(tof_t *dev, uint8_t new_addr);

/* Start continuous (back-to-back) ranging. Call once, after tof_init / tof_set_address. */
i2c_bus_status_t tof_start_continuous(tof_t *dev);

/*
 * Non-blocking: if a new sample is ready, writes it to *mm (millimetres) and
 * sets *fresh = true; otherwise *fresh = false and *mm is left untouched.
 * Returns I2C_BUS_TIMEOUT if no sample arrived for too long.
 * 8190/8191 mm = nothing in range.
 */
i2c_bus_status_t tof_read_mm(tof_t *dev, uint16_t *mm, bool *fresh);


#endif
