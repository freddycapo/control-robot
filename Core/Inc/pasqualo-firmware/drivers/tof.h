#ifndef TOF_H
#define TOF_H

#include "pasqualo-firmware/interfaces/i2c_bus.h"
#include "vl53l0x_platform.h"   /* VL53L0X_Dev_t (ST VL53L0X API) */
#include <stdbool.h>
#include <stdint.h>

/* Reported in *mm when the sensor sees nothing valid (out of range, weak signal) */
#define TOF_MM_NO_TARGET 8190

typedef struct {
    VL53L0X_Dev_t st;          /* ST API device */
    uint32_t (*millis)(void);
    uint32_t last_sample_ms;   /* millis() of the last sample, to detect a stuck sensor */
    VL53L0X_Error last_error;  /* last ST API error, for the debugger (0 = none) */
} tof_t;

/*
 * Full ST init of the sensor at `addr` (7-bit): data init, static init,
 * reference SPADs, reference calibration, continuous ranging mode.
 * Blocking, a few tens of ms.
 */
i2c_bus_status_t tof_init(tof_t *dev, const i2c_bus_t *bus, uint8_t addr,
                          uint32_t (*millis)(void), void (*delay_ms)(uint32_t));

/* Move the sensor to new_addr (7-bit). Lost at power-off. */
i2c_bus_status_t tof_set_address(tof_t *dev, uint8_t new_addr);

/* Start continuous (back-to-back) ranging. Call once, after tof_init / tof_set_address. */
i2c_bus_status_t tof_start_continuous(tof_t *dev);

/*
 * Non-blocking: if a new sample is ready, writes it to *mm (millimetres) and
 * sets *fresh = true; otherwise *fresh = false and *mm is left untouched.
 * *mm = TOF_MM_NO_TARGET when the measurement is not valid.
 * Returns I2C_BUS_TIMEOUT if no sample arrived for too long.
 */
i2c_bus_status_t tof_read_mm(tof_t *dev, uint16_t *mm, bool *fresh);

#endif
