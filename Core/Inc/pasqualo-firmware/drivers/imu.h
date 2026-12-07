#ifndef IMU_H
#define IMU_H

#include "pasqualo-firmware/interfaces/i2c_bus.h"

typedef struct {
    const i2c_bus_t *bus;
    uint8_t addr;            
} imu_t;

typedef struct {
    int16_t ax, ay, az;
    int16_t temp; 
    int16_t gx, gy, gz;
} imu_sample_t;

i2c_bus_status_t imu_init(imu_t *dev, const i2c_bus_t *bus, uint8_t addr);
i2c_bus_status_t imu_read(const imu_t *dev, imu_sample_t *out);

#endif
