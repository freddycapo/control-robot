// Core/Src/pasqualo-firmware/drivers/imu.c
#include "pasqualo-firmware/drivers/imu.h"

/* ---- MPU6050 registers (datasheet "Register Map") ---- */
#define REG_PWR_MGMT_1    0x6B
#define REG_ACCEL_XOUT_H  0x3B   /* 14 bytes in a row: accel(6) temp(2) gyro(6) */
#define REG_WHO_AM_I      0x75
#define WHO_AM_I_VALUE    0x68   /* always 0x68, even when AD0=1 */

#define PWR_MGMT_1_CLK_PLL_GX 0x01  /* SLEEP=0, clock = PLL on gyro X (more stable than internal 8 MHz) */

#define SAMPLE_LEN 14

/* Helper: the MPU6050 is big-endian */
static int16_t be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

i2c_bus_status_t imu_init(imu_t *dev, const i2c_bus_t *bus, uint8_t addr)
{
    dev->bus = bus;
    dev->addr = addr;

    uint8_t who = 0;
    i2c_bus_status_t st = i2c_bus_read(dev->bus, dev->addr, REG_WHO_AM_I, &who, 1);
    if (st != I2C_BUS_OK) {
        return st;
    }
    if (who != WHO_AM_I_VALUE) {
        return I2C_BUS_ERR;
    }

    const uint8_t pwr = PWR_MGMT_1_CLK_PLL_GX;
    return i2c_bus_write(dev->bus, dev->addr, REG_PWR_MGMT_1, &pwr, 1);
}

i2c_bus_status_t imu_read(const imu_t *dev, imu_sample_t *out)
{
    uint8_t raw[SAMPLE_LEN];

    i2c_bus_status_t st = i2c_bus_read(dev->bus, dev->addr, REG_ACCEL_XOUT_H, raw, SAMPLE_LEN);
    if (st != I2C_BUS_OK) {
        return st;
    }

    out->ax   = be16(&raw[0]);
    out->ay   = be16(&raw[2]);
    out->az   = be16(&raw[4]);
    out->temp = be16(&raw[6]);
    out->gx   = be16(&raw[8]);
    out->gy   = be16(&raw[10]);
    out->gz   = be16(&raw[12]);

    return I2C_BUS_OK;
}
