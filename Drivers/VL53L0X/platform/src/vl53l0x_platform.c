/*
 * VL53L0X API platform layer: register access over i2c_bus_t.
 * The sensor's multi-byte registers are big-endian (high byte first).
 */
#include "vl53l0x_platform.h"

static VL53L0X_Error from_bus(i2c_bus_status_t st)
{
    return st == I2C_BUS_OK ? VL53L0X_ERROR_NONE : VL53L0X_ERROR_CONTROL_INTERFACE;
}

/* Only one context (the main loop) talks to the sensors: nothing to lock */
VL53L0X_Error VL53L0X_LockSequenceAccess(VL53L0X_DEV Dev)
{
    (void)Dev;
    return VL53L0X_ERROR_NONE;
}

VL53L0X_Error VL53L0X_UnlockSequenceAccess(VL53L0X_DEV Dev)
{
    (void)Dev;
    return VL53L0X_ERROR_NONE;
}

VL53L0X_Error VL53L0X_WriteMulti(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count)
{
    return from_bus(i2c_bus_write(Dev->bus, Dev->I2cDevAddr, index, pdata, count));
}

VL53L0X_Error VL53L0X_ReadMulti(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count)
{
    return from_bus(i2c_bus_read(Dev->bus, Dev->I2cDevAddr, index, pdata, count));
}

VL53L0X_Error VL53L0X_WrByte(VL53L0X_DEV Dev, uint8_t index, uint8_t data)
{
    return VL53L0X_WriteMulti(Dev, index, &data, 1);
}

VL53L0X_Error VL53L0X_WrWord(VL53L0X_DEV Dev, uint8_t index, uint16_t data)
{
    uint8_t buf[2] = { (uint8_t)(data >> 8), (uint8_t)data };
    return VL53L0X_WriteMulti(Dev, index, buf, sizeof buf);
}

VL53L0X_Error VL53L0X_WrDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t data)
{
    uint8_t buf[4] = {
        (uint8_t)(data >> 24), (uint8_t)(data >> 16),
        (uint8_t)(data >> 8),  (uint8_t)data,
    };
    return VL53L0X_WriteMulti(Dev, index, buf, sizeof buf);
}

VL53L0X_Error VL53L0X_RdByte(VL53L0X_DEV Dev, uint8_t index, uint8_t *data)
{
    return VL53L0X_ReadMulti(Dev, index, data, 1);
}

VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV Dev, uint8_t index, uint16_t *data)
{
    uint8_t buf[2] = { 0, 0 };
    const VL53L0X_Error st = VL53L0X_ReadMulti(Dev, index, buf, sizeof buf);
    *data = (uint16_t)((buf[0] << 8) | buf[1]);
    return st;
}

VL53L0X_Error VL53L0X_RdDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t *data)
{
    uint8_t buf[4] = { 0, 0, 0, 0 };
    const VL53L0X_Error st = VL53L0X_ReadMulti(Dev, index, buf, sizeof buf);
    *data = ((uint32_t)buf[0] << 24) | ((uint32_t)buf[1] << 16) |
            ((uint32_t)buf[2] << 8)  |  (uint32_t)buf[3];
    return st;
}

VL53L0X_Error VL53L0X_UpdateByte(VL53L0X_DEV Dev, uint8_t index, uint8_t AndData, uint8_t OrData)
{
    uint8_t v = 0;
    const VL53L0X_Error st = VL53L0X_RdByte(Dev, index, &v);
    if (st != VL53L0X_ERROR_NONE) {
        return st;
    }
    return VL53L0X_WrByte(Dev, index, (uint8_t)((v & AndData) | OrData));
}

VL53L0X_Error VL53L0X_PollingDelay(VL53L0X_DEV Dev)
{
    Dev->delay_ms(1);
    return VL53L0X_ERROR_NONE;
}
