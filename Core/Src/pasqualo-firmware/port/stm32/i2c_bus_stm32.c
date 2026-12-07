#include "pasqualo-firmware/port/stm32/i2c_bus_stm32.h"

/* 14 bytes at 400 kHz take ~0.4 ms: 5 ms is plenty without stalling the 200 Hz loop */
#define I2C_TIMEOUT_MS 5

static i2c_bus_status_t from_hal(HAL_StatusTypeDef st)
{
    switch (st) {
    case HAL_OK:      return I2C_BUS_OK;
    case HAL_TIMEOUT: return I2C_BUS_TIMEOUT;
    default:          return I2C_BUS_ERR;   /* HAL_ERROR, HAL_BUSY */
    }
}

static i2c_bus_status_t stm32_mem_read(void *ctx, uint8_t addr, uint8_t reg,
                                       uint8_t *buf, size_t len)
{
    I2C_HandleTypeDef *hi2c = ctx;
    if (len > UINT16_MAX) {
        return I2C_BUS_ERR;
    }
    return from_hal(HAL_I2C_Mem_Read(hi2c, (uint16_t)(addr << 1), reg,
                                     I2C_MEMADD_SIZE_8BIT, buf, (uint16_t)len,
                                     I2C_TIMEOUT_MS));
}

static i2c_bus_status_t stm32_mem_write(void *ctx, uint8_t addr, uint8_t reg,
                                        const uint8_t *buf, size_t len)
{
    I2C_HandleTypeDef *hi2c = ctx;
    if (len > UINT16_MAX) {
        return I2C_BUS_ERR;
    }
    /* HAL is not const-correct: it does not write into buf */
    return from_hal(HAL_I2C_Mem_Write(hi2c, (uint16_t)(addr << 1), reg,
                                      I2C_MEMADD_SIZE_8BIT, (uint8_t *)buf,
                                      (uint16_t)len, I2C_TIMEOUT_MS));
}

i2c_bus_t i2c_bus_stm32_make(I2C_HandleTypeDef *hi2c)
{
    return (i2c_bus_t){
        .ctx       = hi2c,
        .mem_read  = stm32_mem_read,
        .mem_write = stm32_mem_write,
    };
}
