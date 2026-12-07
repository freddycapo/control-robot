#ifndef I2C_BUS_STM32_H
#define I2C_BUS_STM32_H

#include "stm32f4xx_hal.h"
#include "pasqualo-firmware/interfaces/i2c_bus.h"

/*
 * Builds a generic i2c_bus_t on top of a HAL I2C handle (blocking/polling).
 * The handle must stay alive as long as the bus is used (e.g. &hi2c1).
 */
i2c_bus_t i2c_bus_stm32_make(I2C_HandleTypeDef *hi2c);

#endif /* I2C_BUS_STM32_H */
