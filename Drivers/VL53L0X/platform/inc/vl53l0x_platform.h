/*
 * VL53L0X API platform layer for Pasqualo.
 * The ST API calls these functions for every register access; here they go
 * through the generic i2c_bus_t, so this layer does not depend on the HAL.
 */
#ifndef _VL53L0X_PLATFORM_H_
#define _VL53L0X_PLATFORM_H_

#include "vl53l0x_def.h"
#include "vl53l0x_platform_log.h"
#include "pasqualo-firmware/interfaces/i2c_bus.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    VL53L0X_DevData_t Data;      /* API state of this sensor: the API owns it */

    /* Platform fields */
    const i2c_bus_t *bus;        /* bus the sensor is on */
    uint8_t I2cDevAddr;          /* 7-bit address (0x29 at power-up) */
    void (*delay_ms)(uint32_t);  /* used by VL53L0X_PollingDelay */
} VL53L0X_Dev_t;

typedef VL53L0X_Dev_t *VL53L0X_DEV;

/* Access to the API state, as the API expects them */
#define PALDevDataGet(Dev, field) (Dev->Data.field)
#define PALDevDataSet(Dev, field, data) (Dev->Data.field) = (data)

VL53L0X_Error VL53L0X_LockSequenceAccess(VL53L0X_DEV Dev);
VL53L0X_Error VL53L0X_UnlockSequenceAccess(VL53L0X_DEV Dev);

VL53L0X_Error VL53L0X_WriteMulti(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count);
VL53L0X_Error VL53L0X_ReadMulti(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count);

VL53L0X_Error VL53L0X_WrByte(VL53L0X_DEV Dev, uint8_t index, uint8_t data);
VL53L0X_Error VL53L0X_WrWord(VL53L0X_DEV Dev, uint8_t index, uint16_t data);
VL53L0X_Error VL53L0X_WrDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t data);
VL53L0X_Error VL53L0X_RdByte(VL53L0X_DEV Dev, uint8_t index, uint8_t *data);
VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV Dev, uint8_t index, uint16_t *data);
VL53L0X_Error VL53L0X_RdDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t *data);

/* Read-modify-write: reg = (reg & AndData) | OrData */
VL53L0X_Error VL53L0X_UpdateByte(VL53L0X_DEV Dev, uint8_t index, uint8_t AndData, uint8_t OrData);

/* Wait between two polls of a status register (1 ms) */
VL53L0X_Error VL53L0X_PollingDelay(VL53L0X_DEV Dev);

#ifdef __cplusplus
}
#endif

#endif /* _VL53L0X_PLATFORM_H_ */
