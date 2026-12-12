/*
 * VL53L0X driver on top of the ST VL53L0X API (Drivers/VL53L0X).
 * Sequence from ST UM2039 and the API's continuous ranging example.
 */
#include "pasqualo-firmware/drivers/tof.h"
#include "vl53l0x_api.h"

#define WHO_AM_I_TOF 0xEE

/* With the default ~33 ms timing budget a sample is ~30 Hz: no sample for this long = stuck */
#define TOF_STALE_MS 100

/* ST API error -> bus status, keeping the API error for the debugger */
static i2c_bus_status_t check(tof_t *dev, VL53L0X_Error err)
{
    dev->last_error = err;
    switch (err) {
    case VL53L0X_ERROR_NONE:     return I2C_BUS_OK;
    case VL53L0X_ERROR_TIME_OUT: return I2C_BUS_TIMEOUT;
    default:                     return I2C_BUS_ERR;
    }
}

/* Return early from the calling function on the first API error */
#define TRY(dev, call)                                      \
    do {                                                    \
        const i2c_bus_status_t try_st_ = check(dev, call);  \
        if (try_st_ != I2C_BUS_OK) {                        \
            return try_st_;                                 \
        }                                                   \
    } while (0)

i2c_bus_status_t tof_init(tof_t *dev, const i2c_bus_t *bus, uint8_t addr,
                          uint32_t (*millis)(void), void (*delay_ms)(uint32_t))
{
    *dev = (tof_t){
        .st = { .bus = bus, .I2cDevAddr = addr, .delay_ms = delay_ms },
        .millis = millis,
    };
    VL53L0X_DEV st = &dev->st;

    /* Is a VL53L0X really there? Avoids running the whole init on another device */
    uint8_t id = 0;
    TRY(dev, VL53L0X_RdByte(st, VL53L0X_REG_IDENTIFICATION_MODEL_ID, &id));
    if (id != WHO_AM_I_TOF) {
        return I2C_BUS_ERR;
    }

    /* One-time device init (2.8 V I/O mode: USE_I2C_2V8 in platformio.ini) */
    TRY(dev, VL53L0X_DataInit(st));
    TRY(dev, VL53L0X_StaticInit(st));

    /* Calibrations, in the order UM2039 requires: reference SPADs, then VHV + phase */
    uint32_t spad_count = 0;
    uint8_t is_aperture = 0;
    TRY(dev, VL53L0X_PerformRefSpadManagement(st, &spad_count, &is_aperture));
    uint8_t vhv = 0, phase = 0;
    TRY(dev, VL53L0X_PerformRefCalibration(st, &vhv, &phase));

    /* Back-to-back measurements, ~33 ms each (default timing budget) */
    TRY(dev, VL53L0X_SetDeviceMode(st, VL53L0X_DEVICEMODE_CONTINUOUS_RANGING));
    return I2C_BUS_OK;
}

i2c_bus_status_t tof_set_address(tof_t *dev, uint8_t new_addr)
{
    new_addr &= 0x7F;
    /* The API takes the 8-bit form of the address */
    TRY(dev, VL53L0X_SetDeviceAddress(&dev->st, (uint8_t)(new_addr << 1)));
    /* Only now the sensor answers at new_addr: before, keep talking to the old one */
    dev->st.I2cDevAddr = new_addr;
    return I2C_BUS_OK;
}

i2c_bus_status_t tof_start_continuous(tof_t *dev)
{
    TRY(dev, VL53L0X_StartMeasurement(&dev->st));
    dev->last_sample_ms = dev->millis();
    return I2C_BUS_OK;
}

i2c_bus_status_t tof_read_mm(tof_t *dev, uint16_t *mm, bool *fresh)
{
    *fresh = false;

    uint8_t ready = 0;
    TRY(dev, VL53L0X_GetMeasurementDataReady(&dev->st, &ready));
    if (!ready) {
        /* No new sample yet: normal, unless it has been too long */
        if ((uint32_t)(dev->millis() - dev->last_sample_ms) > TOF_STALE_MS) {
            return I2C_BUS_TIMEOUT;
        }
        return I2C_BUS_OK;
    }

    VL53L0X_RangingMeasurementData_t data;
    TRY(dev, VL53L0X_GetRangingMeasurementData(&dev->st, &data));
    /* Clear the flag, otherwise the next call would see this same sample as new */
    TRY(dev, VL53L0X_ClearInterruptMask(&dev->st, VL53L0X_REG_SYSTEM_INTERRUPT_GPIO_NEW_SAMPLE_READY));

    /* RangeStatus 0 = valid; anything else (sigma, signal, phase fail) = no usable target */
    *mm = (data.RangeStatus == 0) ? data.RangeMilliMeter : TOF_MM_NO_TARGET;

    dev->last_sample_ms = dev->millis();
    *fresh = true;
    return I2C_BUS_OK;
}
