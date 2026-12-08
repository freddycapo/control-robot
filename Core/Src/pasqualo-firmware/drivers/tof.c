/*
 * VL53L0X driver.
 * The init sequence is ported from Pololu's vl53l0x-arduino library, itself
 * derived from the ST VL53L0X API (ST does not document the register map):
 * see https://github.com/pololu/vl53l0x-arduino (LICENSE.txt).
 */
#include "pasqualo-firmware/drivers/tof.h"

#define REG_MODEL_ID 0xC0
#define REG_I2C_ADDR 0x8A
#define WHO_AM_I_TOF 0xEE

/* Data init registers */
#define REG_SYSTEM_SEQUENCE_CONFIG          0x01
#define REG_FINAL_RANGE_MIN_COUNT_RATE_LIM  0x44   /* 16-bit, fixed point 9.7 */
#define REG_MSRC_CONFIG_CONTROL             0x60
#define REG_I2C_MODE                        0x88
#define REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP   0x89

/* Ranging / result registers */
#define REG_SYSRANGE_START                  0x00
#define REG_SYSTEM_INTERRUPT_CONFIG_GPIO    0x0A
#define REG_SYSTEM_INTERRUPT_CLEAR          0x0B
#define REG_RESULT_INTERRUPT_STATUS         0x13
#define REG_RESULT_RANGE_MM                 0x1E   /* RESULT_RANGE_STATUS + 10, 16-bit */
#define REG_GPIO_HV_MUX_ACTIVE_HIGH         0x84

#define SYSRANGE_BACK_TO_BACK               0x02   /* continuous, next measure starts right away */
#define INTERRUPT_NEW_SAMPLE_READY          0x04

/* Reference SPAD registers */
#define REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD 0x4E   /* page 1 */
#define REG_DYNAMIC_SPAD_REF_EN_START_OFFSET    0x4F   /* page 1 */
#define REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0    0xB0   /* 6 bytes = 48 SPAD bits */
#define REG_GLOBAL_CONFIG_REF_EN_START_SELECT   0xB6

#define SPAD_MAP_BYTES                      6
#define SPAD_FIRST_APERTURE                 12     /* aperture SPADs start at bit 12 */
#define SPAD_INFO_TIMEOUT_MS                50

/* Timing budget registers */
#define REG_MSRC_CONFIG_TIMEOUT_MACROP          0x46
#define REG_PRE_RANGE_CONFIG_VCSEL_PERIOD       0x50
#define REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI  0x51   /* 16-bit */
#define REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD     0x70
#define REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI 0x71  /* 16-bit */

/* Fixed cost of each sequence step, in us (from the ST API) */
#define OVERHEAD_START_US                   1910
#define OVERHEAD_END_US                     960
#define OVERHEAD_MSRC_US                    660
#define OVERHEAD_TCC_US                     590
#define OVERHEAD_DSS_US                     690
#define OVERHEAD_PRE_RANGE_US               660
#define OVERHEAD_FINAL_RANGE_US             550

/* Ref calibration */
#define SYSRANGE_SINGLE                     0x01   /* one measure, then stop */
#define VHV_INIT_BYTE                       0x40   /* OR-ed into SYSRANGE_START for VHV */
#define SEQUENCE_VHV_ONLY                   0x01
#define SEQUENCE_PHASE_ONLY                 0x02
#define SEQUENCE_DEFAULT                    0xE8   /* DSS + pre-range + final range: MSRC and TCC off */
#define CALIBRATION_TIMEOUT_MS              100

/* With the default ~33 ms timing budget a sample is ~30 Hz: no sample for this long = stuck */
#define TOF_STALE_MS                        100

/* Final range signal rate limit: 0.25 MCPS in 9.7 fixed point = 0.25 * 128 */
#define SIGNAL_RATE_LIMIT_0_25_MCPS         32

/*
 * Return early from the calling function on the first I2C error.
 * The init is a long list of register accesses: without this every line
 * would need its own `if (st != I2C_BUS_OK) return st;`.
 */
#define TRY(expr)                                    \
    do {                                             \
        const i2c_bus_status_t try_st_ = (expr);     \
        if (try_st_ != I2C_BUS_OK) {                 \
            return try_st_;                          \
        }                                            \
    } while (0)

/* Write one byte into register `reg` of this sensor. */
static i2c_bus_status_t write_u8(const tof_t *dev, uint8_t reg, uint8_t value){
    return i2c_bus_write(dev->bus, dev->addr, reg, &value, 1);
}

/* Read one byte from register `reg` of this sensor into *value. */
static i2c_bus_status_t read_u8(const tof_t *dev, uint8_t reg, uint8_t *value){
    return i2c_bus_read(dev->bus, dev->addr, reg, value, 1);
}

/* Write a 16-bit register: the sensor wants the high byte first (big-endian). */
static i2c_bus_status_t write_u16(const tof_t *dev, uint8_t reg, uint16_t value)
{
    const uint8_t buf[2] = { (uint8_t)(value >> 8), (uint8_t)(value & 0xFF) };
    return i2c_bus_write(dev->bus, dev->addr, reg, buf, sizeof buf);
}

/* Read a 16-bit register (big-endian). */
static i2c_bus_status_t read_u16(const tof_t *dev, uint8_t reg, uint16_t *value)
{
    uint8_t buf[2] = { 0, 0 };
    TRY(i2c_bus_read(dev->bus, dev->addr, reg, buf, sizeof buf));
    *value = (uint16_t)((buf[0] << 8) | buf[1]);
    return I2C_BUS_OK;
}

/* Read-modify-write: clear the bits of `mask` in register `reg`, leave the others. */
static i2c_bus_status_t clear_bits_u8(const tof_t *dev, uint8_t reg, uint8_t mask)
{
    uint8_t v = 0;
    TRY(read_u8(dev, reg, &v));
    return write_u8(dev, reg, (uint8_t)(v & ~mask));
}

/* Read-modify-write: set the bits of `mask` in register `reg`, leave the others. */
static i2c_bus_status_t set_bits_u8(const tof_t *dev, uint8_t reg, uint8_t mask)
{
    uint8_t v = 0;
    TRY(read_u8(dev, reg, &v));
    return write_u8(dev, reg, v | mask);
}

/*
 * ST "DataInit": I/O voltage, I2C mode, stop_variable, signal-rate checks,
 * which steps the ranging sequence runs.
 */
static i2c_bus_status_t data_init(tof_t *dev)
{
    /* I/O pads boot in 1.8 V mode: our bus is at 3.3 V, so switch to 2.8 V mode (bit 0) */
    TRY(set_bits_u8(dev, REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP, 0x01));

    /* "Set I2C standard mode" */
    TRY(write_u8(dev, REG_I2C_MODE, 0x00));

    /*
     * Read stop_variable from a hidden register page: 0x80/0xFF/0x00 open it,
     * the same writes in reverse order close it. Undocumented, copied from ST.
     */
    TRY(write_u8(dev, 0x80, 0x01));
    TRY(write_u8(dev, 0xFF, 0x01));
    TRY(write_u8(dev, 0x00, 0x00));
    TRY(read_u8(dev, 0x91, &dev->stop_variable));
    TRY(write_u8(dev, 0x00, 0x01));
    TRY(write_u8(dev, 0xFF, 0x00));
    TRY(write_u8(dev, 0x80, 0x00));

    /* Disable the MSRC (bit 1) and pre-range (bit 4) signal-rate limit checks */
    TRY(set_bits_u8(dev, REG_MSRC_CONFIG_CONTROL, 0x12));

    /* Below 0.25 MCPS of returned light a measurement is reported as invalid */
    TRY(write_u16(dev, REG_FINAL_RANGE_MIN_COUNT_RATE_LIM, SIGNAL_RATE_LIMIT_0_25_MCPS));

    /* Enable every step of the ranging sequence (refined later by the init) */
    TRY(write_u8(dev, REG_SYSTEM_SEQUENCE_CONFIG, 0xFF));

    return I2C_BUS_OK;
}

/*
 * Read from the sensor's NVM how many reference SPADs to use and of which type
 * (aperture or not). Calibrated by ST at the factory, different on every part.
 */
static i2c_bus_status_t get_spad_info(const tof_t *dev, uint8_t *count, bool *is_aperture)
{
    TRY(write_u8(dev, 0x80, 0x01));
    TRY(write_u8(dev, 0xFF, 0x01));
    TRY(write_u8(dev, 0x00, 0x00));

    TRY(write_u8(dev, 0xFF, 0x06));
    TRY(set_bits_u8(dev, 0x83, 0x04));
    TRY(write_u8(dev, 0xFF, 0x07));
    TRY(write_u8(dev, 0x81, 0x01));

    TRY(write_u8(dev, 0x80, 0x01));

    /* Ask the NVM for the SPAD info word, then wait until 0x83 says it is ready */
    TRY(write_u8(dev, 0x94, 0x6B));
    TRY(write_u8(dev, 0x83, 0x00));
    const uint32_t start = dev->millis();
    uint8_t ready = 0;
    do {
        TRY(read_u8(dev, 0x83, &ready));
        if (ready == 0 && (uint32_t)(dev->millis() - start) > SPAD_INFO_TIMEOUT_MS) {
            return I2C_BUS_TIMEOUT;
        }
    } while (ready == 0);
    TRY(write_u8(dev, 0x83, 0x01));

    uint8_t info = 0;
    TRY(read_u8(dev, 0x92, &info));
    *count       = info & 0x7F;
    *is_aperture = (info & 0x80) != 0;

    /* Close everything in reverse order */
    TRY(write_u8(dev, 0x81, 0x00));
    TRY(write_u8(dev, 0xFF, 0x06));
    TRY(clear_bits_u8(dev, 0x83, 0x04));
    TRY(write_u8(dev, 0xFF, 0x01));
    TRY(write_u8(dev, 0x00, 0x01));
    TRY(write_u8(dev, 0xFF, 0x00));
    TRY(write_u8(dev, 0x80, 0x00));

    return I2C_BUS_OK;
}

/*
 * Enable exactly `count` reference SPADs, starting from the first one of the
 * right type, among those the factory map marks as good.
 * The reference SPADs see the light reflected inside the module (cover glass),
 * used to measure the sensor's own delay.
 */
static i2c_bus_status_t set_reference_spads(const tof_t *dev)
{
    uint8_t count = 0;
    bool is_aperture = false;
    TRY(get_spad_info(dev, &count, &is_aperture));

    /* Map of the good SPADs: one bit per SPAD, 48 in total */
    uint8_t map[SPAD_MAP_BYTES];
    TRY(i2c_bus_read(dev->bus, dev->addr, REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, map, sizeof map));

    TRY(write_u8(dev, 0xFF, 0x01));
    TRY(write_u8(dev, REG_DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00));
    TRY(write_u8(dev, REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C));
    TRY(write_u8(dev, 0xFF, 0x00));
    TRY(write_u8(dev, REG_GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4));

    const uint8_t first = is_aperture ? SPAD_FIRST_APERTURE : 0;
    uint8_t enabled = 0;
    for (uint8_t i = 0; i < SPAD_MAP_BYTES * 8; i++) {
        const uint8_t bit = (uint8_t)(1u << (i % 8));
        if (i < first || enabled == count) {
            map[i / 8] &= (uint8_t)~bit;     /* wrong type, or already have enough */
        } else if (map[i / 8] & bit) {
            enabled++;                       /* good SPAD: keep it */
        }
    }

    return i2c_bus_write(dev->bus, dev->addr, REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, map, sizeof map);
}

/*
 * ST "DefaultTuningSettings" (vl53l0x_tuning.h): {register, value} pairs,
 * written in order. 0xFF selects the register page. Undocumented by ST.
 */
static const uint8_t tuning_settings[][2] = {
    {0xFF, 0x01}, {0x00, 0x00},

    {0xFF, 0x00}, {0x09, 0x00}, {0x10, 0x00}, {0x11, 0x00},

    {0x24, 0x01}, {0x25, 0xFF}, {0x75, 0x00},

    {0xFF, 0x01}, {0x4E, 0x2C}, {0x48, 0x00}, {0x30, 0x20},

    {0xFF, 0x00}, {0x30, 0x09}, {0x54, 0x00}, {0x31, 0x04}, {0x32, 0x03},
    {0x40, 0x83}, {0x46, 0x25}, {0x60, 0x00}, {0x27, 0x00}, {0x50, 0x06},
    {0x51, 0x00}, {0x52, 0x96}, {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00},
    {0x62, 0x00}, {0x64, 0x00}, {0x65, 0x00}, {0x66, 0xA0},

    {0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14}, {0x49, 0xFF}, {0x4A, 0x00},

    {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00}, {0x78, 0x21},

    {0xFF, 0x01}, {0x23, 0x34}, {0x42, 0x00}, {0x44, 0xFF}, {0x45, 0x26},
    {0x46, 0x05}, {0x40, 0x40}, {0x0E, 0x06}, {0x20, 0x1A}, {0x43, 0x40},

    {0xFF, 0x00}, {0x34, 0x03}, {0x35, 0x44},

    {0xFF, 0x01}, {0x31, 0x04}, {0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04},

    {0xFF, 0x00}, {0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08}, {0x48, 0x28},
    {0x67, 0x00}, {0x70, 0x04}, {0x71, 0x01}, {0x72, 0xFE}, {0x76, 0x00},
    {0x77, 0x00},

    {0xFF, 0x01}, {0x0D, 0x01},

    {0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8},

    {0xFF, 0x01}, {0x8E, 0x01}, {0x00, 0x01}, {0xFF, 0x00}, {0x80, 0x00},
};

static i2c_bus_status_t load_tuning_settings(const tof_t *dev)
{
    for (size_t i = 0; i < sizeof tuning_settings / sizeof tuning_settings[0]; i++) {
        TRY(write_u8(dev, tuning_settings[i][0], tuning_settings[i][1]));
    }
    return I2C_BUS_OK;
}

/* ---- Timing budget ---------------------------------------------------- */

/*
 * A measurement is a sequence of steps (TCC, MSRC/DSS, pre-range, final range).
 * The timing budget is the sum of their timeouts plus fixed overheads; only
 * the final range timeout is free, the others come from the tuning settings.
 */
typedef struct {
    bool tcc, dss, msrc, pre_range, final_range;

    uint8_t  pre_range_vcsel_pclks;     /* laser pulse period of the pre-range */
    uint8_t  final_range_vcsel_pclks;   /* laser pulse period of the final range */

    uint16_t msrc_dss_tcc_mclks;
    uint16_t pre_range_mclks;
    uint16_t final_range_mclks;         /* without the pre-range part */

    uint32_t msrc_dss_tcc_us;
    uint32_t pre_range_us;
    uint32_t final_range_us;
} sequence_t;

/* VCSEL period register -> period in PCLKs */
static uint8_t decode_vcsel_period(uint8_t reg_val)
{
    return (uint8_t)((reg_val + 1) << 1);
}

/* Macro period (the unit of the timeout registers) in ns, for a given VCSEL period */
static uint32_t macro_period_ns(uint8_t vcsel_pclks)
{
    /* PLL period 1655 ps, 2304 VCSEL clocks per macro period */
    return ((2304u * vcsel_pclks * 1655u) + 500u) / 1000u;
}

static uint32_t mclks_to_us(uint16_t mclks, uint8_t vcsel_pclks)
{
    return ((mclks * macro_period_ns(vcsel_pclks)) + 500u) / 1000u;
}

static uint32_t us_to_mclks(uint32_t us, uint8_t vcsel_pclks)
{
    const uint32_t period = macro_period_ns(vcsel_pclks);
    return ((us * 1000u) + (period / 2u)) / period;
}

/* Timeout registers are a tiny float: value = (LSB << MSB) + 1 */
static uint16_t decode_timeout(uint16_t reg_val)
{
    return (uint16_t)((uint16_t)((reg_val & 0x00FF) << ((reg_val & 0xFF00) >> 8)) + 1);
}

static uint16_t encode_timeout(uint32_t mclks)
{
    if (mclks == 0) {
        return 0;
    }
    uint32_t lsb = mclks - 1;
    uint16_t msb = 0;
    while ((lsb & 0xFFFFFF00u) > 0) {   /* shift until the mantissa fits in a byte */
        lsb >>= 1;
        msb++;
    }
    return (uint16_t)((msb << 8) | (lsb & 0xFF));
}

/* Read which steps are enabled and the timeout of each one */
static i2c_bus_status_t read_sequence(const tof_t *dev, sequence_t *seq)
{
    uint8_t cfg = 0;
    TRY(read_u8(dev, REG_SYSTEM_SEQUENCE_CONFIG, &cfg));
    seq->tcc         = (cfg >> 4) & 0x1;
    seq->dss         = (cfg >> 3) & 0x1;
    seq->msrc        = (cfg >> 2) & 0x1;
    seq->pre_range   = (cfg >> 6) & 0x1;
    seq->final_range = (cfg >> 7) & 0x1;

    uint8_t v8 = 0;
    uint16_t v16 = 0;

    TRY(read_u8(dev, REG_PRE_RANGE_CONFIG_VCSEL_PERIOD, &v8));
    seq->pre_range_vcsel_pclks = decode_vcsel_period(v8);

    TRY(read_u8(dev, REG_MSRC_CONFIG_TIMEOUT_MACROP, &v8));
    seq->msrc_dss_tcc_mclks = (uint16_t)(v8 + 1);
    seq->msrc_dss_tcc_us = mclks_to_us(seq->msrc_dss_tcc_mclks, seq->pre_range_vcsel_pclks);

    TRY(read_u16(dev, REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, &v16));
    seq->pre_range_mclks = decode_timeout(v16);
    seq->pre_range_us = mclks_to_us(seq->pre_range_mclks, seq->pre_range_vcsel_pclks);

    TRY(read_u8(dev, REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD, &v8));
    seq->final_range_vcsel_pclks = decode_vcsel_period(v8);

    TRY(read_u16(dev, REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, &v16));
    seq->final_range_mclks = decode_timeout(v16);
    if (seq->pre_range) {
        /* The register counts the pre-range too: take it out */
        seq->final_range_mclks = (uint16_t)(seq->final_range_mclks - seq->pre_range_mclks);
    }
    seq->final_range_us = mclks_to_us(seq->final_range_mclks, seq->final_range_vcsel_pclks);

    return I2C_BUS_OK;
}

/* Time used by everything except the final range timeout itself */
static uint32_t budget_without_final_us(const sequence_t *seq)
{
    uint32_t us = OVERHEAD_START_US + OVERHEAD_END_US;
    if (seq->tcc) {
        us += seq->msrc_dss_tcc_us + OVERHEAD_TCC_US;
    }
    if (seq->dss) {
        us += 2 * (seq->msrc_dss_tcc_us + OVERHEAD_DSS_US);
    } else if (seq->msrc) {
        us += seq->msrc_dss_tcc_us + OVERHEAD_MSRC_US;
    }
    if (seq->pre_range) {
        us += seq->pre_range_us + OVERHEAD_PRE_RANGE_US;
    }
    if (seq->final_range) {
        us += OVERHEAD_FINAL_RANGE_US;
    }
    return us;
}

static i2c_bus_status_t get_timing_budget(const tof_t *dev, uint32_t *budget_us)
{
    sequence_t seq;
    TRY(read_sequence(dev, &seq));
    *budget_us = budget_without_final_us(&seq) + (seq.final_range ? seq.final_range_us : 0);
    return I2C_BUS_OK;
}

/* Give the final range whatever is left of budget_us after the other steps */
static i2c_bus_status_t set_timing_budget(const tof_t *dev, uint32_t budget_us)
{
    sequence_t seq;
    TRY(read_sequence(dev, &seq));
    if (!seq.final_range) {
        return I2C_BUS_OK;   /* nothing to adjust */
    }

    const uint32_t used_us = budget_without_final_us(&seq);
    if (used_us > budget_us) {
        return I2C_BUS_ERR;  /* budget too small for the enabled steps */
    }

    /* Pre-range and final range use different VCSEL periods: sum them in MCLKs */
    uint32_t final_mclks = us_to_mclks(budget_us - used_us, seq.final_range_vcsel_pclks);
    if (seq.pre_range) {
        final_mclks += seq.pre_range_mclks;
    }
    return write_u16(dev, REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, encode_timeout(final_mclks));
}

/* ---- Ref calibration -------------------------------------------------- */

/*
 * Run one calibration measurement and wait for it to finish.
 * Which calibration it is depends on SYSTEM_SEQUENCE_CONFIG, set by the caller.
 */
static i2c_bus_status_t single_ref_calibration(const tof_t *dev, uint8_t vhv_init_byte)
{
    TRY(write_u8(dev, REG_SYSRANGE_START, (uint8_t)(SYSRANGE_SINGLE | vhv_init_byte)));

    const uint32_t start = dev->millis();
    uint8_t status = 0;
    do {
        TRY(read_u8(dev, REG_RESULT_INTERRUPT_STATUS, &status));
        if ((status & 0x07) == 0 && (uint32_t)(dev->millis() - start) > CALIBRATION_TIMEOUT_MS) {
            return I2C_BUS_TIMEOUT;
        }
    } while ((status & 0x07) == 0);

    TRY(write_u8(dev, REG_SYSTEM_INTERRUPT_CLEAR, 0x01));
    return write_u8(dev, REG_SYSRANGE_START, 0x00);
}

/*
 * ST "PerformRefCalibration":
 * - VHV: tunes the SPAD bias voltage to the current temperature;
 * - phase: measures the sensor's internal delay, subtracted from every range.
 * Both need the "sample ready" flag configured, so they run after it.
 */
static i2c_bus_status_t ref_calibration(const tof_t *dev)
{
    TRY(write_u8(dev, REG_SYSTEM_SEQUENCE_CONFIG, SEQUENCE_VHV_ONLY));
    TRY(single_ref_calibration(dev, VHV_INIT_BYTE));

    TRY(write_u8(dev, REG_SYSTEM_SEQUENCE_CONFIG, SEQUENCE_PHASE_ONLY));
    TRY(single_ref_calibration(dev, 0x00));

    /* Back to the normal ranging sequence */
    return write_u8(dev, REG_SYSTEM_SEQUENCE_CONFIG, SEQUENCE_DEFAULT);
}

i2c_bus_status_t tof_init(tof_t *dev, const i2c_bus_t *bus, uint8_t addr,
                          uint32_t (*millis)(void))
{
    dev->bus    = bus;
    dev->addr   = addr;
    dev->millis = millis;

    // Checking the register to see if there is the VL53L0X ID 
    uint8_t id = 0;
    const i2c_bus_status_t st = read_u8(dev, REG_MODEL_ID, &id);
    if (st != I2C_BUS_OK) {
        return st;
    }
    if (id != WHO_AM_I_TOF) {
        return I2C_BUS_ERR;
    }

    TRY(data_init(dev));

    /* ST "StaticInit" */
    TRY(set_reference_spads(dev));
    TRY(load_tuning_settings(dev));

    /*
     * Raise the "interrupt" flag on every new sample. GPIO1 is not wired:
     * tof_read_mm polls the same flag over I2C instead.
     */
    TRY(write_u8(dev, REG_SYSTEM_INTERRUPT_CONFIG_GPIO, INTERRUPT_NEW_SAMPLE_READY));
    TRY(clear_bits_u8(dev, REG_GPIO_HV_MUX_ACTIVE_HIGH, 0x10));   /* active low */
    TRY(write_u8(dev, REG_SYSTEM_INTERRUPT_CLEAR, 0x01));

    /*
     * "Disable MSRC and TCC by default". Turning steps off frees time, so
     * read the budget before and set it again after: the final range gets
     * the freed time and a measurement keeps lasting the same (~33 ms).
     */
    uint32_t budget_us = 0;
    TRY(get_timing_budget(dev, &budget_us));
    TRY(write_u8(dev, REG_SYSTEM_SEQUENCE_CONFIG, SEQUENCE_DEFAULT));
    TRY(set_timing_budget(dev, budget_us));

    TRY(ref_calibration(dev));
    return I2C_BUS_OK;
}

i2c_bus_status_t tof_set_address(tof_t *dev, uint8_t new_addr)
{
    const i2c_bus_status_t st = write_u8(dev, REG_I2C_ADDR, new_addr & 0x7F);
    if (st == I2C_BUS_OK) {
        /* Only now the sensor answers at new_addr: before, keep talking to the old one */
        dev->addr = new_addr & 0x7F;
    }
    return st;
}

i2c_bus_status_t tof_start_continuous(tof_t *dev)
{
    /* Put stop_variable back into the hidden page (same open/close sequence as data_init) */
    TRY(write_u8(dev, 0x80, 0x01));
    TRY(write_u8(dev, 0xFF, 0x01));
    TRY(write_u8(dev, 0x00, 0x00));
    TRY(write_u8(dev, 0x91, dev->stop_variable));
    TRY(write_u8(dev, 0x00, 0x01));
    TRY(write_u8(dev, 0xFF, 0x00));
    TRY(write_u8(dev, 0x80, 0x00));

    TRY(write_u8(dev, REG_SYSRANGE_START, SYSRANGE_BACK_TO_BACK));
    dev->last_sample_ms = dev->millis();
    return I2C_BUS_OK;
}

i2c_bus_status_t tof_read_mm(tof_t *dev, uint16_t *mm, bool *fresh)
{
    *fresh = false;

    uint8_t status = 0;
    TRY(read_u8(dev, REG_RESULT_INTERRUPT_STATUS, &status));
    if ((status & 0x07) == 0) {
        /* No new sample yet: normal, unless it has been too long */
        if ((uint32_t)(dev->millis() - dev->last_sample_ms) > TOF_STALE_MS) {
            return I2C_BUS_TIMEOUT;
        }
        return I2C_BUS_OK;
    }

    TRY(read_u16(dev, REG_RESULT_RANGE_MM, mm));
    /* Clear the flag, otherwise the next call would see this same sample as new */
    TRY(write_u8(dev, REG_SYSTEM_INTERRUPT_CLEAR, 0x01));

    dev->last_sample_ms = dev->millis();
    *fresh = true;
    return I2C_BUS_OK;
}
