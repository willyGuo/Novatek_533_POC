#include "atto640_register.h"
#include "../../../Driver/I2C/i2c.h"
#include <stdio.h>
#include <unistd.h>
#define ATTO_I2C_ADDRESS 0x13
#define ATTO_GAIN_REG 0x0040
#define ATTO_CINT_MASK 0x70
#define ATTO_GFID_REG 0x004B
#define ATTO_GSK_HIGH_REG 0x004C
#define ATTO_GSK_LOW_REG 0x004D
#define ATTO_TINT_HIGH_REG 0x004F
#define ATTO_TINT_LOW_REG 0x0050
#define ATTO_CONFIG_B 0x005C
#define ATTO_DIFF_EN 0x01
#define ATTO_INTERLINE_REG 0x0062

static int atto_read_register(uint16_t address, uint8_t *value)
{
    return i2c_read_reg16(ATTO_I2C_ADDRESS, address, value);
}

static int atto_write_register(uint16_t address, uint8_t value)
{
    return i2c_write_reg16(ATTO_I2C_ADDRESS, address, value);
}

int atto_sensor_read(ATTO_SENSOR_FIELD field, uint16_t *value)
{
    uint8_t high, low;

    if (!i2c_bus_ready() || !value)
        return -1;

    switch (field) {
    case ATTO_GSK:
        if (atto_read_register(ATTO_GSK_HIGH_REG, &high) ||
            atto_read_register(ATTO_GSK_LOW_REG, &low))
            return -1;
        *value = ((high & 0x03U) << 8) | low;
        break;
    case ATTO_GFID:
        if (atto_read_register(ATTO_GFID_REG, &low))
            return -1;
        *value = low;
        break;
    case ATTO_TINT:
        if (atto_read_register(ATTO_TINT_HIGH_REG, &high) ||
            atto_read_register(ATTO_TINT_LOW_REG, &low))
            return -1;
        *value = ((high & 0x3FU) << 8) | low;
        break;
    case ATTO_CINT:
        if (atto_read_register(ATTO_GAIN_REG, &low))
            return -1;
        *value = (low & ATTO_CINT_MASK) >> 4;
        break;
    default:
        return -1;
    }
    return 0;
}

static int atto_write_verified(uint16_t reg, uint8_t value)
{
    uint8_t actual;
    if (atto_write_register(reg, value) || atto_read_register(reg, &actual))
        return -1;
    return actual == value ? 0 : -1;
}

static int atto_stage_tint(uint16_t value)
{
    return atto_write_verified(ATTO_TINT_HIGH_REG, (uint8_t)(value >> 8)) ||
           atto_write_verified(ATTO_TINT_LOW_REG, (uint8_t)value);
}

static int atto_write_tint(uint16_t value, unsigned fps)
{
    uint8_t interline, config;
    uint16_t previous;
    unsigned clocks = value < 628 ? 665U : value + 41U;

    if (atto_read_register(ATTO_INTERLINE_REG, &interline) ||
        clocks + interline > atto_row_limit(fps) ||
        atto_read_register(ATTO_CONFIG_B, &config) || !(config & ATTO_DIFF_EN) ||
        atto_sensor_read(ATTO_TINT, &previous))
        return -1;

    /* UG038 12.1.3: latch the two bytes together. A mixed old/new TINT
     * could exceed the row limit even when both complete values are valid. */
    int failed = atto_write_verified(ATTO_CONFIG_B, config & ~ATTO_DIFF_EN);
    if (!failed && atto_stage_tint(value)) {
        failed = 1;
        if (atto_stage_tint(previous) && atto_stage_tint(previous)) {
            /* Never release an unverified mixed word to the sequencer. */
            fprintf(stderr, "TINT rollback failed, diffusion held. Restart Liveview.\n");
            return ATTO_RESTORE_FAILED;
        }
    }
    /* Restore START_SEQ, WINDOW and I2C_DIFF_EN, retrying a transient fault. */
    if (atto_write_verified(ATTO_CONFIG_B, config) && atto_write_verified(ATTO_CONFIG_B, config))
        return ATTO_RESTORE_FAILED;
    return failed ? -1 : 0;
}

int atto_sensor_write(ATTO_SENSOR_FIELD field, uint16_t value, unsigned fps)
{
    uint16_t actual;
    uint8_t gain, previous_gain;
    int ret;

    if (!i2c_bus_ready() || !atto_sensor_valid(field, value, fps))
        return -1;

    switch (field) {
    case ATTO_GSK:
        if (atto_write_register(ATTO_GSK_HIGH_REG, (uint8_t)(value >> 8)) ||
            atto_write_register(ATTO_GSK_LOW_REG, (uint8_t)value))
            return -1;
        break;
    case ATTO_GFID:
        if (atto_write_register(ATTO_GFID_REG, (uint8_t)value))
            return -1;
        break;
    case ATTO_TINT:
        ret = atto_write_tint(value, fps);
        if (ret)
            return ret;
        break;
    case ATTO_CINT:
        /* TRIGGER_1, VTEMP_D_CORR_EN and mandatory bits share GAIN_IMAGE. */
        if (atto_read_register(ATTO_GAIN_REG, &previous_gain))
            return -1;
        gain = (previous_gain & ~ATTO_CINT_MASK) | (value << 4);
        if (!atto_write_verified(ATTO_GAIN_REG, gain))
            return 0;
        return atto_write_verified(ATTO_GAIN_REG, previous_gain) ? ATTO_RESTORE_FAILED : -1;
    default:
        return -1;
    }
    return atto_sensor_read(field, &actual) || actual != value ? -1 : 0;
}
