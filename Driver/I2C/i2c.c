#include "i2c.h"
#include <stdio.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <stdint.h>


#define LENS_TEMP_I2C_ADDRESS         0x48  // tmp102 I2C 地址 533: 0x48  ;  539: 0x49

static const char *i2c_device = "/dev/i2c-0";
static int fd = -1;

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

int i2c_read(uint8_t reg_addr, uint8_t *read_data, uint16_t len)
{
    if (fd < 0 || !read_data || len == 0)
        return -1;

    struct i2c_msg messages[] = {
        {.addr = LENS_TEMP_I2C_ADDRESS, .len = 1, .buf = &reg_addr},
        {.addr = LENS_TEMP_I2C_ADDRESS, .flags = I2C_M_RD, .len = len, .buf = read_data},
    };
    struct i2c_rdwr_ioctl_data transfer = {.msgs = messages, .nmsgs = 2};
    int completed = ioctl(fd, I2C_RDWR, &transfer);
    if (completed < 0)
        perror("I2C temperature read");
    else if (completed != 2)
        fprintf(stderr, "I2C temperature read incomplete (%d/2 messages)\n", completed);
    return completed == 2 ? 0 : -1;
}

int I2C_0_Init(void) {
    if (fd >= 0) {
        return 0;
    }


    // 打開 I2C 控制器設備檔案
    fd = open(i2c_device, O_RDWR);
    if (fd < 0) {
        perror("無法打開 I2C 設備檔案");
        return -1;
    }
	
    printf("成功打開 %s\n", i2c_device);
    printf("---------------------------------------\n");
	
    return 0;
}

void I2C_0_Deinit(void) {
    if (fd >= 0) {
        close(fd);
        fd = -1;
    }
}

static int atto_read_register(uint16_t address, uint8_t *value)
{
    uint8_t reg[] = {(uint8_t)(address >> 8), (uint8_t)address};
    struct i2c_msg messages[] = {
        {.addr = ATTO_I2C_ADDRESS, .len = sizeof(reg), .buf = reg},
        {.addr = ATTO_I2C_ADDRESS, .flags = I2C_M_RD, .len = 1, .buf = value},
    };
    struct i2c_rdwr_ioctl_data transfer = {.msgs = messages, .nmsgs = 2};
    return ioctl(fd, I2C_RDWR, &transfer) == 2 ? 0 : -1;
}

static int atto_write_register(uint16_t address, uint8_t value)
{
    uint8_t bytes[] = {(uint8_t)(address >> 8), (uint8_t)address, value};
    struct i2c_msg message = {.addr = ATTO_I2C_ADDRESS, .len = sizeof(bytes), .buf = bytes};
    struct i2c_rdwr_ioctl_data transfer = {.msgs = &message, .nmsgs = 1};
    return ioctl(fd, I2C_RDWR, &transfer) == 1 ? 0 : -1;
}

int atto_sensor_read(ATTO_SENSOR_FIELD field, uint16_t *value)
{
    uint8_t high, low;

    if (fd < 0 || !value)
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

    if (fd < 0 || !atto_sensor_valid(field, value, fps))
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
