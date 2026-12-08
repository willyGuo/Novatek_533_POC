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
#define ATTO_GSK_HIGH_REG 0x004C
#define ATTO_GSK_LOW_REG 0x004D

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

int atto_gsk_read(uint16_t *value)
{
    uint8_t high, low;

    if (fd < 0 || !value ||
        atto_read_register(ATTO_GSK_HIGH_REG, &high) ||
        atto_read_register(ATTO_GSK_LOW_REG, &low))
        return -1;

    *value = (((uint16_t)high << 8) | low) & ATTO_GSK_MAX;
    return 0;
}

int atto_gsk_write(uint16_t value)
{
    uint16_t actual;

    if (fd < 0 || value > ATTO_GSK_MAX ||
        atto_write_register(ATTO_GSK_HIGH_REG, (uint8_t)(value >> 8)) ||
        atto_write_register(ATTO_GSK_LOW_REG, (uint8_t)value) ||
        atto_gsk_read(&actual))
        return -1;

    return actual == value ? 0 : -1;
}
