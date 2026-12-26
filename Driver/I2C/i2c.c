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

int i2c_bus_ready(void)
{
    return fd >= 0;
}

int i2c_read_reg16(uint8_t device, uint16_t address, uint8_t *value)
{
    if (fd < 0 || !value) return -1;
    uint8_t reg[] = {(uint8_t)(address >> 8), (uint8_t)address};
    struct i2c_msg messages[] = {
        {.addr = device, .len = sizeof(reg), .buf = reg},
        {.addr = device, .flags = I2C_M_RD, .len = 1, .buf = value},
    };
    struct i2c_rdwr_ioctl_data transfer = {.msgs = messages, .nmsgs = 2};
    return ioctl(fd, I2C_RDWR, &transfer) == 2 ? 0 : -1;
}

int i2c_write_reg16(uint8_t device, uint16_t address, uint8_t value)
{
    if (fd < 0) return -1;
    uint8_t bytes[] = {(uint8_t)(address >> 8), (uint8_t)address, value};
    struct i2c_msg message = {.addr = device, .len = sizeof(bytes), .buf = bytes};
    struct i2c_rdwr_ioctl_data transfer = {.msgs = &message, .nmsgs = 1};
    return ioctl(fd, I2C_RDWR, &transfer) == 1 ? 0 : -1;
}
