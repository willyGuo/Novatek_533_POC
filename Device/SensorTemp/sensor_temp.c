#include "sensor_temp.h"

#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>

#include "../../Driver/I2C/i2c.h"

#define LENS_TEMP_FRAME_SIZE 2U
#define LENS_TEMP_RAW_SIGN_BIT 0x0800U
#define LENS_TEMP_RAW_RANGE 0x1000
#define LENS_TEMP_C_PER_LSB 0.0625f

#define ADC_PATH "/sys/bus/iio/devices/iio:device0/in_voltage0_raw"
#define SENSOR_TEMP_K -187.37f
#define SENSOR_TEMP_B 412.5f

int sensor_temp_read(float *temp_c)
{
    int fd;
    char buffer[32];
    char *end;

    if (!temp_c)
        return -1;

    fd = open(ADC_PATH, O_RDONLY);
    if (fd < 0) {
        perror("ADC open failed");
        return -1;
    }

    ssize_t count = read(fd, buffer, sizeof(buffer) - 1);
    if (count < 0)
        perror("ADC read failed");
    close(fd);
    if (count <= 0 || count == sizeof(buffer) - 1)
        return -1;

    buffer[count] = '\0';
    errno = 0;
    long adc_value = strtol(buffer, &end, 10);
    if (end == buffer || errno == ERANGE || adc_value < 0 || adc_value > INT_MAX)
        return -1;
    while (isspace((unsigned char)*end))
        ++end;
    if (*end)
        return -1;

    float voltage = adc_value / 1000.0f;
    *temp_c = voltage * (4.0f / 3.0f) * SENSOR_TEMP_K + SENSOR_TEMP_B;
    return 0;
}


int lens_temp_read(float *temp_c)
{
	if (temp_c == 0)
		return -1;

	uint8_t rx[LENS_TEMP_FRAME_SIZE] = {0};
	uint8_t reg_addr = 0x00;		// Temperature Register
	uint16_t raw_value;
	int32_t signed_raw_value;
	
	if (i2c_read(reg_addr, rx, LENS_TEMP_FRAME_SIZE) != 0) {
		return -1;
	}
	raw_value = ((uint16_t)rx[0] << 4) |
		    ((uint16_t)rx[1] >> 4);
	signed_raw_value = (int32_t)raw_value;
	if ((raw_value & LENS_TEMP_RAW_SIGN_BIT) != 0U) {
		signed_raw_value -= LENS_TEMP_RAW_RANGE;
	}
	*temp_c = (float)signed_raw_value * LENS_TEMP_C_PER_LSB;
	return 0;
}
