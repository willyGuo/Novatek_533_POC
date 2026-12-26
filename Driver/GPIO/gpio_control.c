#include "gpio_control.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#define GPIO_CHIP "/dev/gpiochip0"

int gpio_open_output(unsigned int line, int initial_value)
{
	struct gpiohandle_request req;
	int chip_fd;

	chip_fd = open(GPIO_CHIP, O_RDONLY);
	if (chip_fd < 0) {
		printf("open fail: %s (%s)\n", GPIO_CHIP, strerror(errno));
		return -1;
	}

	memset(&req, 0, sizeof(req));
	req.lineoffsets[0] = line;
	req.lines = 1;
	req.flags = GPIOHANDLE_REQUEST_OUTPUT;
	req.default_values[0] = initial_value ? 1 : 0;
	snprintf(req.consumer_label, sizeof(req.consumer_label), "gpio_control");

	if (ioctl(chip_fd, GPIO_GET_LINEHANDLE_IOCTL, &req) < 0) {
		printf("get line fail: %s line%u (%s)\n", GPIO_CHIP, line, strerror(errno));
		close(chip_fd);
		return -1;
	}

	close(chip_fd);
	return req.fd;
}

int gpio_set_value(int line_fd, int value)
{
	struct gpiohandle_data data;

	memset(&data, 0, sizeof(data));
	data.values[0] = value ? 1 : 0;

	if (ioctl(line_fd, GPIOHANDLE_SET_LINE_VALUES_IOCTL, &data) < 0) {
		printf("set value fail: %s\n", strerror(errno));
		return -1;
	}

	return 0;
}

void gpio_close(int line_fd)
{
	if (line_fd >= 0) {
		close(line_fd);
	}
}
