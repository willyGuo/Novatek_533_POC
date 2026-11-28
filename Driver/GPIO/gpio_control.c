#include "gpio_control.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

/* Temporarily bypass shutter GPIO; set to 1 to restore hardware control.
 * Callers continue normally, but no physical shutter movement is performed.
 */
#define GPIO_SHUTTER_ENABLED 1

#define GPIO_CHIP "/dev/gpiochip0"
#define GPIO_SHUTTER_LINE P_GPIO(11)
#define GPIO_SHUTTER_OPEN_VALUE 1
#define GPIO_SHUTTER_CLOSE_VALUE 0
#define GPIO_SHUTTER_RETRY_COUNT 3U
#define GPIO_SHUTTER_RETRY_DELAY_US 20000U

#if GPIO_SHUTTER_ENABLED
static int gpio_shutter_fd = -1;
#endif
static GPIO_SHUTTER_FAILURE_CALLBACK gpio_shutter_failure_callback;
static int gpio_shutter_state = GPIO_SHUTTER_UNKNOWN;

GPIO_SHUTTER_STATE gpio_shutter_get_state(void)
{
	return (GPIO_SHUTTER_STATE)__atomic_load_n(&gpio_shutter_state, __ATOMIC_ACQUIRE);
}

void gpio_shutter_set_failure_callback(
	GPIO_SHUTTER_FAILURE_CALLBACK callback)
{
	gpio_shutter_failure_callback = callback;
}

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

int gpio_shutter_init(void)
{
#if GPIO_SHUTTER_ENABLED
	if (gpio_shutter_fd >= 0) {
		return 0;
	}

	gpio_shutter_fd = gpio_open_output(GPIO_SHUTTER_LINE,
		GPIO_SHUTTER_OPEN_VALUE);
	if (gpio_shutter_fd < 0) {
		printf("shutter gpio init fail: P_GPIO(11)\r\n");
		return -1;
	}

	if (gpio_set_value(gpio_shutter_fd, GPIO_SHUTTER_OPEN_VALUE) != 0) {
		printf("shutter gpio initial open output fail\r\n");
		gpio_close(gpio_shutter_fd);
		gpio_shutter_fd = -1;
		return -1;
	}
	__atomic_store_n(&gpio_shutter_state, GPIO_SHUTTER_OPEN, __ATOMIC_RELEASE);

#endif
	return 0;
}

int gpio_shutter_open(void)
{
#if GPIO_SHUTTER_ENABLED
	unsigned int attempt;

	for (attempt = 1; attempt <= GPIO_SHUTTER_RETRY_COUNT; attempt++) {
		if (gpio_shutter_init() == 0) {
			printf("open shutter: P_GPIO(11) high, attempt %u/%u\r\n",
			       attempt, GPIO_SHUTTER_RETRY_COUNT);
			if (gpio_set_value(gpio_shutter_fd,
				GPIO_SHUTTER_OPEN_VALUE) == 0) {
				__atomic_store_n(&gpio_shutter_state, GPIO_SHUTTER_OPEN, __ATOMIC_RELEASE);
				return 0;
			}
		}

		__atomic_store_n(&gpio_shutter_state, GPIO_SHUTTER_UNKNOWN, __ATOMIC_RELEASE);
		gpio_close(gpio_shutter_fd);
		gpio_shutter_fd = -1;

		if (attempt < GPIO_SHUTTER_RETRY_COUNT) {
			usleep(GPIO_SHUTTER_RETRY_DELAY_US);
		}
	}

	printf("open shutter failed after %u attempts\r\n",
	       GPIO_SHUTTER_RETRY_COUNT);
	if (gpio_shutter_failure_callback != NULL) {
		gpio_shutter_failure_callback();
	}
	return -1;
#else
	/* GPIO disabled: preserve the caller's flow without touching gpiochip0. */
	return 0;
#endif
}

int gpio_shutter_close(void)
{
#if GPIO_SHUTTER_ENABLED
	unsigned int attempt;

	for (attempt = 1; attempt <= GPIO_SHUTTER_RETRY_COUNT; attempt++) {
		if (gpio_shutter_init() == 0) {
			printf("close shutter: P_GPIO(11) low, attempt %u/%u\r\n",
			       attempt, GPIO_SHUTTER_RETRY_COUNT);
			if (gpio_set_value(gpio_shutter_fd,
				GPIO_SHUTTER_CLOSE_VALUE) == 0) {
				__atomic_store_n(&gpio_shutter_state, GPIO_SHUTTER_CLOSED, __ATOMIC_RELEASE);
				return 0;
			}
		}

		__atomic_store_n(&gpio_shutter_state, GPIO_SHUTTER_UNKNOWN, __ATOMIC_RELEASE);
		gpio_close(gpio_shutter_fd);
		gpio_shutter_fd = -1;

		if (attempt < GPIO_SHUTTER_RETRY_COUNT) {
			usleep(GPIO_SHUTTER_RETRY_DELAY_US);
		}
	}

	printf("close shutter failed after %u attempts\r\n",
	       GPIO_SHUTTER_RETRY_COUNT);
	if (gpio_shutter_failure_callback != NULL) {
		gpio_shutter_failure_callback();
	}
	return -1;
#else
	/* GPIO disabled: preserve the caller's flow without touching gpiochip0. */
	return 0;
#endif
}

