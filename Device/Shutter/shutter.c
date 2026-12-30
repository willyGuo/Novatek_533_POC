#include "shutter.h"
#include "../../Driver/GPIO/gpio_control.h"
#include <stdio.h>
#include <unistd.h>
#define GPIO_SHUTTER_ENABLED 1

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

static int gpio_shutter_init(void)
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
