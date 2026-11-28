#ifndef GPIO_CONTROL_H
#define GPIO_CONTROL_H

#define P_GPIO(pin) ((pin) + 0x60)		// 533: +0x60 ; 539: +0x20

typedef void (*GPIO_SHUTTER_FAILURE_CALLBACK)(void);

typedef enum {
	GPIO_SHUTTER_UNKNOWN,
	GPIO_SHUTTER_OPEN,
	GPIO_SHUTTER_CLOSED
} GPIO_SHUTTER_STATE;

int gpio_open_output(unsigned int line, int initial_value);
int gpio_set_value(int line_fd, int value);
void gpio_close(int line_fd);

void gpio_shutter_set_failure_callback(
	GPIO_SHUTTER_FAILURE_CALLBACK callback);
int gpio_shutter_init(void);
int gpio_shutter_open(void);
int gpio_shutter_close(void);
/* Last successfully commanded GPIO output. This is not position sensor feedback. */
GPIO_SHUTTER_STATE gpio_shutter_get_state(void);

#endif
