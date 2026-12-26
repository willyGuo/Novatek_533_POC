#ifndef DEVICE_SHUTTER_SHUTTER_H
#define DEVICE_SHUTTER_SHUTTER_H

typedef void (*GPIO_SHUTTER_FAILURE_CALLBACK)(void);

typedef enum {
	GPIO_SHUTTER_UNKNOWN,
	GPIO_SHUTTER_OPEN,
	GPIO_SHUTTER_CLOSED
} GPIO_SHUTTER_STATE;

void gpio_shutter_set_failure_callback(
	GPIO_SHUTTER_FAILURE_CALLBACK callback);
int gpio_shutter_init(void);
int gpio_shutter_open(void);
int gpio_shutter_close(void);
/* Last successfully commanded GPIO output. This is not position sensor feedback. */
GPIO_SHUTTER_STATE gpio_shutter_get_state(void);

#endif
