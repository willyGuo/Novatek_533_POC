#ifndef GPIO_CONTROL_H
#define GPIO_CONTROL_H

#define P_GPIO(pin) ((pin) + 0x60)		// 533: +0x60 ; 539: +0x20
#define L_GPIO(pin) ((pin) + 0xA0)		// NT533

int gpio_open_output(unsigned int line, int initial_value);
int gpio_set_value(int line_fd, int value);
void gpio_close(int line_fd);

#endif
