#include <assert.h>
#include "Device/Shutter/shutter.h"
#include "Driver/GPIO/gpio_control.h"

static int opens, closes, failures, fail_close, output;

int gpio_open_output(unsigned int line, int initial_value)
{
    assert(line == P_GPIO(11) && initial_value == 1);
    assert(opens == closes);
    output = initial_value;
    return ++opens;
}

int gpio_set_value(int fd, int value)
{
    assert(fd == opens && opens == closes + 1);
    if (value == 0 && fail_close > 0) {
        --fail_close;
        return -1;
    }
    output = value;
    return 0;
}

void gpio_close(int fd)
{
    assert(fd == opens && opens == closes + 1);
    ++closes;
}

static void failed(void)
{
    assert(gpio_shutter_get_state() == GPIO_SHUTTER_UNKNOWN);
    ++failures;
}

int main(void)
{
    assert(gpio_shutter_get_state() == GPIO_SHUTTER_UNKNOWN);
    gpio_shutter_set_failure_callback(failed);
    /* Repeated commands must reuse the initialized GPIO line. */
    assert(gpio_shutter_open() == 0 && gpio_shutter_open() == 0);
    assert(opens == 1 && output == 1 && gpio_shutter_get_state() == GPIO_SHUTTER_OPEN);

    fail_close = 1;
    assert(gpio_shutter_close() == 0);
    assert(opens == 2 && closes == 1 && failures == 0);
    assert(output == 0 && gpio_shutter_get_state() == GPIO_SHUTTER_CLOSED);
    assert(gpio_shutter_open() == 0 && output == 1);

    fail_close = 3;
    assert(gpio_shutter_close() == -1);
    assert(opens == 4 && closes == 4 && failures == 1);
    assert(gpio_shutter_get_state() == GPIO_SHUTTER_UNKNOWN);
    assert(gpio_shutter_open() == 0 && gpio_shutter_get_state() == GPIO_SHUTTER_OPEN);
    assert(opens == 5 && output == 1 && failures == 1);
    return 0;
}
