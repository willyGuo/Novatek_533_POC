#include "app.h"

#include "Driver/SPI/spi.h"
#include "Driver/I2C/i2c.h"
#include "Pipeline/menu.h"
#include "Pipeline/liveview.h"
#include "Pipeline/command/virtual_com.h"

static const char g_app_version[] = "v4.0.4";

const char *app_get_version(void)
{
	return g_app_version;
}

int app_init(void)
{
	// if (spi5_1_init() != 0) {
	// 	return -1;
	// }
	// if (spi3_1_init() != 0) {
	// 	return -1;
	// }
	// if (spi1_3_init() != 0) {
	// 	return -1;
	// }

	// if (I2C_0_Init() != 0) {
	// 	spi5_1_deinit();
	// 	spi3_1_deinit();
	// 	spi1_3_deinit();
	// 	return -1;
	// }

	if (I2C_0_Init() != 0) {
		return -1;
	}

	if (liveview_init() != 0) {
		I2C_0_Deinit();
		return -1;
	}

    if (virtual_com_start() != 0) {
        liveview_deinit(); I2C_0_Deinit(); return -1;
    }
	if (liveview_start() != 0) {
        virtual_com_stop();
		liveview_deinit();
		I2C_0_Deinit();
		return -1;
	}

	return 0;
}

int app_run(void)
{
	return menu_run();
}

void app_deinit(void)
{
    virtual_com_stop();
	liveview_deinit();
	I2C_0_Deinit();
}
