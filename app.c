#include "app.h"

#include "Driver/I2C/i2c.h"
#include "Correction/NUC/nuc_files.h"
#include "Control/Menu/menu.h"
#include "Pipeline/liveview.h"
#include "Control/VirtualCOM/virtual_com.h"

static const char g_app_version[] = "v4.4.17";

const char *app_get_version(void)
{
	return g_app_version;
}

int app_init(void)
{
	if (nuc_recover_pending_tables() != 0)
		return -1;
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
