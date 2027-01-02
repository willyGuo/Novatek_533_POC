#include "app.h"

#include "Device/CPLD/cpld.h"
#include "Driver/I2C/i2c.h"
#include "Correction/NUC/nuc_files.h"
#include "Control/Menu/menu.h"
#include "Pipeline/liveview.h"
#include "Control/VirtualCOM/virtual_com.h"

static const char g_app_version[] = "v4.7.2";

const char *app_get_version(void)
{
	return g_app_version;
}

int app_init(void)
{
	/* Hold the bridge in reset even in UVC Only. DSI retries a missing GPIO. */
	(void)cpld_init();
	if (nuc_recover_pending_tables() != 0 || I2C_0_Init() != 0)
		goto fail_cpld;
	if (liveview_init() != 0)
		goto fail_i2c;
	if (virtual_com_start() != 0)
		goto fail_liveview;
	if (liveview_start() != 0) {
		virtual_com_stop();
		goto fail_liveview;
	}
	return 0;

fail_liveview:
	liveview_deinit();
fail_i2c:
	I2C_0_Deinit();
fail_cpld:
	cpld_deinit();
	return -1;
}

int app_run(void)
{
	return menu_run();
}

void app_deinit(void)
{
	virtual_com_stop();
	liveview_deinit();
	cpld_deinit();
	I2C_0_Deinit();
}
