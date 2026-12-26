#include "menu.h"

#include <stdio.h>
#include <string.h>

#include "../../Correction/BPR/bpr.h"
#include "../../Correction/FFC/ffc.h"
#include "../../Correction/NUC/nuc.h"
#include "../../Correction/TDC/tdc.h"
#include "../../Config/app_config.h"
#include "../../Enhancement/AGC/agc_mode.h"
#include "isp_menu.h"
#include "../../app.h"
#include "../API/application_command.h"
#include "../VirtualCOM/virtual_com.h"
#include "../../Pipeline/liveview.h"

static int bpr_menu_run(void)
{
	int ret = 0;
	for (;;) {
		printf("----------------------------------------\n");
		printf("BPR menu\n");
		printf("1. Reload BPR table\n");
		printf("0. Back\n");
		printf("Static BPR=%s, Runtime BPR=%s (CFG Setting -> BPR setting)\n",
		       bpr_is_enabled() ? "on" : "off", bpr_runtime_is_enabled() ? "on" : "off");
		switch (menu_read_option()) {
		case 1:
			liveview_control_lock();
			if (!liveview_is_running() || liveview_remote_capture_busy() || virtual_com_upload_busy()) {
				printf("BPR table reload unavailable: Liveview is stopped or busy\n");
				ret = -1;
			} else {
				ret = liveview_reload_uploaded_table(1);
				if (ret)
					printf("BPR table reload failed, keeping current table\n");
			}
			liveview_control_unlock();
			break;
		case 0:
		case -1:
			return ret;
		case MENU_OPTION_REFRESH:
			break;
		default:
			printf("Invalid option\n");
			break;
		}
	}
}

int menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
		printf("----------------------------------------\n");
		printf("Tiffany Thermal Firmware %s\n", app_get_version());
		printf("1. Liveview\n");
		printf("2. CFG Setting\n");
		printf("3. BPR\n");
		printf("4. NUC\n");
		printf("5. FFC\n");
		printf("6. TDC\n");
		printf("7. AGC\n");
		printf("8. ISP\n");
		printf("9. Lynred Sensor (GSK, GFID, TINT, CINT)\n");
		printf("q. Quit\n");
		printf("----------------------------------------\n");

		option = menu_read_option();
		switch (option) {
		case 1:
			ret = liveview_menu_run();
			break;

		case 2:
			ret = app_config_menu_run();
			break;

		case 3:
			ret = bpr_menu_run();
			break;

		case 4:
			ret = nuc_menu_run();
			break;

		case 5:
			ret = ffc_menu_run();
			break;

		case 6:
			ret = tdc_menu_run();
			break;

		case 7:
			ret = agc_menu_run();
			break;

		case 8:
			ret = isp_menu_run();
			break;

		case 9:
			sensor_menu_run();
			break;

		case MENU_OPTION_REFRESH:
			break;

		case -1:
			running = 0;
			break;

		default:
			printf("Invalid option\n");
			break;
		}
	}

	return ret;
}
