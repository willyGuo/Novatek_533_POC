#include "menu.h"

#include <stdio.h>
#include <string.h>

#include "../Correction/BPR/bpr.h"
#include "../Correction/FFC/ffc.h"
#include "../Correction/NUC/nuc.h"
#include "../Correction/TDC/tdc.h"
#include "../Config/app_config.h"
#include "../Enhancement/AGC/agc_mode.h"
#include "../ISP/menu.h"
#include "../app.h"
#include "command/application_command.h"
#include "command/virtual_com.h"
#include "liveview.h"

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

static int sensor_read_line(const char *prompt, char *line, size_t size)
{
	fputs(prompt, stdout);
	fflush(stdout);
	if (!fgets(line, size, stdin))
		return -1;

	size_t length = strlen(line);
	if (length > 0 && line[length - 1] == '\n') {
		line[--length] = '\0';
		if (length > 0 && line[length - 1] == '\r')
			line[length - 1] = '\0';
	} else if (!feof(stdin)) {
		int ch;
		do {
			ch = getchar();
		} while (ch != '\n' && ch != EOF);
		line[0] = '\0';
	}
	return 0;
}

static void sensor_menu_run(void)
{
	char line[32], prompt[96];
	ATTO_SENSOR_FIELD field = ATTO_GSK;
	uint16_t value;

	for (;;) {
		const ATTO_SENSOR_SPEC *spec = &atto_sensor_specs[field];
		printf("\nLynred Sensor (1: GSK, 2: GFID, 3: TINT, 4: CINT)\n"
		       "%s (r: Read, w: Write once, s: Write and save to CFG, q: Back)\n", spec->label);
		if (sensor_read_line(">> ", line, sizeof(line)) || !strcmp(line, "q") || !strcmp(line, "Q"))
			return;
		if (line[0] >= '1' && line[0] < '1' + ATTO_SENSOR_COUNT && !line[1]) {
			field = line[0] - '1';
			continue;
		}

		if (!strcmp(line, "r") || !strcmp(line, "R")) {
			if (liveview_read_sensor(field, &value)) {
				printf("%s read failed\n", spec->label);
				continue;
			}
		} else if (!strcmp(line, "w") || !strcmp(line, "W") || !strcmp(line, "s") || !strcmp(line, "S")) {
			int persist = line[0] == 's' || line[0] == 'S';
			snprintf(prompt, sizeof(prompt), "%s (%04X-%04X%s) = 0x", spec->label,
			         (unsigned)spec->minimum, atto_sensor_max(field, LIVEVIEW_CAPTURE_FPS),
			         field == ATTO_CINT ? ", 0..5 = 1..6 pF" : "");
			if (sensor_read_line(prompt, line, sizeof(line)))
				return;
			if (parse_sensor_hex(line, field, LIVEVIEW_CAPTURE_FPS, &value)) {
				printf("Invalid %s value\n", spec->label);
				continue;
			}
			const char *error = app_config_set_sensor(field, value, persist);
			if (error) {
				printf("%s: %s\n", spec->label, error);
				continue;
			}
			if (persist)
				puts("Saved to CFG");
		} else {
			puts("Invalid option");
			continue;
		}

		printf("%s = 0x%04X\n", spec->label, (unsigned)value);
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
