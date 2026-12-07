#include "menu.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../Correction/BPR/bpr.h"
#include "../Correction/FFC/ffc.h"
#include "../Correction/NUC/nuc.h"
#include "../Correction/TDC/tdc.h"
#include "../Config/app_config.h"
#include "../Device/FOS/fos.h"
#include "../Enhancement/AGC/agc_mode.h"
#include "../ISP/menu.h"
#include "../app.h"
#include "command/application_command.h"
#include "liveview.h"

#define MENU_OPTION_REFRESH (-2)

static int menu_read_option(void)
{
	char buf[32];
	char *end;
	unsigned long value;

	printf(">> ");
	if (fgets(buf, sizeof(buf), stdin) == 0) {
		return -1;
	}

	if (buf[0] == 'q' || buf[0] == 'Q') {
		return -1;
	}

	value = strtoul(buf, &end, 0);
	if (end == buf) {
		if (buf[0] != '\n' && buf[0] != '\r') {
			printf("Invalid option\n");
		}
		return MENU_OPTION_REFRESH;
	}
	while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') {
		end++;
	}
	if (*end != '\0' || value > INT_MAX) {
		printf("Invalid option\n");
		return MENU_OPTION_REFRESH;
	}

	return (int)value;
}

static int gsk_read_line(const char *prompt, char *line, size_t size)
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

static void gsk_menu_run(void)
{
	char line[32];
	uint16_t value;

	while (gsk_read_line("\nLynred GSK (r: Read, w: Write, q: Back)\n>> ",
			      line, sizeof(line)) == 0) {
		if (!strcmp(line, "q") || !strcmp(line, "Q"))
			return;

		if (!strcmp(line, "r") || !strcmp(line, "R")) {
			if (liveview_read_gsk(&value)) {
				puts("GSK read failed");
				continue;
			}
		} else if (!strcmp(line, "w") || !strcmp(line, "W")) {
			if (gsk_read_line("GSK (0000-03FF) = 0x", line, sizeof(line)))
				return;
			if (parse_gsk_hex(line, &value)) {
				puts("Invalid GSK value (expected 0000-03FF)");
				continue;
			}
			if (liveview_write_gsk(value)) {
				puts("GSK write or readback failed");
				continue;
			}
		} else {
			puts("Invalid option");
			continue;
		}

		printf("GSK = 0x%04X\n", (unsigned)value);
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
		printf("8. FOS\n");
		printf("9. ISP\n");
		printf("10. Lynred GSK\n");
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
			ret = fos_menu_run();
			break;

		case 9:
			ret = isp_menu_run();
			break;

		case 10:
			gsk_menu_run();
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
