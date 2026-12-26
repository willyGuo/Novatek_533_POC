#include "menu.h"

#include <stdio.h>
#include <string.h>

#include "../../Config/app_config.h"

#include "../API/application_command.h"
#include "../VirtualCOM/virtual_com.h"
#include "../../Pipeline/liveview.h"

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

void sensor_menu_run(void)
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
