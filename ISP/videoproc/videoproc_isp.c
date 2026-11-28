#include "videoproc_isp.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>

#include "../../Config/app_config.h"
#include "../../Enhancement/Gamma/gamma.h"
#include "../../Pipeline/liveview.h"
#include "../Pseudo/pseudo.h"

#define MENU_OPTION_REFRESH (-2)

typedef struct {

	int liveview_mirror;
	int pseudo_color_mode;
} VIDEOPROC_ISP_SETTINGS;

static int videoproc_isp_read_option(void)
{
	char buf[32];
	char *end;
	unsigned long value;

	printf(">> ");
	if (fgets(buf, sizeof(buf), stdin) == NULL) {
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

static int videoproc_isp_load_pending(VIDEOPROC_ISP_SETTINGS *pending)
{
	if (pending == NULL ||
	    app_config_get_int("liveview_mirror",
			       &pending->liveview_mirror) != 0 ||
	    app_config_get_int("pseudo_color_mode",
			       &pending->pseudo_color_mode) != 0) {
		printf("read pending VideoProc / ISP CFG fail\n");
		return -1;
	}

	return 0;
}

static int videoproc_isp_prompt_bool(const char *label, const char *key,
				     int current)
{
	int value;

	printf("%s (0: off, 1: on, pending CFG: %s)\n",
	       label, current ? "on" : "off");
	value = videoproc_isp_read_option();
	if (value == -1 || value == MENU_OPTION_REFRESH) {
		return 0;
	}
	if (value != 0 && value != 1) {
		printf("Invalid %s, enter 0 or 1; keep pending CFG %s\n",
		       label, current ? "on" : "off");
		return -1;
	}

	return app_config_update_int(key, value);
}

static int videoproc_isp_prompt_pseudo_color(int current)
{
	int value;

	printf("0: Black/White, 1: White/Black, 2: Color (Jet), 3: Iron\n");
	printf("Pseudo color mode (pending CFG: %s)\n",
	       pseudo_mode_name(current));
	value = videoproc_isp_read_option();
	if (value == -1 || value == MENU_OPTION_REFRESH) {
		return 0;
	}
	if (value < 0 || value > 3) {
		printf("Invalid Pseudo color mode, enter 0 to 3; keep pending CFG %s\n",
		       pseudo_mode_name(current));
		return -1;
	}

	return app_config_update_int("pseudo_color_mode", value);
}

int videoproc_isp_menu_run(void)
{
	VIDEOPROC_ISP_SETTINGS pending;
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
		if (videoproc_isp_load_pending(&pending) != 0) {
			return -1;
		}
		printf("----------------------------------------\n");
		printf("VideoProc / ISP setting\n");
		printf("1. Gamma on/off\n");
		printf("2. Horizontal mirror on/off\n");
		printf("3. Pseudo color mode\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");

		printf("Horizontal mirror: runtime=%s, pending CFG=%s\n",
		       liveview_get_mirror() ? "on" : "off",
		       pending.liveview_mirror ? "on" : "off");
		printf("Pseudo color: runtime=%s, pending CFG=%s\n",
		       pseudo_mode_name(pseudo_get_mode()),
		       pseudo_mode_name(pending.pseudo_color_mode));

		option = videoproc_isp_read_option();
		switch (option) {
		case 1:
			ret = gamma_menu_run();
			break;

		case 2:
			ret = videoproc_isp_prompt_bool(
				"Horizontal mirror", "liveview_mirror",
				pending.liveview_mirror);
			break;

		case 3:
			ret = videoproc_isp_prompt_pseudo_color(
				pending.pseudo_color_mode);
			break;

		case 0:
		case -1:
			running = 0;
			break;

		case MENU_OPTION_REFRESH:
			break;

		default:
			printf("Invalid option\n");
			break;
		}
	}

	return ret;
}
