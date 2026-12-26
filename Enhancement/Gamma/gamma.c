#include "gamma.h"
#include "gamma_control.h"
#include "gamma_profile.h"
#include "../../Config/config_file.h"
#include "../../Control/Menu/menu.h"

#include <stdio.h>
#include <string.h>

#include "../../Config/hardware_config.h"
#include "../../Pipeline/liveview.h"
#include "vendor_isp.h"

static int g_gamma_ready;
static IQT_GAMMA_PARAM g_gamma_runtime;
static IQT_GAMMA_PARAM g_gamma_saved;
static GAMMA_STATUS g_status;

_Static_assert(IQ_GAMMA_LEN == GAMMA_POINTS, "Unexpected ISP Gamma table size");

static void profile_from_isp(GAMMA_PROFILE *profile, const IQT_GAMMA_PARAM *source)
{
    profile->enable = !!source->gamma.enable;
    profile->manual = source->gamma.mode == IQ_OP_TYPE_MANUAL;
    profile->separate = !!source->gamma.manual_separate_enable;
    memcpy(profile->lut, source->gamma.manual_lut, sizeof(profile->lut));
}

void gamma_config_uploaded(void)
{
    g_status.restart_required = 1;
}

int gamma_curve_status(GAMMA_STATUS *status)
{
    liveview_control_lock();
    int available = g_gamma_ready && liveview_is_running();
    if (available) *status = g_status;
    liveview_control_unlock();
    return available;
}

/* Stage and sync the file before applying. A failed commit restores the
 * previous live preview, leaving the last successfully saved curve intact. */
static const char *edit_locked(int value, int enable, int persist)
{
    if (!g_gamma_ready || !liveview_is_running()) return "GAMMA_FAILED_OR_UNAVAILABLE";
    if (g_status.restart_required) return "GAMMA_RESTART_REQUIRED";
    GAMMA_PROFILE saved;
    profile_from_isp(&saved, &g_gamma_saved);
    GAMMA_PROFILE next = saved;
    next.enable = enable < 0 ? g_status.enabled : enable;
    if (value) gamma_generate(&next, value);

    IQT_GAMMA_PARAM target = g_gamma_saved;
    target.id = g_thermal_pipeline_id;
    target.gamma.enable = next.enable;
    if (value) {
        target.gamma.mode = IQ_OP_TYPE_MANUAL;
        target.gamma.manual_separate_enable = 0;
        memcpy(target.gamma.manual_lut, next.lut, sizeof(next.lut));
    }
    char temporary[512];
    if (persist) {
        const char *error = gamma_profile_stage(THERMAL_ISP_CONFIG_PATH, &saved, &next,
                                                value != 0, temporary, sizeof(temporary));
        if (error) return error;
    }
    if (vendor_isp_set_iq(IQT_ITEM_GAMMA_PARAM, &target) != HD_OK) {
        if (persist) remove(temporary);
        return "GAMMA_APPLY_FAILED";
    }
    if (persist && config_file_commit(temporary, THERMAL_ISP_CONFIG_PATH)) {
        remove(temporary);
        if (vendor_isp_set_iq(IQT_ITEM_GAMMA_PARAM, &g_gamma_runtime) != HD_OK) {
            g_gamma_runtime = target;
            g_status.enabled = next.enable;
            g_status.value = value ? value : g_status.saved_value;
            g_status.restart_required = 1;
            return "GAMMA_RESTORE_FAILED";
        }
        return "GAMMA_CFG_SAVE_FAILED";
    }
    g_gamma_runtime = target;
    g_status.enabled = next.enable;
    g_status.value = value ? value : g_status.saved_value;
    if (persist) {
        g_gamma_saved = target;
        g_status.saved_enabled = g_status.enabled;
        g_status.saved_value = g_status.value;
    }
    return NULL;
}

const char *gamma_edit_curve(const char *text, const char *enable, int persist, GAMMA_STATUS *status)
{
    int value = text && !strcmp(text, "keep") ? 0 : gamma_parse_value(text);
    if (value < 0 || (enable && strcmp(enable, "0") && strcmp(enable, "1")))
        return "GAMMA_INVALID_VALUE";
    liveview_control_lock();
    const char *error = edit_locked(value, enable ? enable[0] - '0' : -1, persist);
    if (!error) *status = g_status;
    liveview_control_unlock();
    return error;
}

HD_RESULT gamma_init_from_isp(void)
{
	IQT_GAMMA_PARAM gamma;
	HD_RESULT ret;

	memset(&gamma, 0, sizeof(gamma));
	gamma.id = g_thermal_pipeline_id;
	ret = vendor_isp_get_iq(IQT_ITEM_GAMMA_PARAM, &gamma);
	if (ret != HD_OK) {
		g_gamma_ready = 0;
		printf("get Gamma from loaded ISP cfg failed=%d, path=%s\n",
		       ret, THERMAL_ISP_CONFIG_PATH);
		return ret;
	}

	GAMMA_PROFILE original;
	profile_from_isp(&original, &gamma);
	g_gamma_runtime = g_gamma_saved = gamma;
	g_status = (GAMMA_STATUS){0};
	g_status.enabled = g_status.saved_enabled = original.enable;
	g_status.value = g_status.saved_value = gamma_identify(&original);
	g_gamma_ready = 1;
	printf("Gamma loaded from ISP cfg: %s, enable=%s\n",
	       THERMAL_ISP_CONFIG_PATH,
	       g_gamma_runtime.gamma.enable ? "on" : "off");
	return HD_OK;
}

void gamma_reset(void)
{
	g_gamma_ready = 0;
	memset(&g_status, 0, sizeof(g_status));
	memset(&g_gamma_saved, 0, sizeof(g_gamma_saved));
	memset(&g_gamma_runtime, 0, sizeof(g_gamma_runtime));
}

static HD_RESULT gamma_set_enabled_impl(int enable)
{
	IQT_GAMMA_PARAM gamma;
	HD_RESULT ret;

	if (!g_gamma_ready) {
		printf("Gamma is unavailable; ISP cfg was not loaded from %s\n",
		       THERMAL_ISP_CONFIG_PATH);
		return HD_ERR_NG;
	}

	gamma = g_gamma_runtime;
	gamma.id = g_thermal_pipeline_id;
	gamma.gamma.enable = enable ? 1 : 0;
	ret = vendor_isp_set_iq(IQT_ITEM_GAMMA_PARAM, &gamma);
	if (ret != HD_OK) {
		printf("set Gamma runtime enable failed=%d\n", ret);
		return ret;
	}

	g_gamma_runtime = gamma;
	g_status.enabled = !!enable;
	printf("Gamma runtime enable=%s; source cfg remains %s\n",
	       g_gamma_runtime.gamma.enable ? "on" : "off",
	       THERMAL_ISP_CONFIG_PATH);
	return HD_OK;
}

int gamma_is_enabled(void)
{
    int enabled;
    liveview_control_lock(); enabled=g_gamma_ready && g_gamma_runtime.gamma.enable;
    liveview_control_unlock(); return enabled;
}

HD_RESULT gamma_set_enabled(int enable)
{
    HD_RESULT ret;
    liveview_control_lock(); ret=gamma_set_enabled_impl(enable); liveview_control_unlock();
    return ret;
}

int gamma_menu_run(void)
{
	int option;
	int value;
	int running = 1;
	int ret = 0;

	if (!g_gamma_ready) {
		printf("Gamma is unavailable; start Liveview with a valid %s first\n",
		       THERMAL_ISP_CONFIG_PATH);
		return -1;
	}

	while (running) {
		printf("----------------------------------------\n");
		printf("Gamma\n");
		printf("1. Gamma on/off\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("ISP cfg: %s\n", THERMAL_ISP_CONFIG_PATH);
		printf("runtime: Gamma=%s\n",
		       gamma_is_enabled() ? "on" : "off");
		printf("Changes apply to the current ISP runtime only.\n");

		option = menu_read_option();
		switch (option) {
		case 1:
			printf("Gamma (0: off, 1: on, runtime: %s)\n",
			       gamma_is_enabled() ? "on" : "off");
			value = menu_read_option();
			if (value == -1 || value == MENU_OPTION_REFRESH) {
				break;
			}
			if (value != 0 && value != 1) {
				printf("Invalid Gamma value, enter 0 or 1\n");
				ret = -1;
				break;
			}
			ret = gamma_set_enabled(value);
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
