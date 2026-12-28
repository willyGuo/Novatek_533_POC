/**
	@brief Thermal camera liveview control.

	@file liveview_control.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "../../Pipeline/liveview.h"
#include "../../Pipeline/Export/export_status.h"
#include "../../Enhancement/AGC/agc_mode.h"
#include <stdio.h>
#include "../../ISP/Pseudo/pseudo.h"
#include "../../Correction/FFC/ffc.h"
#include "../../Correction/NUC/nuc.h"
#include "../../Enhancement/Gamma/gamma.h"
#include "../../Device/Shutter/shutter.h"
#include "../../Pipeline/Output/output_route.h"
#include "../../Pipeline/Processing/test_pattern.h"

int liveview_remote_status(char *out,size_t capacity)
{
    liveview_control_lock();
    const int running = liveview_is_running();
    RAW_EXPORT_STATUS raw = raw_export_status();
    GPIO_SHUTTER_STATE shutter_state = gpio_shutter_get_state();
    const char *shutter = shutter_state == GPIO_SHUTTER_OPEN ? "open" :
        shutter_state == GPIO_SHUTTER_CLOSED ? "closed" : "unknown";
    OUTPUT_ROUTE_STATUS display = output_route_status();
    int n=snprintf(out,capacity,"{\"ok\":true,\"liveview\":%s,\"fps\":%u,\"liveview_mirror\":%d,\"pseudo_color_mode\":%d,\"agc\":\"%s\",\"gamma\":%s,\"ffc\":%s,\"ffc_ready\":%s,\"capture_busy\":%s,"
        "\"output_route_active\":%d,\"dsi_submitted\":%u,\"dsi_dropped\":%u,\"dsi_error\":%d,\"test_pattern\":%u,"
        "\"nuc_active\":%s,\"nuc_table_loaded\":%s,\"nuc_phase\":%d,"
        "\"recording\":%s,\"shutter\":\"%s\",\"shutter_calibrating\":%s,\"saved\":%llu,\"skipped\":%llu,\"target\":%llu,\"reason\":\"%s\"}",
        running?"true":"false",liveview_get_fps(),liveview_get_mirror(),pseudo_get_mode(),agc_mode_name(agc_mode_get()),gamma_is_enabled()?"true":"false",ffc_is_enabled()?"true":"false",
        ffc_table_is_ready()?"true":"false",raw.capture_busy?"true":"false",
        display.route,display.submitted,display.dropped,display.error,display_test_pattern_get(),
        running && nuc_is_enabled() && !liveview_manual_calibration_busy()?"true":"false",
        running && nuc_table_is_loaded()?"true":"false",nuc_calibration_phase(),
        raw.active?"true":"false",shutter,
        liveview_shutter_calibrating()?"true":"false",
        raw.saved,raw.skipped,raw.target_frames,
        raw.reason);
    liveview_control_unlock();
    return n<0 || (size_t)n>=capacity ? -1 : 0;
}

int liveview_remote_shutter(int open)
{
    int ret;
    liveview_control_lock();
    ret = liveview_is_running() ? liveview_manual_shutter_command(open) : -1;
    liveview_control_unlock();
    return ret;
}

const char *liveview_remote_test_pattern(unsigned pattern)
{
    if (pattern > LIVEVIEW_TEST_PATTERN_MAX) return "INVALID_TEST_PATTERN";
    liveview_control_lock();
    if (!liveview_is_running()) {
        liveview_control_unlock();
        return "LIVEVIEW_REQUIRED";
    }
    HD_RESULT ret = display_test_pattern_set(pattern);
    liveview_control_unlock();
    if (ret == HD_OK) return NULL;
    printf("Display test pattern %u failed=%d\n", pattern, ret);
    return "TEST_PATTERN_FAILED";
}

int liveview_remote_gamma(int enabled)
{
    int ret;
    liveview_control_lock();
    ret = liveview_is_running() ? gamma_set_enabled(enabled) : -1;
    liveview_control_unlock();
    return ret;
}

int liveview_read_sensor(ATTO_SENSOR_FIELD field, uint16_t *value)
{
    liveview_control_lock();
    int result = atto_sensor_read(field, value);
    liveview_control_unlock();
    return result;
}

int liveview_write_sensor(ATTO_SENSOR_FIELD field, uint16_t value)
{
    int result = -1;

    liveview_control_lock();
    if (!liveview_manual_calibration_busy())
        result = atto_sensor_write(field, value, LIVEVIEW_CAPTURE_FPS);
    liveview_control_unlock();
    return result;
}
