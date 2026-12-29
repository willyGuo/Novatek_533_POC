#include "config_internal.h"
#include "../Correction/BPR/bpr.h"
#include "../Correction/FFC/ffc.h"
#include "../Correction/NUC/nuc.h"
#include "../Correction/TDC/tdc.h"
#include "../Pipeline/liveview.h"
#include "../ISP/Pseudo/pseudo.h"

#include <string.h>


void cfg_reset_sensor_overrides(APP_CONFIG_VALUES *config)
{
	for (unsigned i = 0; i < ATTO_SENSOR_COUNT; ++i)
		config->sensor[i] = SENSOR_OVERRIDE_OFF;
}

static void cfg_output_defaults(APP_CONFIG_VALUES *config)
{
    config->output_route = LIVEVIEW_OUTPUT_UVC;
    config->mipi_source = LIVEVIEW_MIPI_VIDEO;
}

void cfg_initialize_from_runtime(void)
{
	if (g_app_config.initialized) {
		return;
	}

	memset(&g_app_config, 0, sizeof(g_app_config));
	cfg_reset_sensor_overrides(&g_app_config);
	g_app_config.fps = liveview_get_fps();
	cfg_output_defaults(&g_app_config);
	g_app_config.liveview_mirror = liveview_get_mirror();
	g_app_config.pseudo_color_mode = pseudo_get_mode();
	g_app_config.temporal_nr_strength = (int)app_config_temporal_nr_strength();
	g_app_config.spatial_nr_strength = (int)app_config_spatial_nr_strength();
	g_app_config.startup_skip_frames =
		liveview_get_startup_skip_frames();
	g_app_config.nuc_correction = nuc_is_enabled();
	g_app_config.bpr_correction = bpr_is_enabled();
	g_app_config.runtime_bpr_enable = bpr_runtime_is_enabled();
	g_app_config.ffc_correction = ffc_is_enabled();
    g_app_config.ffc_startup_enable = ffc_is_startup_enabled();
    g_app_config.ffc_shading_enable = ffc_is_shading_enabled();
	g_app_config.shutter_interval_sec =
		ffc_get_shutter_interval_sec();
	g_app_config.shutter_close_wait_ms =
		liveview_get_shutter_close_wait_ms();
	g_app_config.tdc_interval_sec = tdc_get_interval_sec();
	g_app_config.tdc_sensor_reference_temperature_tenths = TDC_DEFAULT_REFERENCE_TEMPERATURE_TENTHS;
	g_app_config.tdc_lens_reference_temperature_tenths = TDC_DEFAULT_REFERENCE_TEMPERATURE_TENTHS;
	g_app_config.agc_histogram_p1_p99_enable =
		agc_histogram_p1_p99_is_enabled();
	agc_histogram_p1_p99_get_params(&g_app_config.histogram_p1_p99);
	g_app_config.agc_weighted_enable = agc_weighted_is_enabled();
	agc_weighted_get_params(&g_app_config.weighted);
	g_app_config.initialized = 1;
}

/* Missing keys in a pre-upgrade profile retain the established boot behavior. */
void cfg_profile_defaults(APP_CONFIG_VALUES *config)
{
    config->temporal_nr_strength = TEMPORAL_NR_DEFAULT;
    config->spatial_nr_strength = SPATIAL_NR_OFF;
    cfg_output_defaults(config);
    config->runtime_bpr_enable = 1;
}
