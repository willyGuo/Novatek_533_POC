#include "config_internal.h"
#include "../Correction/BPR/bpr.h"
#include "../Correction/FFC/ffc.h"
#include "../Correction/NUC/nuc.h"
#include "../Correction/TDC/tdc.h"
#include "../Pipeline/liveview.h"
#include "../ISP/Pseudo/pseudo.h"

#include <stdio.h>
#include <string.h>


/* Each filter has one saved level, including Off. The RAW thread reads
 * the levels without taking the CFG lock. */
static unsigned temporal_nr_strength = TEMPORAL_NR_DEFAULT;
static unsigned spatial_nr_strength = SPATIAL_NR_DEFAULT;

unsigned app_config_temporal_nr_strength(void)
{
	return __atomic_load_n(&temporal_nr_strength, __ATOMIC_RELAXED);
}

unsigned app_config_spatial_nr_strength(void)
{
	return __atomic_load_n(&spatial_nr_strength, __ATOMIC_RELAXED);
}

static void cfg_apply_noise(const APP_CONFIG_VALUES *config)
{
	__atomic_store_n(&temporal_nr_strength, (unsigned)config->temporal_nr_strength, __ATOMIC_RELAXED);
	__atomic_store_n(&spatial_nr_strength, (unsigned)config->spatial_nr_strength, __ATOMIC_RELAXED);
}

static void cfg_apply_tdc_parameters(const APP_CONFIG_VALUES *config)
{
	tdc_set_parameters(config->tdc_sensor_enable, config->tdc_lens_enable,
	                   config->tdc_sensor_reference_temperature_tenths,
	                   config->tdc_lens_reference_temperature_tenths);
}

int cfg_apply_runtime(const APP_CONFIG_VALUES *config)
{
	int apply_result = 0;

	if (agc_histogram_p1_p99_set_params(&config->histogram_p1_p99) != 0 ||
	    agc_weighted_set_params(&config->weighted) != 0) {
		return -1;
	}

	if (liveview_set_fps(config->fps) != 0) {
		apply_result = -1;
	}
	liveview_set_mirror(config->liveview_mirror);
	cfg_apply_noise(config);
	if (pseudo_set_mode(config->pseudo_color_mode) != 0) apply_result = -1;
	liveview_set_startup_skip_frames(config->startup_skip_frames);

	nuc_set_enabled(config->nuc_correction);

	bpr_set_runtime_enabled(config->runtime_bpr_enable);
	if (bpr_set_enabled(config->bpr_correction) < 0) {
		apply_result = -1;
	}

	ffc_set_shutter_interval_sec(config->shutter_interval_sec);
	liveview_set_shutter_close_wait_ms(config->shutter_close_wait_ms);
	ffc_set_enabled(config->ffc_correction);
    ffc_set_startup_enabled(config->ffc_startup_enable);
    ffc_set_shading_enabled(config->ffc_shading_enable);
	tdc_set_interval_sec(config->tdc_interval_sec);
	cfg_apply_tdc_parameters(config);
	agc_mode_set(config->agc_weighted_enable ? AGC_MODE_WEIGHTED : config->agc_histogram_p1_p99_enable ?
        AGC_MODE_HISTOGRAM_P1_P99 : AGC_MODE_OFF);
	return apply_result;
}

static void app_config_request_agc(void)
{
    agc_mode_request(g_app_config.agc_weighted_enable ? AGC_MODE_WEIGHTED :
        g_app_config.agc_histogram_p1_p99_enable ? AGC_MODE_HISTOGRAM_P1_P99 : AGC_MODE_OFF);
}

/* Persist both mutually exclusive flags as one transaction. */
int app_config_disable_agc(void)
{
    APP_CONFIG_VALUES old_config;
    int ret;

    liveview_control_lock();
    cfg_lock();
    cfg_initialize_from_runtime();
    old_config = g_app_config;
    g_app_config.agc_histogram_p1_p99_enable = 0;
    g_app_config.agc_weighted_enable = 0;
    ret = cfg_save_if_changed(&old_config);
    if (ret == 0)
        app_config_request_agc();
    else
        g_app_config = old_config;
    cfg_unlock();
    liveview_control_unlock();
    return ret;
}

/* The saved preference can differ from runtime, for example when the
 * NUC table was missing at startup. Roll back to the actual state. */
static int save_correction(int is_bpr, const APP_CONFIG_VALUES *previous, OUTPUT_ERROR *error)
{
    if (g_app_config_uploaded) {
        g_app_config = *previous;
        error->code = "CFG_RESTART_REQUIRED";
        return -1;
    }
    int (*apply)(int) = is_bpr ? liveview_set_bpr_enabled : liveview_set_nuc_enabled;
    const int before = is_bpr ? bpr_is_enabled() : nuc_is_enabled();
    const int requested = is_bpr ? g_app_config.bpr_correction : g_app_config.nuc_correction;
    int result = apply(requested);
    if (result < 0) {
        g_app_config = *previous;
        error->code = is_bpr ? "BPR_APPLY_FAILED" : "NUC_APPLY_FAILED";
        printf("%s: CFG unchanged\n", error->code);
        return -1;
    }
    if (cfg_save_if_changed(previous) != 0) {
        g_app_config = *previous;
        error->code = "CORRECTION_CFG_SAVE_FAILED";
        if (!result && before != requested && apply(before) != 0)
            error->code = "CORRECTION_RESTORE_FAILED";
        printf("%s: check Liveview status\n", error->code);
        return -1;
    }
    if (result == 1) app_config_print_restart_required();
    else printf("%s on/off saved and applied\n", is_bpr ? "Static BPR" : "NUC");
    return 0;
}

int app_config_update_text_impl(const char *key, const char *value_text, OUTPUT_ERROR *error)
{
	APP_CONFIG_VALUES old_config;
	int ret;

	if (key == 0) {
		return -1;
	}

	cfg_initialize_from_runtime();
	old_config = g_app_config;
	ret = cfg_store_pair(&g_app_config, key, value_text);
	if (ret != 0) {
		printf("invalid CFG setting %s=%s\n", key, value_text);
		g_app_config = old_config;
		return -1;
	}
    if (agc_weighted_validate_params(&g_app_config.weighted)) {
        printf("Adaptive Gain requires Min <= Max\n");
        g_app_config = old_config;
        return -1;
    }
    const int histogram_setting = cfg_histogram_index(key) >= 0;
    if (histogram_setting &&
        agc_histogram_p1_p99_validate_params(&g_app_config.histogram_p1_p99) != 0) {
        printf("Histogram requires low percentile < high percentile\n");
        g_app_config = old_config;
        return -1;
    }
    const int is_bpr = !strcmp(key, "bpr_correction");
    if (is_bpr || !strcmp(key, "nuc_correction")) {
        return save_correction(is_bpr, &old_config, error);
    }

	/* Probe the panel before persisting a live change. A failed boot may have
	 * fallen back to UVC, so roll back to the actual route, not the old CFG. */
	const int route_change = !strcmp(key, "output_route");
	const int source_change = !strcmp(key, "mipi_source");
	const int switching = source_change || route_change;
	if (switching && g_app_config_uploaded) {
		g_app_config = old_config;
		error->code = "OUTPUT_CFG_RESTART_REQUIRED";
		printf("Reload the uploaded CFG before changing video output\n");
		return -1;
	}
	const int previous_route = switching ? liveview_get_output_route() : LIVEVIEW_OUTPUT_UVC;
	/* Changing the image must not retry a failed DSI route during UVC fallback. */
	const int next_route = route_change ? g_app_config.output_route : previous_route;
	if (switching && liveview_set_output_route(next_route, g_app_config.mipi_source, error) != 0) {
		g_app_config = old_config;
		return -1;
	}
	if (cfg_save_if_changed(&old_config) != 0) {
		g_app_config = old_config;
		if (switching) {
			if (liveview_set_output_route(previous_route, old_config.mipi_source, error) != 0) {
				error->code = "OUTPUT_CFG_RESTORE_FAILED";
				printf("Output rollback failed. Check Liveview Status.\n");
			} else {
				error->code = "OUTPUT_CFG_SAVE_FAILED";
			}
		}
		return -1;
	}
	if (switching) {
		/* A failed panel switch or CFG save must keep the old pattern. */
		if (source_change) liveview_clear_test_pattern();
		printf("Saved output: %s, MIPI source=%d\n",
		       output_names[g_app_config.output_route], g_app_config.mipi_source);
		return 0;
	}

    if (!strcmp(key, "tdc_sensor_enable") || !strcmp(key, "tdc_lens_enable") ||
               !strcmp(key, "tdc_sensor_reference_temperature_c") ||
               !strcmp(key, "tdc_lens_reference_temperature_c")) {
        cfg_apply_tdc_parameters(&g_app_config);
        printf("TDC setting saved. Applies after the background update.\n");
    } else if (strcmp(key, "ffc_correction") == 0) {
        ret = liveview_set_ffc_enabled(g_app_config.ffc_correction);
        if (ret < 0) { printf("FFC CFG saved; runtime apply failed\n"); return ret; }
        if (ret == 1) app_config_print_restart_required();
        else if (ret == 2) printf("FFC enable saved; calibration queued before compensation\n");
        else printf("FFC on/off saved and applied\n");
    } else if (strcmp(key, "ffc_startup_enable") == 0) {
        printf("Startup FFC saved; applies on next Liveview Start/Restart\n");
    } else if (!strcmp(key, "shutter_interval_sec") || !strcmp(key, "ffc_interval_sec")) {
        ret = liveview_set_shutter_interval_sec(g_app_config.shutter_interval_sec);
        if (ret < 0) return ret;
        if (ret == 1) app_config_print_restart_required();
        else printf("Shutter interval saved and applied; 0 disables periodic calibration\n");
    } else if (!strcmp(key, "shutter_close_wait_ms")) {
        ret = liveview_apply_shutter_close_wait_ms(g_app_config.shutter_close_wait_ms);
        if (ret < 0) return ret;
        if (ret == 1) app_config_print_restart_required();
        else printf("Shutter wait saved; applies to next calibration\n");
    } else if (strcmp(key, "ffc_shading_enable") == 0) {
        ffc_set_shading_enabled(g_app_config.ffc_shading_enable);
        printf("FFC shading saved; next FFC output uses valid compatible table (FFC and NUC required)\n");
    } else if (!strcmp(key, "runtime_bpr_enable")) {
        liveview_set_runtime_bpr_enabled(g_app_config.runtime_bpr_enable);
        printf("Runtime BPR saved: %s\n", g_app_config.runtime_bpr_enable ?
            "on (detect and repair on next FFC)" : "off (dynamic points cleared)");
    } else if (histogram_setting) {
		ret = agc_histogram_p1_p99_set_params(
			&g_app_config.histogram_p1_p99);
		if (ret != 0) return ret;
		printf("Histogram parameters saved; apply on next Histogram frame (no restart)\n");
	} else if (strcmp(key, "agc_histogram_p1_p99_enable") == 0 ||
        strcmp(key, "agc_weighted_enable") == 0) {
        app_config_request_agc();
    } else if (strncmp(key, "agc_weighted_", 13) == 0) {
        if (agc_weighted_set_params(&g_app_config.weighted)) return -1;
        printf("Weighted parameters saved; apply on next Weighted frame\n");
    } else if (!strcmp(key, "temporal_nr_strength") || !strcmp(key, "spatial_nr_strength")) {
        const int spatial = !strcmp(key, "spatial_nr_strength");
        cfg_apply_noise(&g_app_config);
        printf("%s saved as %s. Applies on the next frame.\n", spatial ? "Spatial NR" : "Temporal_NR",
               noise_level_names[spatial ? g_app_config.spatial_nr_strength : g_app_config.temporal_nr_strength]);
    } else if (strcmp(key, "pseudo_color_mode") == 0) {
        ret = pseudo_request_mode(g_app_config.pseudo_color_mode);
        if (ret != 0) return ret;
        printf("Pseudo color saved; applies on next display frame (no restart)\n");
    } else {
        app_config_print_restart_required();
    }
	return 0;
}
