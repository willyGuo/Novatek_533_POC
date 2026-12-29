#include "menu.h"
#include "videoproc_menu.h"
#include "../../Config/config_view.h"
#include "../../Correction/BPR/bpr.h"
#include "../../Correction/FFC/ffc.h"
#include "../../Correction/NUC/nuc.h"
#include "../../Correction/TDC/tdc.h"
#include "../../Pipeline/liveview.h"
#include "../../ISP/Pseudo/pseudo.h"

#include <limits.h>
#include <stdio.h>
#include <string.h>


static int app_config_show_file(void)
{
    APP_CONFIG_VALUES view=cfg_snapshot();


	printf("============================================================\n");
	printf("Current CFG\n");
	printf("Path : %s\n", app_config_path());
	printf("============================================================\n");

	printf("\n[Liveview]\n");
	printf("1. %-31s = %u fps\n", "fps", view.fps);
	printf("2. %-31s = %u frames\n", "startup_skip_frames",
	       view.startup_skip_frames);

	printf("3. %-31s = %d (%s)\n", "liveview_mirror",
	       view.liveview_mirror,
	       view.liveview_mirror ? "on" : "off");

	printf("4. %-31s = %d (%s)\n", "pseudo_color_mode",
	       view.pseudo_color_mode, pseudo_mode_name(view.pseudo_color_mode));
	printf("5. %-31s = %d (%s)\n", "temporal_nr_strength",
	       view.temporal_nr_strength, noise_level_names[view.temporal_nr_strength]);
	printf("6. %-31s = %d (%s)\n", "output_route", view.output_route, output_names[view.output_route]);
	printf("   mipi_source=%d\n", view.mipi_source);
	printf("7. %-31s = %d (%s)\n", "spatial_nr_strength",
	       view.spatial_nr_strength, noise_level_names[view.spatial_nr_strength]);
	printf("\n[BPR]\n");
	printf("1. %-31s = %d (%s)\n", "bpr_correction",
	       view.bpr_correction,
	       view.bpr_correction ? "on" : "off");
	printf("2. %-31s = %d (%s)\n", "runtime_bpr_enable",
	       view.runtime_bpr_enable, view.runtime_bpr_enable ? "on" : "off");

	printf("\n[Shutter / FFC]\n");
	printf("1. %-31s = %d (%s)\n", "ffc_correction",
	       view.ffc_correction,
	       view.ffc_correction ? "on" : "off");
	printf("2. %-31s = %u sec\n", "shutter_interval_sec",
	       view.shutter_interval_sec);
	printf("3. %-31s = %u ms\n", "shutter_close_wait_ms",
	       view.shutter_close_wait_ms);

    printf("5. ffc_startup_enable=%d\n", view.ffc_startup_enable);
    printf("4. ffc_shading_enable=%d (table=%s, applied=%s)\n", view.ffc_shading_enable,
        ffc_shading_is_ready() ? "ready" : "not ready",
        ffc_shading_is_active() ? "yes" : "no");
	printf("\n[NUC]\n");
	printf("1. %-31s = %d (%s)\n", "nuc_correction",
	       view.nuc_correction,
	       view.nuc_correction ? "on" : "off");

	printf("\n[TDC]\n");
	printf("1. %-31s = %d (%s)\n", "tdc_sensor_enable",
	       view.tdc_sensor_enable, view.tdc_sensor_enable ? "on" : "off");
	printf("2. %-31s = %d (%s)\n", "tdc_lens_enable",
	       view.tdc_lens_enable, view.tdc_lens_enable ? "on" : "off");
	printf("3. %-31s = %u sec\n", "tdc_interval_sec",
	       view.tdc_interval_sec);
	printf("4. %-31s = %.1f C\n", "tdc_sensor_reference_temperature_c",
	       view.tdc_sensor_reference_temperature_tenths / 10.0);
	printf("5. %-31s = %.1f C\n", "tdc_lens_reference_temperature_c",
	       view.tdc_lens_reference_temperature_tenths / 10.0);

	printf("\n[AGC]\n");
    for (unsigned i=1; i<HIST_CFG_COUNT; ++i) {
        printf("%s=%u\n", histogram_items[i].key, *cfg_histogram_value(&view.histogram_p1_p99,i));
    }
	printf("1. %-31s = %d (%s)\n",
	       "agc_histogram_p1_p99_enable",
	       view.agc_histogram_p1_p99_enable,
	       view.agc_histogram_p1_p99_enable ? "on" : "off");
	printf("       * %-27s = %u\n",
	       "agc_histogram_p1_p99_temporal_previous_percent",
	       view.histogram_p1_p99.temporal_previous_percent);

	printf("2. %-31s = %s\n",
	       "selected_runtime_agc",
	       agc_mode_name(agc_mode_get()));

	printf("\n");
    printf("Weighted Mapping: CFG=%s, runtime=%s; RAW12, bins=4096, histogram redistribution=on\n",
        view.agc_weighted_enable ? "on" : "off", agc_weighted_is_enabled() ? "on" : "off");
    printf("Clip=%.1f, Gain High=%.1f, Low=%.1f, High Span=%u DN\n",
        view.weighted.clip_tenths / 10.0, view.weighted.gain_limit_tenths / 10.0,
        view.weighted.gain_limit_low_tenths / 10.0, view.weighted.gain_limit_high_span_dn);
    printf("Hot Memory=%u, Adaptive Gain=%u, Min=%.1f, Max=%.1f, Target=%u Gray, LUT Redistribution=on when Adaptive\n",
        view.weighted.hot_memory_enable, view.weighted.adaptive_gain_enable, view.weighted.adaptive_min_tenths / 10.0,
        view.weighted.adaptive_max_tenths / 10.0, view.weighted.adaptive_target_span);
	return 0;
}

static int app_config_prompt_int(const char *label, const char *key,
				 int current, int min_value, int max_value,
				 const char *unit)
{
	int value;

	if (max_value == INT_MAX) {
		printf("%s (minimum %d%s, pending CFG %d%s)\n",
		       label, min_value, unit, current, unit);
	} else {
		printf("%s (%d-%d%s, pending CFG %d%s)\n",
		       label, min_value, max_value, unit, current, unit);
	}

	value = menu_read_option();
	if (value == -1 || value == MENU_OPTION_REFRESH) {
		return 0;
	}
	if (value < min_value || value > max_value) {
		printf("Invalid %s, keep pending CFG %d%s\n",
		       label, current, unit);
		return -1;
	}

	return app_config_update_int(key, value);
}

static int app_config_prompt_bool(const char *label, const char *key,
				  int current)
{
	int value;

	printf("%s (0: off, 1: on, pending CFG: %s)\n",
	       label, current ? "on" : "off");
	value = menu_read_option();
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

static int app_config_read_value_text(char *text, int capacity)
{
    printf("Value (q cancels): ");
    if (!fgets(text, capacity, stdin)) return -1;
    if (!strchr(text, '\n') && !feof(stdin)) {
        int ch;
        while ((ch = getchar()) != '\n' && ch != EOF) {}
        printf("Input too long\n");
        return 0;
    }
    text[strcspn(text, "\r\n")] = '\0';
    return text[0] != 'q' && text[0] != 'Q';
}

static int app_config_liveview_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
        APP_CONFIG_VALUES view=cfg_snapshot();
		printf("----------------------------------------\n");
		printf("Liveview setting\n");
		printf("1. Output FPS (30 or 60)\n");
		printf("2. Startup skip frames\n");
		printf("3. Temporal_NR (%s)\n", noise_level_names[view.temporal_nr_strength]);
		printf("4. Video output (CFG: %s, active: %s)\n",
		       output_names[view.output_route], liveview_is_running() ?
		       output_names[liveview_get_output_route()] : "stopped");
		printf("5. Spatial NR (%s)\n", noise_level_names[view.spatial_nr_strength]);
		printf("6. MIPI Source (%d)\n", view.mipi_source);
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("runtime: fps=%u, startup skip=%u\n",
		       liveview_get_fps(), liveview_get_startup_skip_frames());
		printf("pending CFG: fps=%u, startup skip=%u\n",
		       view.fps, view.startup_skip_frames);
		option = menu_read_option();
		switch (option) {
		case 1:
			printf("Output FPS (30 or 60, pending CFG %u)\n", view.fps);
			option = menu_read_option();
			if (option != -1 && option != MENU_OPTION_REFRESH)
				ret = app_config_update_int("fps", option);
			break;
		case 2:
			ret = app_config_prompt_int("Startup skip frames",
				"startup_skip_frames",
				(int)view.startup_skip_frames,
				0, INT_MAX, "");
			break;
		case 3:
			ret = app_config_prompt_int("Temporal_NR [0 Off, 1 Low, 2 Medium, 3 High]",
				"temporal_nr_strength", view.temporal_nr_strength, 0, TEMPORAL_NR_HIGH, "");
			break;
		case 4:
			ret = app_config_prompt_int("Video output [0 UVC Only, 1 MIPI DSI Only, 2 UVC + MIPI DSI]",
				"output_route", view.output_route, LIVEVIEW_OUTPUT_UVC, LIVEVIEW_OUTPUT_BOTH, "");
			break;
		case 5:
			ret = app_config_prompt_int("Spatial NR [0 Off, 1 Low, 2 Medium, 3 High]",
				"spatial_nr_strength", view.spatial_nr_strength, SPATIAL_NR_OFF, SPATIAL_NR_HIGH, "");
			break;
		case 6:
			ret = app_config_prompt_int("MIPI Source [0 Video, 1 Sensor, 2 TDC, 3 NUC, 4 FFC, 5 BPR]",
				"mipi_source", view.mipi_source, 0, LIVEVIEW_MIPI_BPR, "");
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

static int app_config_bpr_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
        APP_CONFIG_VALUES view=cfg_snapshot();
		printf("----------------------------------------\n");
		printf("BPR setting\n");
		printf("Switches apply immediately.\n");
		printf("1. Static BPR on/off (repair from dpc_table.bin)\n");
		printf("2. Runtime BPR on/off (detect on FFC, repair dynamic points)\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("runtime: Static BPR=%s, Runtime BPR=%s\n",
		       bpr_is_enabled() ? "on" : "off", bpr_runtime_is_enabled() ? "on" : "off");
		printf("saved CFG: Static BPR=%s, Runtime BPR=%s\n",
		       view.bpr_correction ? "on" : "off", view.runtime_bpr_enable ? "on" : "off");

		option = menu_read_option();
		switch (option) {
		case 1:
			ret = app_config_prompt_bool("Static BPR", "bpr_correction",
				view.bpr_correction);
			break;
		case 2:
			ret = app_config_prompt_bool("Runtime BPR", "runtime_bpr_enable",
				view.runtime_bpr_enable);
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

static int app_config_shutter_ffc_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
        APP_CONFIG_VALUES view=cfg_snapshot();
		printf("----------------------------------------\n");
		printf("Shutter / FFC setting\n");
		printf("1. FFC on/off\n");
		printf("2. Periodic FFC interval\n");
		printf("3. Shutter close wait time\n");
        printf("4. Blackbody / shutter shading correction on/off\n");
        printf("5. FFC at startup on/off (pending=%s)\n", view.ffc_startup_enable ? "on" : "off");
        printf("Shading: pending=%s, runtime=%s, table=%s, applied=%s\n",
            view.ffc_shading_enable ? "on" : "off",
            ffc_is_shading_enabled() ? "on" : "off",
            ffc_shading_is_ready() ? "ready" : "not ready",
            ffc_shading_is_active() ? "yes" : "no");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("runtime: FFC=%s, shutter interval=%u sec, close wait=%u ms\n",
		       ffc_is_enabled() ? "on" : "off",
		       ffc_get_shutter_interval_sec(),
		       liveview_get_shutter_close_wait_ms());
		printf("pending CFG: FFC=%s, shutter interval=%u sec, close wait=%u ms\n",
		       view.ffc_correction ? "on" : "off",
		       view.shutter_interval_sec,
		       view.shutter_close_wait_ms);

		option = menu_read_option();
		switch (option) {
		case 1:
			ret = app_config_prompt_bool("FFC", "ffc_correction",
				view.ffc_correction);
			break;
		case 2:
			ret = app_config_prompt_int("Periodic FFC interval",
				"shutter_interval_sec",
				(int)view.shutter_interval_sec,
				0, INT_MAX, " sec (0 disables periodic FFC)");
			break;
		case 3:
			ret = app_config_prompt_int("Shutter close wait time",
				"shutter_close_wait_ms",
				(int)view.shutter_close_wait_ms,
				1, INT_MAX, " ms");
			break;
        case 4:
            ret = app_config_prompt_bool("FFC shading correction", "ffc_shading_enable",
                view.ffc_shading_enable);
            break;
        case 5:
            ret = app_config_prompt_bool("FFC at startup", "ffc_startup_enable", view.ffc_startup_enable);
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

static int app_config_nuc_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
        APP_CONFIG_VALUES view=cfg_snapshot();
		printf("----------------------------------------\n");
		printf("NUC setting\n");
		printf("NUC on/off applies immediately; one fixed Low/High K/B pair.\n");
		printf("1. NUC on/off\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("runtime: NUC=%s\n", nuc_is_enabled() ? "on" : "off");
		printf("pending CFG: NUC=%s\n", view.nuc_correction ? "on" : "off");

		option = menu_read_option();
		switch (option) {
		case 1:
			ret = app_config_prompt_bool("NUC", "nuc_correction",
				view.nuc_correction);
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

static int app_config_tdc_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
        APP_CONFIG_VALUES view=cfg_snapshot();
		printf("----------------------------------------\n");
		printf("TDC setting\n");
		printf("1. Sensor TDC on/off\n");
		printf("2. Lens TDC on/off\n");
		printf("3. TDC interval\n");
		printf("4. Sensor reference temperature\n");
		printf("5. Lens reference temperature\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		float sensor_reference, lens_reference;
		unsigned active_components;
		tdc_get_correction_status(&sensor_reference, &lens_reference, &active_components);
		printf("runtime: Sensor=%s (%.1f C), Lens=%s (%.1f C), interval=%u sec\n",
		       active_components & TDC_COMPONENT_SENSOR ? "on" : "off", sensor_reference,
		       active_components & TDC_COMPONENT_LENS ? "on" : "off", lens_reference, tdc_get_interval_sec());
		printf("CFG: Sensor=%s (%.1f C), Lens=%s (%.1f C), interval=%u sec\n",
		       view.tdc_sensor_enable ? "on" : "off", view.tdc_sensor_reference_temperature_tenths / 10.0,
		       view.tdc_lens_enable ? "on" : "off", view.tdc_lens_reference_temperature_tenths / 10.0,
		       view.tdc_interval_sec);

		option = menu_read_option();
		switch (option) {
		case 1:
			ret = app_config_prompt_bool("Sensor TDC", "tdc_sensor_enable", view.tdc_sensor_enable);
			break;
		case 2:
			ret = app_config_prompt_bool("Lens TDC", "tdc_lens_enable", view.tdc_lens_enable);
			break;
		case 3:
			ret = app_config_prompt_int("TDC interval",
				"tdc_interval_sec",
				(int)view.tdc_interval_sec,
				1, INT_MAX, " sec");
			break;
		case 4:
		case 5: {
			char text[64];
			printf("%s reference temperature (%.1f to %.1f C, step 0.1 C)\n",
			       option == 4 ? "Sensor" : "Lens", TDC_MIN_REFERENCE_TEMPERATURE_TENTHS / 10.0,
			       TDC_MAX_REFERENCE_TEMPERATURE_TENTHS / 10.0);
			int read = app_config_read_value_text(text, sizeof(text));
			if (read < 0) return ret;
			if (read > 0) ret = app_config_update_text(option == 4 ? "tdc_sensor_reference_temperature_c" :
			                                         "tdc_lens_reference_temperature_c", text);
			break;
		}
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

static int app_config_histogram_p1_p99_menu_run(void)
{
	int option;
	int ret = 0;

	while (1) {
		APP_CONFIG_VALUES view=cfg_snapshot();
		AGC_HISTOGRAM_P1_P99_PARAMS runtime;

		agc_histogram_p1_p99_get_params(&runtime);
		printf("----------------------------------------\n");
		printf("Histogram P1/P99 AGC settings\n");
		printf("1. Histogram P1/P99 on/off: CFG=%s, runtime=%s\n",
		       view.agc_histogram_p1_p99_enable ? "on" : "off",
		       agc_histogram_p1_p99_is_enabled() ? "on" : "off");
		printf("2. Temporal Smoothing (previous %%, 0: off): CFG=%u, runtime=%u\n",
		       view.histogram_p1_p99.temporal_previous_percent,
		       runtime.temporal_previous_percent);
        printf("3. Low percentile: CFG=%u, runtime=%u\n", view.histogram_p1_p99.percentile_low, runtime.percentile_low);
        printf("4. High percentile: CFG=%u, runtime=%u\n", view.histogram_p1_p99.percentile_high, runtime.percentile_high);
        printf("5. Minimum span (RAW12 DN; 0 off): CFG=%u, runtime=%u\n", view.histogram_p1_p99.minimum_span_dn, runtime.minimum_span_dn);
		printf("0. Back\n");
		printf("Smoothing is applied to P1/P99 thresholds, not output pixels.\n");
		printf("Curve parameter changes reset temporal history.\n");
		printf("AGC selection applies on next completed RAW frame boundary; no restart.\n");

		option = menu_read_option();
		switch (option) {
		case 1:
			ret = app_config_prompt_bool(
				"Histogram P1/P99 AGC",
				"agc_histogram_p1_p99_enable",
				view.agc_histogram_p1_p99_enable);
			break;
		case 2:
			ret = app_config_prompt_int(
				"Temporal Smoothing (previous %, 0: off)",
				"agc_histogram_p1_p99_temporal_previous_percent",
				(int)view.histogram_p1_p99.temporal_previous_percent,
				0, 99, " %");
			break;
        case 3: case 4: case 5: {
            unsigned i = (unsigned)option - 2U;
            ret = app_config_prompt_int(histogram_items[i].label, histogram_items[i].key,
                (int)*cfg_histogram_value(&view.histogram_p1_p99, i),
                histogram_items[i].min, histogram_items[i].max, "");
            break;
        }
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

static int app_config_weighted_menu_run(void)
{
    static const char *keys[] = {"agc_weighted_enable", "agc_weighted_clip_limit",
        "agc_weighted_gain_limit", "agc_weighted_gain_limit_low", "agc_weighted_gain_limit_high_span_dn",
        "agc_weighted_adaptive_gain_enable", "agc_weighted_adaptive_gain_min",
        "agc_weighted_adaptive_gain_max", "agc_weighted_hot_memory_enable",
        "agc_weighted_adaptive_gain_target_span"};
    int option, ret = 0;
    for (;;) {
        APP_CONFIG_VALUES view=cfg_snapshot();
        printf("----------------------------------------\nWeighted Mapping AGC setting\n");
        printf("Weighted Mapping: CFG=%s, runtime=%s; RAW12, bins=4096, histogram redistribution=on\n",
            view.agc_weighted_enable ? "on" : "off", agc_weighted_is_enabled() ? "on" : "off");
        printf("Clip=%.1f, Gain High=%.1f, Low=%.1f, High Span=%u DN\n",
            view.weighted.clip_tenths / 10.0, view.weighted.gain_limit_tenths / 10.0,
            view.weighted.gain_limit_low_tenths / 10.0, view.weighted.gain_limit_high_span_dn);
        printf("1. Weighted Mapping on/off (mutually exclusive with Histogram)\n");
        printf("2. Clip Limit (0 off, 0.1..100.0)\n");
        printf("3. Gain Limit High (Gray/RAW12 DN, step 0.1, 0 off)\n");
        printf("4. Gain Limit Low (Gray/RAW12 DN, step 0.1)\n");
        printf("5. Gain Limit High Span (0 fixed High, 1..4095 RAW12 DN)\n");
        printf("6. Adaptive Gain (0=High/Low/Span, 1=Adaptive): %u\n", view.weighted.adaptive_gain_enable);
        printf("7. Adaptive Gain Min (0..255 Gray/DN): %.1f\n", view.weighted.adaptive_min_tenths / 10.0);
        printf("8. Adaptive Gain Max (0..255 Gray/DN): %.1f\n", view.weighted.adaptive_max_tenths / 10.0);
        printf("9. Hot Memory (0=off, 1=on): %u\n", view.weighted.hot_memory_enable);
        printf("10. Adaptive Gain Target Span (1..255 Gray): %u\n", view.weighted.adaptive_target_span);
        printf("0. Back\nFixed: 4096 bins (1 RAW12 DN/bin), histogram redistribution on; automatic brightness stabilization.\n");
        option = menu_read_option();
        if (option == 0 || option == -1) return ret;
        if (option == MENU_OPTION_REFRESH) continue;
        if (option < 1 || (unsigned)option > sizeof(keys)/sizeof(keys[0])) { printf("Invalid option\n"); continue; }
        if (option == 1) {
            ret = app_config_prompt_bool("Weighted Mapping", keys[0], view.agc_weighted_enable);
        } else {
            char text[64];
            int read = app_config_read_value_text(text, sizeof(text));
            if (read < 0) return ret;
            if (read > 0) ret = app_config_update_text(keys[option - 1], text);
        }
    }
}

static int app_config_agc_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
		printf("----------------------------------------\n");
		printf("AGC setting\n");
		printf("1. Histogram P1/P99 AGC setting\n");
		printf("2. Weighted Mapping AGC setting\n");
		printf("3. Disable all AGC\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("selected runtime AGC: %s\n",
		       agc_mode_name(agc_mode_get()));

		printf("Histogram and Weighted Mapping are mutually exclusive\n");
		printf("Histogram / Weighted / Off switch at completed RAW frame boundaries; no restart.\n");
		printf("pipeline: after RAW snapshot, before VideoProc\n");

		option = menu_read_option();
		switch (option) {
		case 1:
			ret = app_config_histogram_p1_p99_menu_run();
			break;
		case 2:
			ret = app_config_weighted_menu_run();
			break;
		case 3:
			ret = app_config_disable_agc();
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

int app_config_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
		(void)cfg_snapshot();
		printf("----------------------------------------\n");
		printf("CFG Setting\n");
		printf("1. Liveview setting\n");
		printf("2. BPR setting\n");
		printf("3. NUC setting\n");
		printf("4. FFC setting\n");
		printf("5. TDC setting\n");
		printf("6. AGC setting\n");
		printf("7. ISP setting\n");
		printf("8. Show current tiffany_thermal.cfg\n");
		printf("9. Generate tiffany_thermal.cfg\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");

		option = menu_read_option();
		switch (option) {
		case 1:
			ret = app_config_liveview_menu_run();
			break;
		case 2:
			ret = app_config_bpr_menu_run();
			break;
		case 3:
			ret = app_config_nuc_menu_run();
			break;
		case 4:
			ret = app_config_shutter_ffc_menu_run();
			break;
		case 5:
			ret = app_config_tdc_menu_run();
			break;
		case 6:
			ret = app_config_agc_menu_run();
			break;
		case 7:
			ret = videoproc_isp_menu_run();
			break;
		case 8:
			ret = app_config_show_file();
			break;
		case 9:
			ret = app_config_save();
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
