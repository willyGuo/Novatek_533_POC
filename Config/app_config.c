#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "app_config.h"
#include "config_file.h"

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#if defined(__LINUX)
#include <fcntl.h>
#endif

#include "../Correction/BPR/bpr.h"
#include "../Correction/FFC/ffc.h"
#include "../Correction/NUC/nuc.h"
#include "../Correction/TDC/tdc.h"
#include "../Driver/I2C/i2c.h"
#include "../Enhancement/AGC/agc_histogram_p1_p99.h"
#include "../Enhancement/AGC/agc_mode.h"
#include "../Enhancement/AGC/agc_weighted.h"
#include "../Enhancement/Denoise/raw_temporal_denoise.h"
#include "../ISP/videoproc/videoproc_isp.h"
#include "../ISP/menu.h"
#include "../Pipeline/liveview.h"
#include "../ISP/Pseudo/pseudo.h"

#define APP_CONFIG_DIR "/mnt/userdata"
#define APP_CONFIG_LEGACY_PATH "/mnt/app/isp/tiffany_thermal.cfg"
#define APP_CONFIG_PATH APP_CONFIG_DIR "/tiffany_thermal.cfg"
#define APP_CONFIG_TEMP_PATH APP_CONFIG_PATH ".new"
#define MENU_OPTION_REFRESH (-2)
#define SENSOR_GSK_OFF (-1)

typedef struct {
	int initialized;
	unsigned int fps;
	unsigned int output_mode;
	int liveview_mirror;
	int pseudo_color_mode;
	unsigned int startup_skip_frames;
	unsigned int runtime_skip_frames;
	int sensor_gsk;
	int nuc_correction;
	int bpr_correction;
	unsigned int bpr_threshold;
	int ffc_correction;
    int ffc_startup_enable;
    int ffc_shading_enable;
	unsigned int shutter_interval_sec;
	unsigned int shutter_close_wait_ms;
	int tdc_sensor_enable;
	int tdc_lens_enable;
	unsigned int tdc_interval_sec;
	int tdc_sensor_reference_temperature_tenths;
	int tdc_lens_reference_temperature_tenths;
	int agc_histogram_p1_p99_enable;
	AGC_HISTOGRAM_P1_P99_PARAMS histogram_p1_p99;
	int agc_weighted_enable;
	AGC_WEIGHTED_PARAMS weighted;
	RAW_TEMPORAL_DENOISE_PARAMS raw_temporal;
} APP_CONFIG_VALUES;

static pthread_mutex_t g_config_lock;
static pthread_once_t g_config_once=PTHREAD_ONCE_INIT;
static void cfg_init_mutex(void)
{
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);
    pthread_mutexattr_settype(&attr,PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&g_config_lock,&attr);
    pthread_mutexattr_destroy(&attr);
}
static void cfg_lock(void) { pthread_once(&g_config_once,cfg_init_mutex); pthread_mutex_lock(&g_config_lock); }
static void cfg_unlock(void) { pthread_mutex_unlock(&g_config_lock); }

static APP_CONFIG_VALUES g_app_config;
/* Prevent a menu save from replacing an uploaded file with pre-restart values. */
static int g_app_config_uploaded;

typedef struct { const char *key, *label; size_t offset; int min, max; } HIST_CFG_ITEM;
static const HIST_CFG_ITEM histogram_items[] = {
    {"agc_histogram_p1_p99_temporal_previous_percent", "Temporal smoothing previous (%)", offsetof(AGC_HISTOGRAM_P1_P99_PARAMS, temporal_previous_percent), 0, 99},
    {"agc_histogram_p1_p99_percentile_low", "Low percentile (%)", offsetof(AGC_HISTOGRAM_P1_P99_PARAMS, percentile_low), 0, 99},
    {"agc_histogram_p1_p99_percentile_high", "High percentile (%)", offsetof(AGC_HISTOGRAM_P1_P99_PARAMS, percentile_high), 1, 100},
    {"agc_histogram_p1_p99_minimum_span_dn", "Minimum span (RAW12 DN; 0 off)", offsetof(AGC_HISTOGRAM_P1_P99_PARAMS, minimum_span_dn), 0, 4095}
};
#define HIST_CFG_COUNT (sizeof(histogram_items) / sizeof(histogram_items[0]))
static int cfg_histogram_index(const char *key)
{
    for (unsigned int i=0; i<HIST_CFG_COUNT; ++i)
        if (!strcmp(key, histogram_items[i].key)) return (int)i;
    return -1;
}
static uint32_t *cfg_histogram_value(AGC_HISTOGRAM_P1_P99_PARAMS *p, unsigned int i)
{
    return (uint32_t *)((unsigned char *)p + histogram_items[i].offset);
}

typedef struct {
    const char *key;
    const char *label;
    size_t offset;
    int minimum, maximum;
} RAW_CFG_ITEM;

#define RAW_MOTION_PROTECTION_KEY "raw_temporal_denoise_motion_protection_enable"
#define RAW_LEGACY_ENABLE_KEY "raw_temporal_denoise_legacy_enable"

enum {
    RAW_SPATIAL_FIRST = 0,
    RAW_LEGACY_FIRST = 2,
    RAW_MOTION_FIRST = 6
};

static const RAW_CFG_ITEM raw_items[] = {
    {"raw_temporal_denoise_spatial_enable", "Spatial mean filter enable", offsetof(RAW_TEMPORAL_DENOISE_PARAMS, spatial_enable), 0, 1},
    {"raw_temporal_denoise_spatial_kernel_size", "Mean filter size (3, 5 or 9 pixels per side)", offsetof(RAW_TEMPORAL_DENOISE_PARAMS, spatial_kernel_size), 3, 9},
    {RAW_LEGACY_ENABLE_KEY, "Legacy Temporal enable", offsetof(RAW_TEMPORAL_DENOISE_PARAMS, legacy_enable), 0, 1},
    {"raw_temporal_denoise_threshold_dn", "Legacy difference threshold (DN)", offsetof(RAW_TEMPORAL_DENOISE_PARAMS, threshold_dn), 1, 16383},
    {"raw_temporal_denoise_history_shift", "Legacy history shift", offsetof(RAW_TEMPORAL_DENOISE_PARAMS, history_shift), 1, 3},
    {"raw_temporal_denoise_legacy_history_limit_dn", "History correction limit (RAW DN, 0 off)", offsetof(RAW_TEMPORAL_DENOISE_PARAMS, legacy_history_limit_dn), 0, 16383},
    {RAW_MOTION_PROTECTION_KEY, "Temporal smoothing + RAW bypass enable", offsetof(RAW_TEMPORAL_DENOISE_PARAMS, motion_protection_enable), 0, 1},
    {"raw_temporal_denoise_motion_history_permille", "Previous-frame weight (875 = 87.5%)", offsetof(RAW_TEMPORAL_DENOISE_PARAMS, motion_history_permille), 0, 990},
    {"raw_temporal_denoise_motion_strong_threshold_dn", "Motion RAW-entry threshold (DN)", offsetof(RAW_TEMPORAL_DENOISE_PARAMS, motion_strong_threshold_dn), 2, 16383},
    {"raw_temporal_denoise_motion_hysteresis_dn", "Motion hysteresis (DN)", offsetof(RAW_TEMPORAL_DENOISE_PARAMS, motion_hysteresis_dn), 0, 16383},
    {"raw_temporal_denoise_motion_hold_frames", "Motion hold (following frames)", offsetof(RAW_TEMPORAL_DENOISE_PARAMS, motion_hold_frames), 0, 255},
    {"raw_temporal_denoise_motion_history_limit_dn", "History correction limit (RAW DN, 0 off)", offsetof(RAW_TEMPORAL_DENOISE_PARAMS, motion_history_limit_dn), 0, 16383}
};
#define RAW_CFG_COUNT (sizeof(raw_items) / sizeof(raw_items[0]))

static uint32_t *cfg_raw_value(RAW_TEMPORAL_DENOISE_PARAMS *p, unsigned int index)
{
    return (uint32_t *)((unsigned char *)p + raw_items[index].offset);
}

static int cfg_raw_temporal_key(const char *key)
{
    unsigned int i;
    if (!strcmp(key, "raw_temporal_denoise_dual_speed_enable"))
        key = RAW_MOTION_PROTECTION_KEY;
    for (i = 0; i < RAW_CFG_COUNT; ++i)
        if (!strcmp(key, raw_items[i].key)) return (int)i;
    return -1;
}



static int app_config_read_option(void)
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

static char *cfg_trim(char *str)
{
	char *end;

	while (*str == ' ' || *str == '\t' || *str == '\r' || *str == '\n') {
		str++;
	}

	end = str + strlen(str);
	while (end > str &&
	       (end[-1] == ' ' || end[-1] == '\t' ||
		end[-1] == '\r' || end[-1] == '\n')) {
		end--;
	}
	*end = '\0';

	return str;
}

static int cfg_make_dir(void)
{
	if (mkdir(APP_CONFIG_DIR, 0755) != 0 &&
	    access(APP_CONFIG_DIR, F_OK) != 0) {
		printf("create config dir (%s) fail\n", APP_CONFIG_DIR);
		return -1;
	}

	return 0;
}

static void cfg_initialize_from_runtime(void)
{
	if (g_app_config.initialized) {
		return;
	}

	memset(&g_app_config, 0, sizeof(g_app_config));
	g_app_config.sensor_gsk = SENSOR_GSK_OFF;
	g_app_config.fps = liveview_get_fps();
	g_app_config.output_mode = liveview_get_output_mode();
	g_app_config.liveview_mirror = liveview_get_mirror();
	g_app_config.pseudo_color_mode = pseudo_get_mode();
	g_app_config.startup_skip_frames =
		liveview_get_startup_skip_frames();
	g_app_config.runtime_skip_frames =
		liveview_get_runtime_skip_frames();
	g_app_config.nuc_correction = nuc_is_enabled();
	g_app_config.bpr_correction = bpr_is_enabled();
	g_app_config.bpr_threshold = bpr_get_threshold();
	g_app_config.ffc_correction = ffc_is_enabled();
    g_app_config.ffc_startup_enable = ffc_is_startup_enabled();
    g_app_config.ffc_shading_enable = ffc_is_shading_enabled();
	g_app_config.shutter_interval_sec =
		ffc_get_shutter_interval_sec();
	g_app_config.shutter_close_wait_ms =
		liveview_get_shutter_close_wait_ms();
	g_app_config.tdc_sensor_enable = 1;
	g_app_config.tdc_lens_enable = 1;
	g_app_config.tdc_interval_sec = tdc_get_interval_sec();
	g_app_config.tdc_sensor_reference_temperature_tenths = TDC_DEFAULT_REFERENCE_TEMPERATURE_TENTHS;
	g_app_config.tdc_lens_reference_temperature_tenths = TDC_DEFAULT_REFERENCE_TEMPERATURE_TENTHS;
	g_app_config.agc_histogram_p1_p99_enable =
		agc_histogram_p1_p99_is_enabled();
	agc_histogram_p1_p99_get_params(&g_app_config.histogram_p1_p99);
	g_app_config.agc_weighted_enable = agc_weighted_is_enabled();
	agc_weighted_get_params(&g_app_config.weighted);
	raw_temporal_denoise_get_params(&g_app_config.raw_temporal);
	g_app_config.initialized = 1;
}

static APP_CONFIG_VALUES cfg_snapshot(void)
{
    APP_CONFIG_VALUES result;
    cfg_lock(); cfg_initialize_from_runtime(); result=g_app_config; cfg_unlock();
    return result;
}

static int cfg_parse_long(const char *value, long *parsed)
{
	char *end;
	long result;

	errno = 0;
	result = strtol(value, &end, 0);
	if (errno != 0 || end == value) {
		return -1;
	}
	while (*end == ' ' || *end == '\t') {
		end++;
	}
	if (*end != '\0') {
		return -1;
	}

	*parsed = result;
	return 0;
}

static int cfg_parse_tenths(const char *text, int min, int max, int *out)
{
    char *end;
    double value, scaled;
    errno = 0;
    value = strtod(text, &end);
    if (end == text || errno || !isfinite(value)) return -1;
    while (*end == ' ' || *end == '\t') end++;
    if (*end) return -1;
    scaled = value * 10.0;
    if (!isfinite(scaled) || scaled < min || scaled > max || fabs(scaled - round(scaled)) > 0.000001) return -1;
    *out = (int)round(scaled);
    return 0;
}

static int cfg_weighted_tenths(const char *text, int max, uint32_t *out)
{
    int tenths;
    if (cfg_parse_tenths(text, 0, max, &tenths) != 0) return -1;
    *out = (uint32_t)tenths;
    return 0;
}

static int cfg_parse_tdc_reference_temperature(const char *text, int *temperature)
{
	return cfg_parse_tenths(text, TDC_MIN_REFERENCE_TEMPERATURE_TENTHS,
	                        TDC_MAX_REFERENCE_TEMPERATURE_TENTHS, temperature);
}

static int cfg_store_pair(APP_CONFIG_VALUES *config, const char *key, const char *value)
{
    long int_value;
    int histogram_index = cfg_histogram_index(key);
    if (histogram_index >= 0) {
        const HIST_CFG_ITEM *item = &histogram_items[histogram_index];
        if (cfg_parse_long(value, &int_value) || int_value < item->min || int_value > item->max) return -1;
        *cfg_histogram_value(&config->histogram_p1_p99, (unsigned)histogram_index) = (uint32_t)int_value;
        return 0; /* Validate low/high together after load, before live save. */
    }
    if (cfg_raw_temporal_key(key) >= 0) {
        int index = cfg_raw_temporal_key(key);
        if (cfg_parse_long(value, &int_value) || int_value < raw_items[index].minimum ||
            int_value > raw_items[index].maximum) return -1;
        if (raw_items[index].offset == offsetof(RAW_TEMPORAL_DENOISE_PARAMS, spatial_kernel_size) &&
            int_value != 3 && int_value != 5 && int_value != 9) return -1;
        /* Cross-field constraints are checked after load or before live save. */
        *cfg_raw_value(&config->raw_temporal, (unsigned int)index) = (uint32_t)int_value;
        return 0;
    }
    if (strncmp(key, "agc_weighted_", 13) == 0) {
        AGC_WEIGHTED_PARAMS params = config->weighted;
        int is_enable = strcmp(key, "agc_weighted_enable") == 0;
        if (is_enable) {
            if (cfg_parse_long(value, &int_value) || int_value < 0 || int_value > 1) return -1;
            config->agc_weighted_enable = (int)int_value;
            if (int_value) config->agc_histogram_p1_p99_enable = 0;
            return 0;
        }
        if (strcmp(key, "agc_weighted_clip_limit") == 0) {
            if (cfg_weighted_tenths(value, 1000, &params.clip_tenths)) return -1;
        } else if (strcmp(key, "agc_weighted_gain_limit") == 0) {
            if (cfg_weighted_tenths(value, 40, &params.gain_limit_tenths)) return -1;
        } else if (strcmp(key, "agc_weighted_gain_limit_low") == 0) {
            if (cfg_weighted_tenths(value, 40, &params.gain_limit_low_tenths)) return -1;
        } else if (strcmp(key, "agc_weighted_gain_limit_high_span_dn") == 0) {
            if (cfg_parse_long(value, &int_value) || int_value < 0 || int_value > 4095) return -1;
            params.gain_limit_high_span_dn = (uint32_t)int_value;
        } else if (strcmp(key, "agc_weighted_fast_optimize_enable") == 0) {
            if (cfg_parse_long(value, &int_value) || int_value < 0 || int_value > 1) return -1;
            params.fast_optimize_enable = (uint32_t)int_value;
        } else if (strcmp(key, "agc_weighted_fast_optimize_strength_percent") == 0) {
            if (cfg_parse_long(value, &int_value) || int_value < 0 || int_value > 200) return -1;
            params.fast_optimize_strength_percent = (uint32_t)int_value;
        } else if (!strcmp(key, "agc_weighted_band_weight")) {
            if (cfg_weighted_tenths(value, 40, &params.band_weight_tenths) ||
                params.band_weight_tenths < 10) return -1;
        } else if (!strcmp(key, "agc_weighted_band_low_percentile")) {
            if (cfg_parse_long(value, &int_value) || int_value < 0 || int_value > 99) return -1;
            params.band_low_percentile = (uint32_t)int_value;
        } else if (!strcmp(key, "agc_weighted_band_high_percentile")) {
            if (cfg_parse_long(value, &int_value) || int_value < 1 || int_value > 100) return -1;
            params.band_high_percentile = (uint32_t)int_value;
        } else return 1;
        /* Validate the percentile pair after reading the whole file or before live save. */
        config->weighted = params;
        return 0;
    }

    if (strcmp(key, "sensor_gsk") == 0) {
		config->sensor_gsk = SENSOR_GSK_OFF;
		if (strcmp(value, "off") == 0)
			return 0;
		if (value[0] != '0' || (value[1] != 'x' && value[1] != 'X') ||
		    cfg_parse_long(value, &int_value) != 0 || int_value < 0 || int_value > (long)ATTO_GSK_MAX)
			return -1;
		config->sensor_gsk = (int)int_value;
	} else if (strcmp(key, "fps") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 || int_value <= 0) return -1;
		config->fps = (unsigned int)int_value;
	} else if (strcmp(key, "output_mode") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 ||
		    (int_value != 0 && int_value != 1)) return -1;
		config->output_mode = (unsigned int)int_value;
	} else if (strcmp(key, "liveview_mirror") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 ||
		    (int_value != 0 && int_value != 1)) return -1;
		config->liveview_mirror = (int)int_value;
	} else if (strcmp(key, "pseudo_color_mode") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 || int_value < 0 || int_value > 3) return -1;
		config->pseudo_color_mode = (int)int_value;
	} else if (strcmp(key, "startup_skip_frames") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 || int_value < 0) return -1;
		config->startup_skip_frames = (unsigned int)int_value;
	} else if (strcmp(key, "runtime_skip_frames") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 || int_value < 0) return -1;
		config->runtime_skip_frames = (unsigned int)int_value;
	} else if (strcmp(key, "nuc_correction") == 0) {
		if (cfg_parse_long(value, &int_value) != 0) return -1;
		config->nuc_correction = int_value ? 1 : 0;
	} else if (strcmp(key, "bpr_correction") == 0) {
		if (cfg_parse_long(value, &int_value) != 0) return -1;
		config->bpr_correction = int_value ? 1 : 0;
	} else if (strcmp(key, "bpr_threshold") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 || int_value < 0) return -1;
		config->bpr_threshold = (unsigned int)int_value;
	} else if (strcmp(key, "ffc_correction") == 0) {
		if (cfg_parse_long(value, &int_value) != 0) return -1;
		config->ffc_correction = int_value ? 1 : 0;
    } else if (strcmp(key, "ffc_startup_enable") == 0) {
        if (cfg_parse_long(value, &int_value) != 0 || int_value < 0 || int_value > 1) return -1;
        config->ffc_startup_enable = (int)int_value;
    } else if (strcmp(key, "ffc_shading_enable") == 0) {
        if (cfg_parse_long(value, &int_value) != 0 || int_value < 0 || int_value > 1) return -1;
        config->ffc_shading_enable = (int)int_value;
	} else if (strcmp(key, "shutter_interval_sec") == 0 ||
		   strcmp(key, "ffc_interval_sec") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 || int_value < 0 || int_value > INT_MAX) return -1;
		config->shutter_interval_sec = (unsigned int)int_value;
	} else if (strcmp(key, "shutter_close_wait_ms") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 || int_value <= 0) return -1;
		config->shutter_close_wait_ms = (unsigned int)int_value;
	} else if (strcmp(key, "tdc_sensor_enable") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 || int_value < 0 || int_value > 1) return -1;
		config->tdc_sensor_enable = (int)int_value;
	} else if (strcmp(key, "tdc_lens_enable") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 || int_value < 0 || int_value > 1) return -1;
		config->tdc_lens_enable = (int)int_value;
	} else if (strcmp(key, "tdc_interval_sec") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 || int_value <= 0) return -1;
		config->tdc_interval_sec = (unsigned int)int_value;
	} else if (strcmp(key, "tdc_sensor_reference_temperature_c") == 0) {
		return cfg_parse_tdc_reference_temperature(value, &config->tdc_sensor_reference_temperature_tenths);
	} else if (strcmp(key, "tdc_lens_reference_temperature_c") == 0) {
		return cfg_parse_tdc_reference_temperature(value, &config->tdc_lens_reference_temperature_tenths);
	} else if (strcmp(key, "agc_histogram_p1_p99_enable") == 0) {
		if (cfg_parse_long(value, &int_value) != 0) return -1;
		config->agc_histogram_p1_p99_enable = int_value ? 1 : 0;
		if (int_value) config->agc_weighted_enable = 0;

	} else if (strcmp(key,
			   "agc_histogram_p1_p99_temporal_previous_percent") == 0) {
		AGC_HISTOGRAM_P1_P99_PARAMS params = config->histogram_p1_p99;
		if (cfg_parse_long(value, &int_value) != 0 ||
		    int_value < 0 || int_value > 99) {
			return -1;
		}
		params.temporal_previous_percent = (uint32_t)int_value;
		if (agc_histogram_p1_p99_validate_params(&params) != 0) {
			return -1;
		}
		config->histogram_p1_p99 = params;
	} else {
		return 1;
	}
    return 0;
}

static void cfg_apply_tdc_parameters(const APP_CONFIG_VALUES *config)
{
	tdc_set_parameters(config->tdc_sensor_enable, config->tdc_lens_enable,
	                   config->tdc_sensor_reference_temperature_tenths,
	                   config->tdc_lens_reference_temperature_tenths);
}

static int cfg_apply_runtime(const APP_CONFIG_VALUES *config)
{
	int apply_result = 0;

	if (agc_histogram_p1_p99_set_params(&config->histogram_p1_p99) != 0 ||
        agc_weighted_set_params(&config->weighted) != 0 ||
        raw_temporal_denoise_set_params(&config->raw_temporal) != 0) {
		return -1;
	}

	if (liveview_set_fps(config->fps) != 0) {
		apply_result = -1;
	}
	if (liveview_set_output_mode(config->output_mode) != 0) {
		apply_result = -1;
	}
	liveview_set_mirror(config->liveview_mirror);
	if (pseudo_set_mode(config->pseudo_color_mode) != 0) apply_result = -1;
	liveview_set_startup_skip_frames(config->startup_skip_frames);
	liveview_set_runtime_skip_frames(config->runtime_skip_frames);

	nuc_set_enabled(config->nuc_correction);

	bpr_set_threshold(config->bpr_threshold);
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
	agc_mode_set(config->agc_weighted_enable ? AGC_MODE_WEIGHTED_CPU : config->agc_histogram_p1_p99_enable ?
        AGC_MODE_HISTOGRAM_P1_P99_CPU : AGC_MODE_OFF);
	return apply_result;
}

static int app_config_load_impl(void)
{
	FILE *fp;
	char line[512];
	APP_CONFIG_VALUES loaded_config;
	int old_raw_master = -1;
	unsigned int raw_keys_loaded = 0;
	int shared_tdc_reference = TDC_DEFAULT_REFERENCE_TEMPERATURE_TENTHS;
	int sensor_reference_loaded = 0;
	int lens_reference_loaded = 0;
	int shared_tdc_enable = 1;
	int sensor_enable_loaded = 0;
	int lens_enable_loaded = 0;

	cfg_initialize_from_runtime();
	g_app_config.sensor_gsk = SENSOR_GSK_OFF;
	loaded_config = g_app_config;

	int copied = config_file_copy_if_missing(APP_CONFIG_LEGACY_PATH, APP_CONFIG_PATH);
	if (copied < 0) {
		printf("application CFG migration failed: %s -> %s\n",
		       APP_CONFIG_LEGACY_PATH, APP_CONFIG_PATH);
		return -1;
	}
	if (copied > 0)
		printf("application CFG copied to %s\n", APP_CONFIG_PATH);

	fp = fopen(APP_CONFIG_PATH, "r");
	if (fp == NULL) {
		if (errno != ENOENT) {
			printf("cannot open config %s: %s\n", APP_CONFIG_PATH, strerror(errno));
			return -1;
		}
		printf("config not found, create default: %s\n", APP_CONFIG_PATH);
		if (app_config_save() != 0) {
			return -1;
		}
		return cfg_apply_runtime(&g_app_config);
	}

    unsigned char bom[3];size_t first=fread(bom,1,3,fp);
    if (first!=3 || memcmp(bom,"\xef\xbb\xbf",3)) rewind(fp);
	while (fgets(line, sizeof(line), fp) != 0) {
		char *key;
		char *value;
		char *equal;
		int store_ret;

		key = cfg_trim(line);
		if (key[0] == '\0' || key[0] == '#') {
			continue;
		}

		equal = strchr(key, '=');
		if (equal == 0) {
			continue;
		}

		*equal = '\0';
		value = cfg_trim(equal + 1);
		key = cfg_trim(key);
		if (!strcmp(key, "raw_temporal_denoise_enable")) {
			long old_enable;
			store_ret = cfg_parse_long(value, &old_enable);
			if (store_ret == 0 && (old_enable == 0 || old_enable == 1))
				old_raw_master = (int)old_enable;
			else
				store_ret = -1;
		} else if (!strcmp(key, "tdc_reference_temperature_c")) {
			store_ret = cfg_parse_tdc_reference_temperature(value, &shared_tdc_reference);
		} else if (!strcmp(key, "tdc_correction")) {
			long legacy_enable;
			store_ret = cfg_parse_long(value, &legacy_enable);
			if (store_ret == 0)
				shared_tdc_enable = legacy_enable != 0;
		} else {
			store_ret = cfg_store_pair(&loaded_config, key, value);
			if (store_ret == 0) {
				int index = cfg_raw_temporal_key(key);
				if (index >= 0)
					raw_keys_loaded |= 1U << index;
				if (!strcmp(key, "tdc_sensor_reference_temperature_c"))
					sensor_reference_loaded = 1;
				if (!strcmp(key, "tdc_lens_reference_temperature_c"))
					lens_reference_loaded = 1;
				if (!strcmp(key, "tdc_sensor_enable"))
					sensor_enable_loaded = 1;
				if (!strcmp(key, "tdc_lens_enable"))
					lens_enable_loaded = 1;
			}
		}
		if (store_ret < 0) {
			printf("invalid cfg %s=%s\n", key, value);
		}
	}
	fclose(fp);

	/* Resolve legacy fallback after parsing so explicit values win in any order. */
	if (!sensor_reference_loaded)
		loaded_config.tdc_sensor_reference_temperature_tenths = shared_tdc_reference;
	if (!lens_reference_loaded)
		loaded_config.tdc_lens_reference_temperature_tenths = shared_tdc_reference;
	if (!sensor_enable_loaded)
		loaded_config.tdc_sensor_enable = shared_tdc_enable;
	if (!lens_enable_loaded)
		loaded_config.tdc_lens_enable = shared_tdc_enable;

    /* Old files gated Spatial and exactly one Temporal mode with a master switch.
     * An explicit Legacy switch identifies the current three-switch format. */
    if (old_raw_master >= 0 && !(raw_keys_loaded & (1U << RAW_LEGACY_FIRST))) {
        RAW_TEMPORAL_DENOISE_PARAMS *raw = &loaded_config.raw_temporal;
        int spatial = !(raw_keys_loaded & (1U << RAW_SPATIAL_FIRST)) || raw->spatial_enable;
        int motion = !(raw_keys_loaded & (1U << RAW_MOTION_FIRST)) || raw->motion_protection_enable;
        raw->spatial_enable = old_raw_master && spatial;
        raw->legacy_enable = old_raw_master && !motion;
        raw->motion_protection_enable = old_raw_master && motion;
    }

    if (agc_histogram_p1_p99_validate_params(&loaded_config.histogram_p1_p99) != 0) {
        printf("Invalid Histogram percentile combination; keeping previous Histogram parameters\n");
        loaded_config.histogram_p1_p99 = g_app_config.histogram_p1_p99;
    }
    if (agc_weighted_validate_params(&loaded_config.weighted) != 0) {
        printf("Invalid Weighted band percentile combination; keeping previous band bounds\n");
        loaded_config.weighted.band_low_percentile = g_app_config.weighted.band_low_percentile;
        loaded_config.weighted.band_high_percentile = g_app_config.weighted.band_high_percentile;
    }
    /* Validate related fields together, independent of CFG key order. */
    if (raw_temporal_denoise_validate(&loaded_config.raw_temporal) != 0) {
        printf("Invalid RAW denoise parameter combination; keeping previous RAW settings\n");
        loaded_config.raw_temporal = g_app_config.raw_temporal;
    }
	loaded_config.initialized = 1;
	g_app_config = loaded_config;

	if (cfg_apply_runtime(&g_app_config) != 0) {
		return -1;
	}
	g_app_config_uploaded = 0;
	printf("config loaded and applied: %s\n", APP_CONFIG_PATH);
	return 0;
}

void app_config_print_restart_required(void)
{
    printf("CFG setting saved. Use Liveview Restart or reboot to apply.\n");
}

static int app_config_get_int_impl(const char *key, int *value)
{
    if (key == NULL || value == NULL) return -1;
    cfg_initialize_from_runtime();
    if (cfg_histogram_index(key) >= 0) {
        *value = (int)*cfg_histogram_value(&g_app_config.histogram_p1_p99,
            (unsigned)cfg_histogram_index(key));
        return 0;
    }
    if (cfg_raw_temporal_key(key) >= 0) {
        *value = (int)*cfg_raw_value(&g_app_config.raw_temporal,
            (unsigned int)cfg_raw_temporal_key(key));
        return 0;
    }
    if (strcmp(key, "agc_weighted_enable") == 0) {
        *value = g_app_config.agc_weighted_enable; return 0;
    }
    if (strcmp(key, "agc_weighted_gain_limit_high_span_dn") == 0) {
        *value = (int)g_app_config.weighted.gain_limit_high_span_dn; return 0;
    }
    if (strcmp(key, "agc_weighted_fast_optimize_enable") == 0) {
        *value = (int)g_app_config.weighted.fast_optimize_enable; return 0;
    }
    if (strcmp(key, "agc_weighted_fast_optimize_strength_percent") == 0) {
        *value = (int)g_app_config.weighted.fast_optimize_strength_percent; return 0;
    }
    if (!strcmp(key, "agc_weighted_band_low_percentile")) {
        *value = (int)g_app_config.weighted.band_low_percentile; return 0;
    }
    if (!strcmp(key, "agc_weighted_band_high_percentile")) {
        *value = (int)g_app_config.weighted.band_high_percentile; return 0;
    }
    if (strcmp(key, "fps") == 0) {
		*value = (int)g_app_config.fps;
	} else if (strcmp(key, "output_mode") == 0) {
		*value = (int)g_app_config.output_mode;
	} else if (strcmp(key, "liveview_mirror") == 0) {
		*value = g_app_config.liveview_mirror;
	} else if (strcmp(key, "pseudo_color_mode") == 0) {
		*value = g_app_config.pseudo_color_mode;
	} else if (strcmp(key, "startup_skip_frames") == 0) {
		*value = (int)g_app_config.startup_skip_frames;
	} else if (strcmp(key, "runtime_skip_frames") == 0) {
		*value = (int)g_app_config.runtime_skip_frames;
	} else if (strcmp(key, "nuc_correction") == 0) {
		*value = g_app_config.nuc_correction;
	} else if (strcmp(key, "bpr_correction") == 0) {
		*value = g_app_config.bpr_correction;
	} else if (strcmp(key, "bpr_threshold") == 0) {
		*value = (int)g_app_config.bpr_threshold;
	} else if (strcmp(key, "ffc_correction") == 0) {
		*value = g_app_config.ffc_correction;
	} else if (strcmp(key, "ffc_startup_enable") == 0) {
        *value = g_app_config.ffc_startup_enable;
	} else if (strcmp(key, "ffc_shading_enable") == 0) {
        *value = g_app_config.ffc_shading_enable;
	} else if (strcmp(key, "shutter_interval_sec") == 0) {
		*value = (int)g_app_config.shutter_interval_sec;
	} else if (strcmp(key, "shutter_close_wait_ms") == 0) {
		*value = (int)g_app_config.shutter_close_wait_ms;
	} else if (strcmp(key, "tdc_sensor_enable") == 0) {
		*value = g_app_config.tdc_sensor_enable;
	} else if (strcmp(key, "tdc_lens_enable") == 0) {
		*value = g_app_config.tdc_lens_enable;
	} else if (strcmp(key, "tdc_interval_sec") == 0) {
		*value = (int)g_app_config.tdc_interval_sec;
	} else if (strcmp(key, "agc_histogram_p1_p99_enable") == 0) {
		*value = g_app_config.agc_histogram_p1_p99_enable;
	} else if (cfg_histogram_index(key) >= 0) {
		*value = (int)g_app_config.histogram_p1_p99.temporal_previous_percent;
	} else {
		return -1;
	}
    return 0;
}

static void app_config_request_agc(void)
{
    if (agc_mode_request(g_app_config.agc_weighted_enable ? AGC_MODE_WEIGHTED_CPU : g_app_config.agc_histogram_p1_p99_enable ?
        AGC_MODE_HISTOGRAM_P1_P99_CPU : AGC_MODE_OFF) != 0)
        app_config_print_restart_required();
}

static int app_config_update_text_impl(const char *key, const char *value_text)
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
    if (cfg_histogram_index(key) >= 0 &&
        agc_histogram_p1_p99_validate_params(&g_app_config.histogram_p1_p99) != 0) {
        printf("Histogram requires low percentile < high percentile\n");
        g_app_config = old_config;
        return -1;
    }
    if (strncmp(key, "agc_weighted_", 13) == 0 &&
        agc_weighted_validate_params(&g_app_config.weighted) != 0) {
        printf("Weighted band requires low percentile < high percentile\n");
        g_app_config = old_config;
        return -1;
    }
    if (cfg_raw_temporal_key(key) >= 0 &&
        raw_temporal_denoise_validate(&g_app_config.raw_temporal) != 0) {
        printf("Invalid RAW denoise combination: kernel must be 3/5/9; hysteresis must be below motion threshold\n");
        g_app_config = old_config;
        return -1;
    }
	if (app_config_save() != 0) {
		g_app_config = old_config;
		return -1;
	}

    if (cfg_raw_temporal_key(key) >= 0) {
        ret = raw_temporal_denoise_set_params(&g_app_config.raw_temporal);
        printf("RAW denoise saved; applies on next frame (no restart)\n");
    } else if (strcmp(key, "runtime_skip_frames") == 0) {
        liveview_set_runtime_skip_frames(g_app_config.runtime_skip_frames);
        printf("Runtime skip saved. Applies on the next frame.\n");
    } else if (!strcmp(key, "tdc_sensor_enable") || !strcmp(key, "tdc_lens_enable") ||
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
        ffc_set_startup_enabled(g_app_config.ffc_startup_enable);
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
    } else if (strcmp(key, "bpr_correction") == 0 || strcmp(key, "nuc_correction") == 0) {
        int is_bpr = strcmp(key, "bpr_correction") == 0;
        const char *name = is_bpr ? "BPR" : "NUC";
        ret = is_bpr ? liveview_set_bpr_enabled(g_app_config.bpr_correction) :
                       liveview_set_nuc_enabled(g_app_config.nuc_correction);
        if (ret < 0) {
            printf("%s CFG saved, but runtime apply failed; check runtime status\n", name);
            return ret;
        }
        if (ret == 1) {
            printf("%s CFG saved; Liveview is stopped\n", name);
            app_config_print_restart_required();
        } else {
            printf("%s on/off saved and applied (no restart)\n", name);
        }
    } else if (cfg_histogram_index(key) >= 0) {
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
    } else if (strcmp(key, "pseudo_color_mode") == 0) {
        ret = pseudo_request_mode(g_app_config.pseudo_color_mode);
        if (ret != 0) return ret;
        printf("Pseudo color saved; applies on next display frame (no restart)\n");
    } else {
        app_config_print_restart_required();
    }
	return 0;
}

int app_config_update_int(const char *key, int value)
{
    char text[32];
    snprintf(text, sizeof(text), "%d", value);
    return app_config_update_text(key, text);
}

static int app_config_show_file(void)
{
    APP_CONFIG_VALUES view=cfg_snapshot();


	printf("============================================================\n");
	printf("Current CFG\n");
	printf("Path : %s\n", APP_CONFIG_PATH);
	printf("============================================================\n");

    printf("\n[RAW Preprocessing]\n");
    for (unsigned int i = 0; i < RAW_CFG_COUNT; ++i) {
        printf("%s=%u\n", raw_items[i].key,
            *cfg_raw_value(&view.raw_temporal, i));
    }
	printf("\n[Liveview]\n");
	printf("1. %-31s = %u (%s)\n", "output_mode",
	       view.output_mode,
	       view.output_mode == 1U ? "RTSP" : "UVC");
	printf("2. %-31s = %u fps\n", "fps", view.fps);
	printf("3. %-31s = %u frames\n", "startup_skip_frames",
	       view.startup_skip_frames);
	printf("4. %-31s = %u frames after FPS selection\n", "runtime_skip_frames",
	       view.runtime_skip_frames);

	printf("5. %-31s = %d (%s)\n", "liveview_mirror",
	       view.liveview_mirror,
	       view.liveview_mirror ? "on" : "off");

	printf("6. %-31s = %d (%s)\n", "pseudo_color_mode",
	       view.pseudo_color_mode, pseudo_mode_name(view.pseudo_color_mode));
	printf("\n[BPR]\n");
	printf("1. %-31s = %d (%s)\n", "bpr_correction",
	       view.bpr_correction,
	       view.bpr_correction ? "on" : "off");
	printf("2. %-31s = %u RAW8 DN\n", "bpr_threshold",
	       view.bpr_threshold);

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
    printf("Weighted Mapping: CFG=%s, runtime=%s; RAW12, bins=1024, redistribution=on\n",
        view.agc_weighted_enable ? "on" : "off", agc_weighted_is_enabled() ? "on" : "off");
    printf("Clip=%.1f, Gain High=%.1f, Low=%.1f, High Span=%u DN, Fast Optimize=%s (%u%%)\n",
        view.weighted.clip_tenths / 10.0, view.weighted.gain_limit_tenths / 10.0,
        view.weighted.gain_limit_low_tenths / 10.0, view.weighted.gain_limit_high_span_dn,
        view.weighted.fast_optimize_enable ? "on" : "off",
        view.weighted.fast_optimize_strength_percent);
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

	value = app_config_read_option();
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
	value = app_config_read_option();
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

static const char *app_config_output_mode_name(unsigned int mode)
{
	return mode == 1U ? "RTSP" : "UVC";
}

static int app_config_prompt_output_mode(void)
{
    APP_CONFIG_VALUES view=cfg_snapshot();
	int value;

	printf("Output mode (0: UVC, 1: RTSP, pending CFG: %s)\n",
	       app_config_output_mode_name(view.output_mode));
	value = app_config_read_option();
	if (value == -1 || value == MENU_OPTION_REFRESH) {
		return 0;
	}
	if (value != 0 && value != 1) {
		printf("Invalid output mode, enter 0 or 1; keep pending CFG %s\n",
		       app_config_output_mode_name(view.output_mode));
		return -1;
	}

	return app_config_update_int("output_mode", value);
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
		printf("1. FPS\n");
		printf("2. Startup skip frames\n");
		printf("3. Runtime skip frames (after FPS selection)\n");
		printf("4. Output mode (UVC / RTSP)\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("runtime: output=%s, fps=%u, startup skip=%u, runtime skip=%u\n",
		       app_config_output_mode_name(liveview_get_output_mode()),
		       liveview_get_fps(), liveview_get_startup_skip_frames(),
		       liveview_get_runtime_skip_frames());
		printf("pending CFG: output=%s, fps=%u, startup skip=%u, runtime skip=%u\n",
		       app_config_output_mode_name(view.output_mode),
		       view.fps, view.startup_skip_frames,
		       view.runtime_skip_frames);
		option = app_config_read_option();
		switch (option) {
		case 1:
			ret = app_config_prompt_int("FPS", "fps",
				(int)view.fps, 1, INT_MAX, "");
			break;
		case 2:
			ret = app_config_prompt_int("Startup skip frames",
				"startup_skip_frames",
				(int)view.startup_skip_frames,
				0, INT_MAX, "");
			break;
		case 3:
			ret = app_config_prompt_int("Runtime skip frames",
				"runtime_skip_frames",
				(int)view.runtime_skip_frames,
				0, INT_MAX, "");
			break;
		case 4:
			ret = app_config_prompt_output_mode();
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
		printf("BPR on/off applies immediately; other settings require restart.\n");
		printf("1. BPR on/off\n");
		printf("2. Bright/Dark BPR threshold (RAW8 DN)\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("runtime: BPR=%s, threshold=%u RAW8 DN\n",
		       bpr_is_enabled() ? "on" : "off", bpr_get_threshold());
		printf("pending CFG: BPR=%s, threshold=%u RAW8 DN\n",
		       view.bpr_correction ? "on" : "off", view.bpr_threshold);

		option = app_config_read_option();
		switch (option) {
		case 1:
			ret = app_config_prompt_bool("BPR", "bpr_correction",
				view.bpr_correction);
			break;
		case 2:
			ret = app_config_prompt_int("Bright/Dark BPR threshold",
				"bpr_threshold",
				(int)view.bpr_threshold,
				0, 100, " RAW8 DN");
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

		option = app_config_read_option();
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

		option = app_config_read_option();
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

		option = app_config_read_option();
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
		printf("Histogram P1/P99 AGC (CPU) setting\n");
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
		printf("Parameter changes apply on the next Histogram frame and reset temporal history; no restart.\n");
		printf("AGC selection applies on next completed RAW frame boundary; no restart.\n");

		option = app_config_read_option();
		switch (option) {
		case 1:
			ret = app_config_prompt_bool(
				"Histogram P1/P99 AGC (CPU)",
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
        "agc_weighted_fast_optimize_enable", "agc_weighted_fast_optimize_strength_percent",
        "agc_weighted_band_weight", "agc_weighted_band_low_percentile",
        "agc_weighted_band_high_percentile"};
    int option, ret = 0;
    for (;;) {
        APP_CONFIG_VALUES view=cfg_snapshot();
        printf("----------------------------------------\nWeighted Mapping AGC (CPU) setting\n");
    printf("Weighted Mapping: CFG=%s, runtime=%s; RAW12, bins=1024, redistribution=on\n",
        view.agc_weighted_enable ? "on" : "off", agc_weighted_is_enabled() ? "on" : "off");
    printf("Clip=%.1f, Gain High=%.1f, Low=%.1f, High Span=%u DN, Fast Optimize=%s (%u%%)\n",
        view.weighted.clip_tenths / 10.0, view.weighted.gain_limit_tenths / 10.0,
        view.weighted.gain_limit_low_tenths / 10.0, view.weighted.gain_limit_high_span_dn,
        view.weighted.fast_optimize_enable ? "on" : "off",
        view.weighted.fast_optimize_strength_percent);
        printf("1. Weighted Mapping on/off (mutually exclusive with Histogram)\n");
        printf("2. Clip Limit (0 off, 0.1..100.0)\n");
        printf("3. Gain Limit High (0 off, 0.1..4.0 Gray/RAW12 DN)\n");
        printf("4. Gain Limit Low (0..4.0 Gray/RAW12 DN)\n");
        printf("5. Gain Limit High Span (0 fixed High, 1..4095 RAW12 DN)\n");
        printf("6. Fast Optimize on/off\n");
        printf("7. Fast Optimize Strength (0..200%%)\n");
        printf("8. CDF Band Weight (%.1f; 1.0 off, 1.1..4.0)\n", view.weighted.band_weight_tenths / 10.0);
        printf("9. CDF Band Low Percentile (P%u)\n", view.weighted.band_low_percentile);
        printf("10. CDF Band High Percentile (P%u)\n", view.weighted.band_high_percentile);
        printf("0. Back\nFixed: 1024 bins, redistribution on; LUT/Gain Smooth previous=90%%.\n");
        option = app_config_read_option();
        if (option == 0 || option == -1) return ret;
        if (option == MENU_OPTION_REFRESH) continue;
        if (option < 1 || (unsigned)option > sizeof(keys)/sizeof(keys[0])) { printf("Invalid option\n"); continue; }
        if (option == 1 || option == 6) {
            ret = app_config_prompt_bool(option == 1 ? "Weighted Mapping" : "Fast Optimize",
                keys[option - 1], option == 1 ? view.agc_weighted_enable :
                (int)view.weighted.fast_optimize_enable);
        } else {
            char text[64];
            int read = app_config_read_value_text(text, sizeof(text));
            if (read < 0) return ret;
            if (read > 0) ret = app_config_update_text(keys[option - 1], text);
        }
    }
}

static int app_config_raw_denoise_group_menu_run(const char *title,
    const char *help, unsigned int first, unsigned int count)
{
    int option, ret = 0;
    while (1) {
        APP_CONFIG_VALUES view=cfg_snapshot();
        unsigned int i;
        printf("----------------------------------------\n%s\n", title);
        for (i = 0; i < count; ++i)
            printf("%u. %s = %u\n", i + 1U, raw_items[first + i].label,
                *cfg_raw_value(&view.raw_temporal, first + i));
        printf("%s\n", help);
        printf("Parameters apply on next frame; no restart.\n0. Back\n");
        option = app_config_read_option();
        if (option == 0 || option == -1) return ret;
        if (option == MENU_OPTION_REFRESH) continue;
        if (option < 1 || option > (int)count) {
            printf("Invalid option\n");
            continue;
        }
        i = first + (unsigned int)option - 1U;
        if (raw_items[i].minimum == 0 && raw_items[i].maximum == 1)
            ret = app_config_prompt_bool(raw_items[i].label, raw_items[i].key,
                *cfg_raw_value(&view.raw_temporal, i));
        else
            ret = app_config_prompt_int(raw_items[i].label, raw_items[i].key,
                (int)*cfg_raw_value(&view.raw_temporal, i),
                raw_items[i].minimum, raw_items[i].maximum, "");
    }
}

static int app_config_raw_preprocessing_menu_run(void)
{
    int option, ret = 0;
    while (1) {
        APP_CONFIG_VALUES view=cfg_snapshot();
        printf("----------------------------------------\n");
        printf("RAW Preprocessing\n");
        printf("TDC/NUC/FFC -> Corrected RAW -> Spatial/Temporal DNS -> DNS RAW -> AGC\n");
        printf("1. Spatial mean filter settings (enable=%u)\n", view.raw_temporal.spatial_enable);
        printf("2. Legacy Temporal settings (enable=%u)\n", view.raw_temporal.legacy_enable);
        printf("3. Temporal smoothing + RAW bypass settings (enable=%u)\n", view.raw_temporal.motion_protection_enable);
        printf("4. Reset RAW denoise defaults (all filters off)\n");
        printf("0. Back\n");
        option = app_config_read_option();
        switch (option) {
        case 1:
            ret = app_config_raw_denoise_group_menu_run("Spatial mean filter settings",
                "Enter 3 for 3x3, 5 for 5x5, or 9 for 9x9. All pixels in the window have equal weight.",
                RAW_SPATIAL_FIRST, RAW_LEGACY_FIRST - RAW_SPATIAL_FIRST);
            break;
        case 2:
            ret = app_config_raw_denoise_group_menu_run("Legacy Temporal settings",
                "History shift: 1=50%, 2=75%, 3=87.5% previous.\n"
                "Small changes are averaged; large changes pass through. History correction limit caps the change due to averaging.",
                RAW_LEGACY_FIRST, RAW_MOTION_FIRST - RAW_LEGACY_FIRST);
            break;
        case 3:
            ret = app_config_raw_denoise_group_menu_run("Temporal smoothing + RAW bypass settings",
                "History weight uses tenths of a percent (0..990). Example: 900 = 90.0%.\n"
                "Runs after Legacy Temporal when both are enabled.\n"
                "Require hysteresis < RAW threshold. History correction is limited relative to the current frame.",
                RAW_MOTION_FIRST, (unsigned int)RAW_CFG_COUNT - RAW_MOTION_FIRST);
            break;
        case 4: {
            liveview_control_lock(); cfg_lock();
            RAW_TEMPORAL_DENOISE_PARAMS old = g_app_config.raw_temporal;
            RAW_TEMPORAL_DENOISE_PARAMS defaults = RAW_TEMPORAL_DENOISE_DEFAULTS;
            g_app_config.raw_temporal = defaults;
            ret = app_config_save();
            if (ret) g_app_config.raw_temporal = old;
            else ret = raw_temporal_denoise_set_params(&defaults);
            cfg_unlock(); liveview_control_unlock();
            break;
        }
        case 0: case -1: return ret;
        case MENU_OPTION_REFRESH: break;
        default: printf("Invalid option\n"); break;
        }
    }
}

static int app_config_agc_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;
	APP_CONFIG_VALUES old_config;

	while (running) {
		printf("----------------------------------------\n");
		printf("AGC setting\n");
		printf("1. Histogram P1/P99 AGC (CPU) setting\n");
		printf("2. Weighted Mapping AGC (CPU) setting\n");
		printf("3. Disable all AGC\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("selected runtime AGC: %s\n",
		       agc_mode_name(agc_mode_get()));

		printf("Histogram and Weighted Mapping are mutually exclusive\n");
		printf("Histogram / Weighted / Off switch at completed RAW frame boundaries; no restart.\n");
		printf("pipeline: after RAW snapshot, before VideoProc\n");

		option = app_config_read_option();
		switch (option) {
		case 1:
			ret = app_config_histogram_p1_p99_menu_run();
			break;
		case 2:
			ret = app_config_weighted_menu_run();
			break;
		case 3:
            liveview_control_lock(); cfg_lock();
			old_config = g_app_config;
			g_app_config.agc_histogram_p1_p99_enable = 0;
			g_app_config.agc_weighted_enable = 0;
			ret = app_config_save();
			if (ret == 0) {
				app_config_request_agc();
			} else {
				g_app_config = old_config;
			}
            cfg_unlock(); liveview_control_unlock();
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
		printf("8. RAW Preprocessing\n");
		printf("9. Show current tiffany_thermal.cfg\n");
		printf("10. Generate tiffany_thermal.cfg\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");

		option = app_config_read_option();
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
			ret = app_config_raw_preprocessing_menu_run();
			break;
		case 9:
			ret = app_config_show_file();
			break;
		case 10:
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

static int app_config_save_impl(void)
{
	FILE *fp = NULL;
#if defined(__LINUX)
	int dir_fd;
#endif

	if (g_app_config_uploaded) {
		printf("Application CFG uploaded; restart Liveview before saving individual settings\n");
		return -1;
	}
	cfg_initialize_from_runtime();
	if (cfg_make_dir() != 0) {
		return -1;
	}

	/*
	 * Keep the current config intact until a complete replacement has been
	 * written and synchronized on the same filesystem.
	 */
	fp = fopen(APP_CONFIG_TEMP_PATH, "w");
	if (fp == 0) {
		printf("open config temp (%s) fail: %s\n",
		       APP_CONFIG_TEMP_PATH, strerror(errno));
		return -1;
	}

	fprintf(fp, "# Tiffany thermal user settings\n");

	fprintf(fp, "fps=%u\n", g_app_config.fps);
	fprintf(fp, "output_mode=%u\n", g_app_config.output_mode);
	fprintf(fp, "liveview_mirror=%d\n", g_app_config.liveview_mirror);
	fprintf(fp, "pseudo_color_mode=%d\n", g_app_config.pseudo_color_mode);

	fprintf(fp, "startup_skip_frames=%u\n",
		g_app_config.startup_skip_frames);
	fprintf(fp, "runtime_skip_frames=%u\n",
		g_app_config.runtime_skip_frames);
	if (g_app_config.sensor_gsk == SENSOR_GSK_OFF)
		fprintf(fp, "sensor_gsk=off\n");
	else
		fprintf(fp, "sensor_gsk=0x%04X\n", (unsigned int)g_app_config.sensor_gsk);
	fprintf(fp, "nuc_correction=%d\n", g_app_config.nuc_correction);
	fprintf(fp, "bpr_correction=%d\n", g_app_config.bpr_correction);
	fprintf(fp, "bpr_threshold=%u\n", g_app_config.bpr_threshold);
	fprintf(fp, "ffc_correction=%d\n", g_app_config.ffc_correction);
    fprintf(fp, "ffc_startup_enable=%d\n", g_app_config.ffc_startup_enable);
    fprintf(fp, "ffc_shading_enable=%d\n", g_app_config.ffc_shading_enable);
	fprintf(fp, "shutter_interval_sec=%u\n",
		g_app_config.shutter_interval_sec);
	fprintf(fp, "shutter_close_wait_ms=%u\n",
		g_app_config.shutter_close_wait_ms);
	fprintf(fp, "tdc_sensor_enable=%d\n", g_app_config.tdc_sensor_enable);
	fprintf(fp, "tdc_lens_enable=%d\n", g_app_config.tdc_lens_enable);
	fprintf(fp, "tdc_interval_sec=%u\n",
		g_app_config.tdc_interval_sec);
	fprintf(fp, "tdc_sensor_reference_temperature_c=%.1f\n", g_app_config.tdc_sensor_reference_temperature_tenths / 10.0);
	fprintf(fp, "tdc_lens_reference_temperature_c=%.1f\n", g_app_config.tdc_lens_reference_temperature_tenths / 10.0);
	fprintf(fp, "agc_histogram_p1_p99_enable=%d\n",
		g_app_config.agc_histogram_p1_p99_enable);
	fprintf(fp, "agc_histogram_p1_p99_temporal_previous_percent=%u\n",
		g_app_config.histogram_p1_p99.temporal_previous_percent);

    for (unsigned i = 1; i < HIST_CFG_COUNT; ++i) {
        fprintf(fp, "%s=%u\n", histogram_items[i].key,
            *cfg_histogram_value(&g_app_config.histogram_p1_p99, i));
    }
    fprintf(fp, "agc_weighted_enable=%d\n", g_app_config.agc_weighted_enable);
    fprintf(fp, "agc_weighted_clip_limit=%.1f\n", g_app_config.weighted.clip_tenths / 10.0);
    fprintf(fp, "agc_weighted_gain_limit=%.1f\n", g_app_config.weighted.gain_limit_tenths / 10.0);
    fprintf(fp, "agc_weighted_gain_limit_low=%.1f\n", g_app_config.weighted.gain_limit_low_tenths / 10.0);
    fprintf(fp, "agc_weighted_gain_limit_high_span_dn=%u\n", g_app_config.weighted.gain_limit_high_span_dn);
    fprintf(fp, "agc_weighted_fast_optimize_enable=%u\n", g_app_config.weighted.fast_optimize_enable);
    fprintf(fp, "agc_weighted_fast_optimize_strength_percent=%u\n", g_app_config.weighted.fast_optimize_strength_percent);
    fprintf(fp, "agc_weighted_band_weight=%.1f\n", g_app_config.weighted.band_weight_tenths / 10.0);
    fprintf(fp, "agc_weighted_band_low_percentile=%u\n", g_app_config.weighted.band_low_percentile);
    fprintf(fp, "agc_weighted_band_high_percentile=%u\n", g_app_config.weighted.band_high_percentile);
    for (unsigned int i = 0; i < RAW_CFG_COUNT; ++i) {
        fprintf(fp, "%s=%u\n", raw_items[i].key,
            *cfg_raw_value(&g_app_config.raw_temporal, i));
    }
	if (ferror(fp)) {
		printf("write config temp (%s) fail\n", APP_CONFIG_TEMP_PATH);
		goto save_fail;
	}
	if (fflush(fp) != 0) {
		printf("flush config temp (%s) fail: %s\n",
		       APP_CONFIG_TEMP_PATH, strerror(errno));
		goto save_fail;
	}

#if defined(__LINUX)
	if (fsync(fileno(fp)) != 0) {
		printf("sync config temp (%s) fail: %s\n",
		       APP_CONFIG_TEMP_PATH, strerror(errno));
		goto save_fail;
	}
#endif

	if (fclose(fp) != 0) {
		fp = NULL;
		printf("close config temp (%s) fail: %s\n",
		       APP_CONFIG_TEMP_PATH, strerror(errno));
		goto save_fail;
	}
	/* fclose() has consumed the stream even when it reports an error. */
	fp = NULL;

	if (rename(APP_CONFIG_TEMP_PATH, APP_CONFIG_PATH) != 0) {
		printf("replace config (%s) fail: %s\n",
		       APP_CONFIG_PATH, strerror(errno));
		goto save_fail;
	}

#if defined(__LINUX)
	/* Best effort: persist the directory entry created by rename(). */
	dir_fd = open(APP_CONFIG_DIR, O_RDONLY);
	if (dir_fd < 0) {
		printf("open config directory (%s) for sync fail: %s\n",
		       APP_CONFIG_DIR, strerror(errno));
	} else {
		if (fsync(dir_fd) != 0) {
			printf("sync config directory (%s) fail: %s\n",
			       APP_CONFIG_DIR, strerror(errno));
		}
		if (close(dir_fd) != 0) {
			printf("close config directory (%s) fail: %s\n",
			       APP_CONFIG_DIR, strerror(errno));
		}
	}
#endif

	printf("config saved: %s\n", APP_CONFIG_PATH);
	return 0;

save_fail:
	if (fp != NULL && fclose(fp) != 0) {
		printf("close failed config temp (%s) fail: %s\n",
		       APP_CONFIG_TEMP_PATH, strerror(errno));
	}
	if (remove(APP_CONFIG_TEMP_PATH) != 0 && errno != ENOENT) {
		printf("remove config temp (%s) fail: %s\n",
		       APP_CONFIG_TEMP_PATH, strerror(errno));
	}
	return -1;
}

int app_config_load(void) { int ret; cfg_lock(); ret=app_config_load_impl(); cfg_unlock(); return ret; }
int app_config_save(void) { int ret; cfg_lock(); ret=app_config_save_impl(); cfg_unlock(); return ret; }
int app_config_startup_gsk(void) { return cfg_snapshot().sensor_gsk; }

const char *app_config_set_sensor_gsk(uint16_t value)
{
	const char *error = NULL;
	uint16_t previous, actual;

	if (value > ATTO_GSK_MAX)
		return "INVALID_GSK_VALUE";

	liveview_control_lock();
	cfg_lock();
	if (g_app_config_uploaded) {
		error = "SENSOR_GSK_CFG_RESTART_REQUIRED";
		goto done;
	}
	if (liveview_read_gsk(&previous) != 0) {
		error = "SENSOR_GSK_READ_FAILED";
		goto done;
	}
	if (liveview_write_gsk(value) != 0) {
		error = "SENSOR_GSK_WRITE_FAILED";
	} else {
		cfg_initialize_from_runtime();
		int saved_gsk = g_app_config.sensor_gsk;
		g_app_config.sensor_gsk = value;
		if (app_config_save_impl() != 0) {
			g_app_config.sensor_gsk = saved_gsk;
			error = "SENSOR_GSK_CFG_SAVE_FAILED";
		}
	}
	if (error && (liveview_read_gsk(&actual) != 0 || actual != previous) &&
	    liveview_write_gsk(previous) != 0) {
		printf("GSK restore to 0x%04X failed after %s\n", (unsigned int)previous, error);
		error = "SENSOR_GSK_RESTORE_FAILED";
	}
done:
	cfg_unlock();
	liveview_control_unlock();
	return error;
}

int app_config_get_int(const char *key,int *value) { int ret; cfg_lock(); ret=app_config_get_int_impl(key,value); cfg_unlock(); return ret; }
int app_config_update_text(const char *key,const char *value)
{
    int ret;
    if (!key || !value) return -1;
    liveview_control_lock();
    cfg_lock(); ret=app_config_update_text_impl(key,value); cfg_unlock();
    liveview_control_unlock();
    return ret;
}

static const APP_CONFIG_SETTING config_settings[] = {
    {"output_mode","Liveview","restart_disconnect",0,1,1},
    {"liveview_mirror","Display","restart",0,1,1},
    {"pseudo_color_mode","Display","frame",0,3,1},
    {"fps","Liveview","restart",1,LIVEVIEW_MAX_UVC_FPS,1},
    {"startup_skip_frames","Liveview","restart",0,2147483647,1},
    {"runtime_skip_frames","Liveview","frame",0,2147483647,1},
    {"nuc_correction","NUC","immediate",0,1,1},
    {"bpr_correction","BPR","immediate",0,1,1},
    {"bpr_threshold","BPR","restart",0,2147483647,1},
    {"shutter_interval_sec","FFC","immediate",0,2147483647,1},
    {"shutter_close_wait_ms","FFC","immediate",1,2147483647,1},
    {"ffc_correction","FFC","immediate",0,1,1},
    {"ffc_startup_enable","FFC","next_start",0,1,1},
    {"ffc_shading_enable","FFC","frame",0,1,1},
    {"tdc_sensor_enable","TDC","immediate",0,1,1},
    {"tdc_lens_enable","TDC","immediate",0,1,1},
    {"tdc_interval_sec","TDC","restart",1,2147483647,1},
    {"tdc_sensor_reference_temperature_c","TDC","immediate",
        TDC_MIN_REFERENCE_TEMPERATURE_TENTHS / 10.0, TDC_MAX_REFERENCE_TEMPERATURE_TENTHS / 10.0,0.1},
    {"tdc_lens_reference_temperature_c","TDC","immediate",
        TDC_MIN_REFERENCE_TEMPERATURE_TENTHS / 10.0, TDC_MAX_REFERENCE_TEMPERATURE_TENTHS / 10.0,0.1},
    {"agc_histogram_p1_p99_enable","AGC","frame",0,1,1},
    {"agc_histogram_p1_p99_temporal_previous_percent","Histogram","frame",0,99,1},
    {"agc_histogram_p1_p99_percentile_low","Histogram","frame",0,99,1},
    {"agc_histogram_p1_p99_percentile_high","Histogram","frame",1,100,1},
    {"agc_histogram_p1_p99_minimum_span_dn","Histogram","frame",0,4095,1},
    {"agc_weighted_enable","AGC","frame",0,1,1},
    {"agc_weighted_clip_limit","Weighted","frame",0,100,0.1},
    {"agc_weighted_gain_limit","Weighted","frame",0,4,0.1},
    {"agc_weighted_gain_limit_low","Weighted","frame",0,4,0.1},
    {"agc_weighted_gain_limit_high_span_dn","Weighted","frame",0,4095,1},
    {"agc_weighted_fast_optimize_enable","Weighted","frame",0,1,1},
    {"agc_weighted_fast_optimize_strength_percent","Weighted","frame",0,200,1},
    {"agc_weighted_band_weight","Weighted","frame",1,4,0.1},
    {"agc_weighted_band_low_percentile","Weighted","frame",0,99,1},
    {"agc_weighted_band_high_percentile","Weighted","frame",1,100,1},
    {"raw_temporal_denoise_spatial_enable","Denoise","frame",0,1,1},
    {"raw_temporal_denoise_spatial_kernel_size","Denoise","frame",3,9,1},
    {RAW_LEGACY_ENABLE_KEY,"Denoise","frame",0,1,1},
    {"raw_temporal_denoise_threshold_dn","Denoise","frame",1,16383,1},
    {"raw_temporal_denoise_history_shift","Denoise","frame",1,3,1},
    {"raw_temporal_denoise_legacy_history_limit_dn","Denoise","frame",0,16383,1},
    {"raw_temporal_denoise_motion_protection_enable","Denoise","frame",0,1,1},
    {"raw_temporal_denoise_motion_history_permille","Denoise","frame",0,990,1},
    {"raw_temporal_denoise_motion_strong_threshold_dn","Denoise","frame",2,16383,1},
    {"raw_temporal_denoise_motion_hysteresis_dn","Denoise","frame",0,16383,1},
    {"raw_temporal_denoise_motion_hold_frames","Denoise","frame",0,255,1},
    {"raw_temporal_denoise_motion_history_limit_dn","Denoise","frame",0,16383,1},
};
size_t app_config_setting_count(void) { return sizeof(config_settings)/sizeof(config_settings[0]); }
const APP_CONFIG_SETTING *app_config_setting(size_t index)
{ return index<app_config_setting_count() ? &config_settings[index] : NULL; }
static int cfg_get_text_locked(const char *key,char *out,size_t capacity)
{
    int value;
    if (!key || !out || !capacity) return -1;
    cfg_initialize_from_runtime();
    if (!strcmp(key,"agc_weighted_clip_limit")) snprintf(out,capacity,"%.1f",g_app_config.weighted.clip_tenths/10.0);
    else if (!strcmp(key,"agc_weighted_gain_limit")) snprintf(out,capacity,"%.1f",g_app_config.weighted.gain_limit_tenths/10.0);
    else if (!strcmp(key,"agc_weighted_gain_limit_low")) snprintf(out,capacity,"%.1f",g_app_config.weighted.gain_limit_low_tenths/10.0);
    else if (!strcmp(key,"agc_weighted_band_weight")) snprintf(out,capacity,"%.1f",g_app_config.weighted.band_weight_tenths/10.0);
    else if (!strcmp(key,"tdc_sensor_reference_temperature_c")) snprintf(out,capacity,"%.1f",g_app_config.tdc_sensor_reference_temperature_tenths / 10.0);
    else if (!strcmp(key,"tdc_lens_reference_temperature_c")) snprintf(out,capacity,"%.1f",g_app_config.tdc_lens_reference_temperature_tenths / 10.0);
    else { if (app_config_get_int_impl(key,&value)) return -1; snprintf(out,capacity,"%d",value); }
    return 0;
}
int app_config_get_text(const char *key,char *out,size_t capacity)
{ int ret; cfg_lock(); ret=cfg_get_text_locked(key,out,capacity); cfg_unlock(); return ret; }
int app_config_set_remote(const char *key,const char *text)
{
    const APP_CONFIG_SETTING *setting=NULL;
    char *end;
    double value;
    if (!key || !text) return -1;
    for (size_t i=0;i<app_config_setting_count();++i)
        if (!strcmp(key,config_settings[i].key)) { setting=&config_settings[i]; break; }
    if (!setting) return -1;
    errno=0; value=strtod(text,&end);
    if (end==text || *end || errno || !isfinite(value) || value<setting->minimum || value>setting->maximum) return -1;
    return app_config_update_text(key,text);
}

const char *app_config_path(void) { return APP_CONFIG_PATH; }

int app_config_install_file(const char *temporary)
{
    int ret;
    cfg_lock();
    ret = config_file_commit(temporary, APP_CONFIG_PATH);
    if (!ret) {
        g_app_config_uploaded = 1;
        printf("uploaded application CFG saved: %s; restart required\n", APP_CONFIG_PATH);
    }
    cfg_unlock();
    return ret;
}
