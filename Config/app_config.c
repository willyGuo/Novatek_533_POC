#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "app_config.h"
#include "../Pipeline/menu.h"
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
#include "../ISP/videoproc/videoproc_isp.h"
#include "../ISP/menu.h"
#include "../Pipeline/liveview.h"
#include "../ISP/Pseudo/pseudo.h"

#define APP_CONFIG_DIR "/mnt/userdata"
#define APP_CONFIG_LEGACY_PATH "/mnt/app/isp/tiffany_thermal.cfg"
#define APP_CONFIG_PATH APP_CONFIG_DIR "/tiffany_thermal.cfg"
#define APP_CONFIG_TEMP_PATH APP_CONFIG_PATH ".new"
#define SENSOR_OVERRIDE_OFF (-1)

typedef struct {
	int initialized;
	unsigned int fps;
	int liveview_mirror;
	int pseudo_color_mode;
	int temporal_nr_strength;
	unsigned int startup_skip_frames;
	int sensor[ATTO_SENSOR_COUNT];
	int nuc_correction;
	int bpr_correction;
	int runtime_bpr_enable;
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

/* Publish a single preset after a successful save. The RAW producer never
 * takes the CFG lock or observes a half-updated enable/strength pair. */
static unsigned temporal_nr_strength = TEMPORAL_NR_DEFAULT;
static const char *const temporal_nr_names[] = {"Off", "Low", "Medium", "High"};

unsigned app_config_temporal_nr_strength(void)
{
	return __atomic_load_n(&temporal_nr_strength, __ATOMIC_RELAXED);
}

static void cfg_apply_temporal_nr(const APP_CONFIG_VALUES *config)
{
	__atomic_store_n(&temporal_nr_strength, (unsigned)config->temporal_nr_strength, __ATOMIC_RELAXED);
}

/* Prevent a menu save from replacing an uploaded file with pre-restart values. */
static int g_app_config_uploaded;

typedef struct { const char *key, *label; size_t offset; int min, max; } HIST_CFG_ITEM;
static const HIST_CFG_ITEM histogram_items[] = {
    {"agc_histogram_p1_p99_temporal_previous_percent", "Temporal smoothing previous (%)", offsetof(AGC_HISTOGRAM_P1_P99_PARAMS, temporal_previous_percent), 0, 99},
    {"agc_histogram_p1_p99_percentile_low", "Low percentile (%)", offsetof(AGC_HISTOGRAM_P1_P99_PARAMS, percentile_low), 0, 99},
    {"agc_histogram_p1_p99_percentile_high", "High percentile (%)", offsetof(AGC_HISTOGRAM_P1_P99_PARAMS, percentile_high), 1, 100},
    {"agc_histogram_p1_p99_minimum_span_dn", "Minimum span (RAW12 DN; 0 off)", offsetof(AGC_HISTOGRAM_P1_P99_PARAMS, minimum_span_dn), 0, 4095},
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

static FILE *cfg_open_read(const char *path)
{
	FILE *fp = fopen(path, "rb");
	unsigned char bom[3];

	if (fp && (fread(bom, 1, sizeof(bom), fp) != sizeof(bom) ||
	           memcmp(bom, "\xef\xbb\xbf", sizeof(bom))))
		rewind(fp);
	return fp;
}

static int cfg_read_pair(FILE *fp, char *line, int size, char **key, char **value)
{
	while (fgets(line, size, fp)) {
		char *name = cfg_trim(line);
		if (!*name || *name == '#') continue;
		char *equal = strchr(name, '=');
		if (!equal) continue;
		*equal = '\0';
		*key = cfg_trim(name);
		*value = cfg_trim(equal + 1);
		return 1;
	}
	return 0;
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

static void cfg_reset_sensor_overrides(APP_CONFIG_VALUES *config)
{
	for (unsigned i = 0; i < ATTO_SENSOR_COUNT; ++i)
		config->sensor[i] = SENSOR_OVERRIDE_OFF;
}

static void cfg_initialize_from_runtime(void)
{
	if (g_app_config.initialized) {
		return;
	}

	memset(&g_app_config, 0, sizeof(g_app_config));
	cfg_reset_sensor_overrides(&g_app_config);
	g_app_config.fps = liveview_get_fps();
	g_app_config.liveview_mirror = liveview_get_mirror();
	g_app_config.pseudo_color_mode = pseudo_get_mode();
	g_app_config.temporal_nr_strength = (int)app_config_temporal_nr_strength();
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

static int cfg_parse_fps(const char *value, unsigned int *fps)
{
	long parsed;
	if (cfg_parse_long(value, &parsed) || !liveview_fps_supported(parsed))
		return -1;
	*fps = (unsigned int)parsed;
	return 0;
}

static int cfg_parse_tenths(const char *text, int64_t min, int64_t max, int64_t *out)
{
    char *end;
    double value, scaled;
    errno = 0;
    value = strtod(text, &end);
    if (end == text || errno || !isfinite(value)) return -1;
    while (*end == ' ' || *end == '\t') end++;
    if (*end) return -1;
    scaled = value * 10.0;
    if (!isfinite(scaled) || scaled < min || scaled > max) return -1;
    double rounded = round(scaled);
    if (fabs(scaled - rounded) > 0.000001) return -1;
    *out = (int64_t)rounded;
    return 0;
}

static int cfg_weighted_tenths(const char *text, uint32_t max, uint32_t *out)
{
    int64_t tenths;
    if (cfg_parse_tenths(text, 0, max, &tenths) != 0) return -1;
    *out = (uint32_t)tenths;
    return 0;
}

static int cfg_parse_tdc_enable(const char *text, int *enabled)
{
	long value;
	if (cfg_parse_long(text, &value) || value < 0 || value > 1) return -1;
	*enabled = (int)value;
	return 0;
}

static int cfg_parse_tdc_reference_temperature(const char *text, int *temperature)
{
	int64_t tenths;
	if (cfg_parse_tenths(text, TDC_MIN_REFERENCE_TEMPERATURE_TENTHS,
	                     TDC_MAX_REFERENCE_TEMPERATURE_TENTHS, &tenths)) return -1;
	*temperature = (int)tenths;
	return 0;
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
            if (cfg_weighted_tenths(value, UINT32_MAX, &params.gain_limit_tenths)) return -1;
        } else if (strcmp(key, "agc_weighted_gain_limit_low") == 0) {
            if (cfg_weighted_tenths(value, UINT32_MAX, &params.gain_limit_low_tenths)) return -1;
        } else if (strcmp(key, "agc_weighted_gain_limit_high_span_dn") == 0) {
            if (cfg_parse_long(value, &int_value) || int_value < 0 || int_value > 4095) return -1;
            params.gain_limit_high_span_dn = (uint32_t)int_value;
        } else if (!strcmp(key, "agc_weighted_hot_memory_enable")) {
            if (cfg_parse_long(value, &int_value) || int_value < 0 || int_value > 1) return -1;
            params.hot_memory_enable = (uint32_t)int_value;
        } else if (!strcmp(key, "agc_weighted_adaptive_gain_enable")) {
            if (cfg_parse_long(value, &int_value) || int_value < 0 || int_value > 1) return -1;
            params.adaptive_gain_enable = (uint32_t)int_value;
        } else if (!strcmp(key, "agc_weighted_adaptive_gain_min")) {
            if (cfg_weighted_tenths(value, 2550, &params.adaptive_min_tenths)) return -1;
        } else if (!strcmp(key, "agc_weighted_adaptive_gain_max")) {
            if (cfg_weighted_tenths(value, 2550, &params.adaptive_max_tenths)) return -1;
        } else if (!strcmp(key, "agc_weighted_adaptive_gain_target_span")) {
            if (cfg_parse_long(value, &int_value) || int_value < 1 || int_value > 255) return -1;
            params.adaptive_target_span = (uint32_t)int_value;
        } else return 1;
        config->weighted = params;
        return 0;
    }

	if (!strncmp(key, "sensor_", 7)) {
		for (unsigned i = 0; i < ATTO_SENSOR_COUNT; ++i) {
			if (strcmp(key + 7, atto_sensor_specs[i].name))
				continue;
			config->sensor[i] = SENSOR_OVERRIDE_OFF;
			if (!strcmp(value, "off"))
				return 0;
			if (value[0] != '0' || (value[1] != 'x' && value[1] != 'X') ||
			    cfg_parse_long(value, &int_value) || !atto_sensor_valid(i, int_value, LIVEVIEW_CAPTURE_FPS))
				return -1;
			config->sensor[i] = (int)int_value;
			return 0;
		}
		return 1;
	}
	if (strcmp(key, "fps") == 0) {
		return cfg_parse_fps(value, &config->fps);
	} else if (strcmp(key, "liveview_mirror") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 ||
		    (int_value != 0 && int_value != 1)) return -1;
		config->liveview_mirror = (int)int_value;
	} else if (strcmp(key, "pseudo_color_mode") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 || int_value < 0 || int_value > 3) return -1;
		config->pseudo_color_mode = (int)int_value;
	} else if (strcmp(key, "temporal_nr_strength") == 0) {
		if (cfg_parse_long(value, &int_value) || int_value < 0 || int_value > TEMPORAL_NR_HIGH)
			return -1;
		config->temporal_nr_strength = (int)int_value;
	} else if (strcmp(key, "startup_skip_frames") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 || int_value < 0) return -1;
		config->startup_skip_frames = (unsigned int)int_value;
	} else if (strcmp(key, "nuc_correction") == 0) {
		if (cfg_parse_long(value, &int_value) != 0) return -1;
		config->nuc_correction = int_value ? 1 : 0;
	} else if (strcmp(key, "bpr_correction") == 0) {
		if (cfg_parse_long(value, &int_value) != 0) return -1;
		config->bpr_correction = int_value ? 1 : 0;
	} else if (strcmp(key, "runtime_bpr_enable") == 0) {
		if (cfg_parse_long(value, &int_value) != 0 || (int_value != 0 && int_value != 1))
			return -1;
		config->runtime_bpr_enable = (int)int_value;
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
		return cfg_parse_tdc_enable(value, &config->tdc_sensor_enable);
	} else if (strcmp(key, "tdc_lens_enable") == 0) {
		return cfg_parse_tdc_enable(value, &config->tdc_lens_enable);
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
	    agc_weighted_set_params(&config->weighted) != 0) {
		return -1;
	}

	if (liveview_set_fps(config->fps) != 0) {
		apply_result = -1;
	}
	liveview_set_mirror(config->liveview_mirror);
	cfg_apply_temporal_nr(config);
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

static int app_config_load_impl(void)
{
	FILE *fp;
	char line[512];
	char *key, *value;
	APP_CONFIG_VALUES loaded_config;
	int shared_tdc_reference = TDC_DEFAULT_REFERENCE_TEMPERATURE_TENTHS;
	int sensor_reference_loaded = 0;
	int lens_reference_loaded = 0;
	int shared_tdc_enable = 0;
	int sensor_enable_loaded = 0;
	int lens_enable_loaded = 0;

	cfg_initialize_from_runtime();
	cfg_reset_sensor_overrides(&g_app_config);
	loaded_config = g_app_config;
	loaded_config.temporal_nr_strength = TEMPORAL_NR_DEFAULT;
	loaded_config.runtime_bpr_enable = 1; /* Older profiles used detection on every FFC. */

	int copied = config_file_copy_if_missing(APP_CONFIG_LEGACY_PATH, APP_CONFIG_PATH);
	if (copied < 0) {
		printf("application CFG migration failed: %s -> %s\n",
		       APP_CONFIG_LEGACY_PATH, APP_CONFIG_PATH);
		return -1;
	}
	if (copied > 0)
		printf("application CFG copied to %s\n", APP_CONFIG_PATH);

	fp = cfg_open_read(APP_CONFIG_PATH);
	if (fp == NULL) {
		if (errno != ENOENT) {
			printf("cannot open config %s: %s\n", APP_CONFIG_PATH, strerror(errno));
			return -1;
		}
		printf("config not found, create default: %s\n", APP_CONFIG_PATH);
		/* A restart can still have the previous file's TDC switches in memory. */
		g_app_config.tdc_sensor_enable = 0;
		g_app_config.tdc_lens_enable = 0;
		g_app_config.temporal_nr_strength = TEMPORAL_NR_DEFAULT;
		g_app_config.runtime_bpr_enable = 1;
		if (app_config_save() != 0) {
			return -1;
		}
		return cfg_apply_runtime(&g_app_config);
	}

	while (cfg_read_pair(fp, line, sizeof(line), &key, &value)) {
		int store_ret;

		if (!strcmp(key, "tdc_reference_temperature_c")) {
			store_ret = cfg_parse_tdc_reference_temperature(value, &shared_tdc_reference);
		} else if (!strcmp(key, "tdc_correction")) {
			store_ret = cfg_parse_tdc_enable(value, &shared_tdc_enable);
		} else {
			store_ret = cfg_store_pair(&loaded_config, key, value);
			if (store_ret == 0) {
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
		if (store_ret < 0 && !strcmp(key, "fps")) {
			loaded_config.fps = LIVEVIEW_MIN_UVC_FPS;
			printf("invalid cfg fps=%s, using default %u FPS\n", value, loaded_config.fps);
		} else if (store_ret < 0) {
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

    if (agc_weighted_validate_params(&loaded_config.weighted)) {
        printf("Invalid Adaptive Gain range, keeping previous limits\n");
        loaded_config.weighted.adaptive_min_tenths = g_app_config.weighted.adaptive_min_tenths;
        loaded_config.weighted.adaptive_max_tenths = g_app_config.weighted.adaptive_max_tenths;
    }
    if (agc_histogram_p1_p99_validate_params(&loaded_config.histogram_p1_p99) != 0) {
        printf("Invalid Histogram percentile combination; keeping previous Histogram parameters\n");
        loaded_config.histogram_p1_p99 = g_app_config.histogram_p1_p99;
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
    int histogram_index = cfg_histogram_index(key);
    if (histogram_index >= 0) {
        *value = (int)*cfg_histogram_value(&g_app_config.histogram_p1_p99,
            (unsigned)histogram_index);
        return 0;
    }
    if (strcmp(key, "agc_weighted_enable") == 0) {
        *value = g_app_config.agc_weighted_enable; return 0;
    }
    if (strcmp(key, "agc_weighted_gain_limit_high_span_dn") == 0) {
        *value = (int)g_app_config.weighted.gain_limit_high_span_dn; return 0;
    }
    if (!strcmp(key, "agc_weighted_hot_memory_enable")) {
        *value = (int)g_app_config.weighted.hot_memory_enable; return 0;
    }
    if (!strcmp(key, "agc_weighted_adaptive_gain_enable")) {
        *value = (int)g_app_config.weighted.adaptive_gain_enable; return 0;
    }
    if (!strcmp(key, "agc_weighted_adaptive_gain_target_span")) {
        *value = (int)g_app_config.weighted.adaptive_target_span; return 0;
    }
    if (strcmp(key, "fps") == 0) {
		*value = (int)g_app_config.fps;
	} else if (strcmp(key, "liveview_mirror") == 0) {
		*value = g_app_config.liveview_mirror;
	} else if (strcmp(key, "pseudo_color_mode") == 0) {
		*value = g_app_config.pseudo_color_mode;
	} else if (strcmp(key, "temporal_nr_strength") == 0) {
		*value = g_app_config.temporal_nr_strength;
	} else if (strcmp(key, "startup_skip_frames") == 0) {
		*value = (int)g_app_config.startup_skip_frames;
	} else if (strcmp(key, "nuc_correction") == 0) {
		*value = g_app_config.nuc_correction;
	} else if (strcmp(key, "bpr_correction") == 0) {
		*value = g_app_config.bpr_correction;
	} else if (strcmp(key, "runtime_bpr_enable") == 0) {
		*value = g_app_config.runtime_bpr_enable;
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
	} else {
		return -1;
	}
    return 0;
}

static void app_config_request_agc(void)
{
    agc_mode_request(g_app_config.agc_weighted_enable ? AGC_MODE_WEIGHTED :
        g_app_config.agc_histogram_p1_p99_enable ? AGC_MODE_HISTOGRAM_P1_P99 : AGC_MODE_OFF);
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
	if (app_config_save() != 0) {
		g_app_config = old_config;
		return -1;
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
    } else if (strcmp(key, "bpr_correction") == 0 || strcmp(key, "nuc_correction") == 0) {
        int is_bpr = strcmp(key, "bpr_correction") == 0;
        const char *name = is_bpr ? "Static BPR" : "NUC";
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
    } else if (!strcmp(key, "temporal_nr_strength")) {
        cfg_apply_temporal_nr(&g_app_config);
        printf("Temporal NR saved as %s. Applies on the next frame.\n",
               temporal_nr_names[g_app_config.temporal_nr_strength]);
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
	       view.temporal_nr_strength, temporal_nr_names[view.temporal_nr_strength]);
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
		printf("3. Temporal NR (%s)\n", temporal_nr_names[view.temporal_nr_strength]);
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
			ret = app_config_prompt_int("Temporal NR [0 Off, 1 Low, 2 Medium, 3 High]",
				"temporal_nr_strength", view.temporal_nr_strength, 0, TEMPORAL_NR_HIGH, "");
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
	APP_CONFIG_VALUES old_config;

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
	fprintf(fp, "liveview_mirror=%d\n", g_app_config.liveview_mirror);
	fprintf(fp, "pseudo_color_mode=%d\n", g_app_config.pseudo_color_mode);
	fprintf(fp, "temporal_nr_strength=%d\n", g_app_config.temporal_nr_strength);

	fprintf(fp, "startup_skip_frames=%u\n",
		g_app_config.startup_skip_frames);
	for (unsigned i = 0; i < ATTO_SENSOR_COUNT; ++i) {
		fprintf(fp, "sensor_%s=", atto_sensor_specs[i].name);
		if (g_app_config.sensor[i] == SENSOR_OVERRIDE_OFF)
			fprintf(fp, "off\n");
		else
			fprintf(fp, "0x%04X\n", (unsigned)g_app_config.sensor[i]);
	}
	fprintf(fp, "nuc_correction=%d\n", g_app_config.nuc_correction);
	fprintf(fp, "bpr_correction=%d\n", g_app_config.bpr_correction);
	fprintf(fp, "runtime_bpr_enable=%d\n", g_app_config.runtime_bpr_enable);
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
    fprintf(fp, "agc_weighted_hot_memory_enable=%u\n", g_app_config.weighted.hot_memory_enable);
    fprintf(fp, "agc_weighted_adaptive_gain_enable=%u\n", g_app_config.weighted.adaptive_gain_enable);
    fprintf(fp, "agc_weighted_adaptive_gain_min=%.1f\n", g_app_config.weighted.adaptive_min_tenths / 10.0);
    fprintf(fp, "agc_weighted_adaptive_gain_max=%.1f\n", g_app_config.weighted.adaptive_max_tenths / 10.0);
    fprintf(fp, "agc_weighted_adaptive_gain_target_span=%u\n", g_app_config.weighted.adaptive_target_span);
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
int app_config_startup_sensor(ATTO_SENSOR_FIELD field)
{
	return (unsigned)field < ATTO_SENSOR_COUNT ? cfg_snapshot().sensor[field] : SENSOR_OVERRIDE_OFF;
}

const char *app_config_set_sensor(ATTO_SENSOR_FIELD field, uint16_t value, int persist)
{
	const char *error = NULL;
	uint16_t previous, actual;

	liveview_control_lock();
	cfg_lock();
	cfg_initialize_from_runtime();
	if (persist && g_app_config_uploaded) {
		error = "CFG_RESTART_REQUIRED";
		goto done;
	}
	if (!atto_sensor_valid(field, value, LIVEVIEW_CAPTURE_FPS)) {
		error = "INVALID_VALUE";
		goto done;
	}
	if (liveview_read_sensor(field, &previous) != 0) {
		error = "READ_FAILED";
		goto done;
	}
	int result = liveview_write_sensor(field, value);
	if (result == ATTO_RESTORE_FAILED) {
		error = "RESTORE_FAILED";
		goto done;
	}
	if (result != 0) {
		error = "WRITE_FAILED";
	} else if (persist) {
		int saved = g_app_config.sensor[field];
		g_app_config.sensor[field] = value;
		if (app_config_save_impl() != 0) {
			g_app_config.sensor[field] = saved;
			error = "CFG_SAVE_FAILED";
		}
	}
	if (error && (liveview_read_sensor(field, &actual) != 0 || actual != previous) &&
	    liveview_write_sensor(field, previous) != 0) {
		printf("%s restore to 0x%04X failed after %s\n",
		       atto_sensor_specs[field].label, (unsigned)previous, error);
		error = "RESTORE_FAILED";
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
    {"liveview_mirror","Display","restart",0,1,1},
    {"pseudo_color_mode","Display","frame",0,3,1},
    {"temporal_nr_strength","Display","frame",0,3,1},
    {"fps","Liveview","restart",LIVEVIEW_MIN_UVC_FPS,LIVEVIEW_MAX_UVC_FPS,30},
    {"startup_skip_frames","Liveview","restart",0,2147483647,1},
    {"nuc_correction","NUC","immediate",0,1,1},
    {"bpr_correction","BPR","immediate",0,1,1},
    {"runtime_bpr_enable","BPR","immediate",0,1,1},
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
    {"agc_weighted_gain_limit","Weighted","frame",0,UINT32_MAX / 10.0,0.1},
    {"agc_weighted_gain_limit_low","Weighted","frame",0,UINT32_MAX / 10.0,0.1},
    {"agc_weighted_gain_limit_high_span_dn","Weighted","frame",0,4095,1},
    {"agc_weighted_hot_memory_enable","Weighted","frame",0,1,1},
    {"agc_weighted_adaptive_gain_enable","Weighted","frame",0,1,1},
    {"agc_weighted_adaptive_gain_min","Weighted","frame",0,255,0.1},
    {"agc_weighted_adaptive_gain_max","Weighted","frame",0,255,0.1},
    {"agc_weighted_adaptive_gain_target_span","Weighted","frame",1,255,1},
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
    else if (!strcmp(key,"agc_weighted_adaptive_gain_min")) snprintf(out,capacity,"%.1f",g_app_config.weighted.adaptive_min_tenths/10.0);
    else if (!strcmp(key,"agc_weighted_adaptive_gain_max")) snprintf(out,capacity,"%.1f",g_app_config.weighted.adaptive_max_tenths/10.0);
    else if (!strcmp(key,"agc_weighted_gain_limit_low")) snprintf(out,capacity,"%.1f",g_app_config.weighted.gain_limit_low_tenths/10.0);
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

static int cfg_validate_upload(const char *path)
{
	FILE *fp = cfg_open_read(path);
	char line[512], *key, *value;
	APP_CONFIG_VALUES candidate = g_app_config;
	if (!fp) return -1;
	cfg_reset_sensor_overrides(&candidate);

	while (cfg_read_pair(fp, line, sizeof(line), &key, &value)) {
		if (!strncmp(key, "sensor_", 7) && cfg_store_pair(&candidate, key, value) < 0) {
			printf("reject uploaded CFG: invalid %s=%s\n", key, value);
			fclose(fp);
			return APP_CONFIG_INVALID_SENSOR;
		}
		if ((!strcmp(key, "runtime_bpr_enable") || !strcmp(key, "temporal_nr_strength") ||
		     !strncmp(key, "agc_weighted_adaptive_gain_", sizeof("agc_weighted_adaptive_gain_") - 1)) &&
		    cfg_store_pair(&candidate, key, value) < 0) {
			fclose(fp);
			return -1;
		}
		if (!strcmp(key, "fps") && cfg_parse_fps(value, &candidate.fps)) {
			printf("reject uploaded CFG: invalid fps=%s (expected 30 or 60)\n", value);
			fclose(fp);
			return APP_CONFIG_INVALID_FPS;
		}
	}
	int read_error = ferror(fp);
	if (fclose(fp) || read_error || agc_weighted_validate_params(&candidate.weighted))
		return -1;
	return 0;
}

int app_config_install_file(const char *temporary)
{
    int ret;
    cfg_lock();
    cfg_initialize_from_runtime();
    ret = cfg_validate_upload(temporary);
    if (!ret) ret = config_file_commit(temporary, APP_CONFIG_PATH);
    if (!ret) {
        g_app_config_uploaded = 1;
        printf("uploaded application CFG saved: %s; restart required\n", APP_CONFIG_PATH);
    }
    cfg_unlock();
    return ret;
}
