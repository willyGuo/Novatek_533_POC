#include "config_internal.h"
#include "../Correction/TDC/tdc.h"
#include "../Pipeline/liveview.h"

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>


const char *const output_names[] = {"UVC Only", "MIPI DSI Only", "UVC + MIPI DSI"};

const char *const noise_level_names[] = {"Off", "Low", "Medium", "High"};

const HIST_CFG_ITEM histogram_items[] = {
    {"agc_histogram_p1_p99_temporal_previous_percent", "Temporal smoothing previous (%)", offsetof(AGC_HISTOGRAM_P1_P99_PARAMS, temporal_previous_percent), 0, 99},
    {"agc_histogram_p1_p99_percentile_low", "Low percentile (%)", offsetof(AGC_HISTOGRAM_P1_P99_PARAMS, percentile_low), 0, 99},
    {"agc_histogram_p1_p99_percentile_high", "High percentile (%)", offsetof(AGC_HISTOGRAM_P1_P99_PARAMS, percentile_high), 1, 100},
    {"agc_histogram_p1_p99_minimum_span_dn", "Minimum span (RAW12 DN; 0 off)", offsetof(AGC_HISTOGRAM_P1_P99_PARAMS, minimum_span_dn), 0, 4095},
};

int cfg_histogram_index(const char *key)
{
    for (unsigned int i=0; i<HIST_CFG_COUNT; ++i)
        if (!strcmp(key, histogram_items[i].key)) return (int)i;
    return -1;
}
uint32_t *cfg_histogram_value(AGC_HISTOGRAM_P1_P99_PARAMS *p, unsigned int i)
{
    return (uint32_t *)((unsigned char *)p + histogram_items[i].offset);
}

char *cfg_trim(char *str)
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

int cfg_parse_fps(const char *value, unsigned int *fps)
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

int cfg_parse_tdc_enable(const char *text, int *enabled)
{
	long value;
	if (cfg_parse_long(text, &value) || value < 0 || value > 1) return -1;
	*enabled = (int)value;
	return 0;
}

int cfg_parse_tdc_reference_temperature(const char *text, int *temperature)
{
	int64_t tenths;
	if (cfg_parse_tenths(text, TDC_MIN_REFERENCE_TEMPERATURE_TENTHS,
	                     TDC_MAX_REFERENCE_TEMPERATURE_TENTHS, &tenths)) return -1;
	*temperature = (int)tenths;
	return 0;
}

int cfg_store_pair(APP_CONFIG_VALUES *config, const char *key, const char *value)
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
	} else if (strcmp(key, "output_route") == 0) {
		if (cfg_parse_long(value, &int_value) || int_value < LIVEVIEW_OUTPUT_UVC ||
		    int_value > LIVEVIEW_OUTPUT_BOTH) return -1;
		config->output_route = (int)int_value;
	} else if (!strcmp(key, "mipi_source")) {
		if (cfg_parse_long(value, &int_value) || int_value < 0 || int_value > LIVEVIEW_MIPI_BPR)
			return -1;
		config->mipi_source = (int)int_value;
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
	} else if (strcmp(key, "spatial_nr_strength") == 0) {
		if (cfg_parse_long(value, &int_value) || int_value < SPATIAL_NR_OFF || int_value > SPATIAL_NR_HIGH)
			return -1;
		config->spatial_nr_strength = (int)int_value;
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

static const APP_CONFIG_SETTING config_settings[] = {
#define CFG_SETTING(index, module, param, key, group, apply, low, high, step) \
    {#key, group, apply, low, high, step},
#include "config_settings.def"
#undef CFG_SETTING
};

size_t app_config_setting_count(void) { return sizeof(config_settings)/sizeof(config_settings[0]); }
const APP_CONFIG_SETTING *app_config_setting(size_t index)
{ return index<app_config_setting_count() ? &config_settings[index] : NULL; }

int app_config_set_remote(const char *key,const char *text,OUTPUT_ERROR *error)
{
    const APP_CONFIG_SETTING *setting=NULL;
    char *end;
    double value;
    *error = (OUTPUT_ERROR){0};
    if (!key || !text) return -1;
    for (size_t i=0;i<app_config_setting_count();++i)
        if (!strcmp(key,config_settings[i].key)) { setting=&config_settings[i]; break; }
    if (!setting) return -1;
    errno=0; value=strtod(text,&end);
    if (end==text || *end || errno || !isfinite(value) || value<setting->minimum || value>setting->maximum) return -1;
    return cfg_update_text(key,text,error);
}
