#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "config_internal.h"
#include "config_file.h"
#include "../Correction/TDC/tdc.h"
#include "../Pipeline/liveview.h"

#include <errno.h>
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


#ifndef APP_CONFIG_DIR
#define APP_CONFIG_DIR "/mnt/userdata"
#endif
#ifndef APP_CONFIG_LEGACY_PATH
#define APP_CONFIG_LEGACY_PATH "/mnt/app/isp/tiffany_thermal.cfg"
#endif
#ifndef APP_CONFIG_PATH
#define APP_CONFIG_PATH APP_CONFIG_DIR "/tiffany_thermal.cfg"
#endif
#define APP_CONFIG_TEMP_PATH APP_CONFIG_PATH ".new"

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
void cfg_lock(void) { pthread_once(&g_config_once,cfg_init_mutex); pthread_mutex_lock(&g_config_lock); }
void cfg_unlock(void) { pthread_mutex_unlock(&g_config_lock); }

APP_CONFIG_VALUES g_app_config;

/* Prevent a menu save from replacing an uploaded file with pre-restart values. */
int g_app_config_uploaded;

/* Missing or invalid CFG fields may only have a default in memory. */
static int cfg_profile_complete;

static FILE *cfg_open_read(const char *path)
{
	FILE *fp = fopen(path, "rb");
	unsigned char bom[3];

	if (fp && (fread(bom, 1, sizeof(bom), fp) != sizeof(bom) ||
	           memcmp(bom, "\xef\xbb\xbf", sizeof(bom))))
		rewind(fp);
	return fp;
}

/* Read existing profiles without exposing a second setting in the API. */
static const char legacy_spatial_nr_key[] = "mesh_filter_strength";

static int cfg_read_pair(FILE *fp, char *line, int size, char **key, char **value)
{
	/* Consume the entire line even if it is invalid. Never interpret a suffix
	 * of a truncated or binary line as a second setting. */
	for (;;) {
		int ch, length = 0, invalid = 0;
		while ((ch = fgetc(fp)) != EOF && ch != '\n') {
			if (!ch || length == size - 1) invalid = 1;
			else line[length++] = (char)ch;
		}
		if (invalid) return -1;
		if (ch == EOF && !length) return 0;
		line[length] = '\0';
		char *name = cfg_trim(line);
		if (!*name || *name == '#') continue;
		char *equal = strchr(name, '=');
		if (!equal) return -1;
		*equal = '\0';
		*key = cfg_trim(name);
		*value = cfg_trim(equal + 1);
		return **key ? 1 : -1;
	}
}

int cfg_read_startup(APP_CONFIG_VALUES *startup)
{
	/* Never seed the runtime defaults here. Missing sensor overrides mean
	 * leave the driver values alone, just as in cfg_read_profile(). */
	char line[512], *key, *value;
	int pair, valid = 1, have_skip = 0, have_wait = 0;

	memset(startup, 0, sizeof(*startup));
	cfg_reset_sensor_overrides(startup);
	cfg_lock();
	FILE *fp = cfg_open_read(APP_CONFIG_PATH);
	if (fp) {
		while ((pair = cfg_read_pair(fp, line, sizeof(line), &key, &value)) != 0) {
			if (pair < 0) {
				valid = 0;
				continue;
			}
			if (!strcmp(key, "fps")) {
				if (cfg_store_pair(startup, key, value) != 0) startup->fps = 0;
				continue;
			}
			if (!strcmp(key, "startup_skip_frames")) have_skip = 1;
			else if (!strcmp(key, "shutter_close_wait_ms")) have_wait = 1;
			else if (strcmp(key, "ffc_startup_enable") && strncmp(key, "sensor_", 7))
				continue;
			if (cfg_store_pair(startup, key, value) < 0) valid = 0;
		}
		if (ferror(fp)) startup->fps = 0;
		if (fclose(fp) != 0) startup->fps = 0;
	}
	cfg_unlock();
	return valid && startup->fps && have_skip && have_wait && startup->ffc_startup_enable;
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

APP_CONFIG_VALUES cfg_snapshot(void)
{
    APP_CONFIG_VALUES result;
    cfg_lock(); cfg_initialize_from_runtime(); result=g_app_config; cfg_unlock();
    return result;
}

enum cfg_read_mode { CFG_STARTUP, CFG_UPLOAD };

static int cfg_has_key(const unsigned char *present, const char *key)
{
	size_t index = cfg_setting_index(key);
	return index < app_config_setting_count() && present[index];
}

/* Both callers parse a private candidate. Startup tolerates damaged settings,
 * while an upload must validate before anything on disk can be replaced. */
static int cfg_read_profile(FILE *fp, APP_CONFIG_VALUES *config, enum cfg_read_mode mode)
{
	char line[512], *key, *value;
	int pair, recognized = 0, valid = 1;
	int shared_tdc_reference = TDC_DEFAULT_REFERENCE_TEMPERATURE_TENTHS;
	int shared_tdc_enable = 0;
	int spatial_nr = -1;
	unsigned char present[app_config_setting_count()];
	memset(present, 0, sizeof(present));

	*config = g_app_config;
	cfg_reset_sensor_overrides(config);
	cfg_profile_defaults(config);
	while ((pair = cfg_read_pair(fp, line, sizeof(line), &key, &value)) != 0) {
		if (pair < 0) {
			if (mode == CFG_UPLOAD) return APP_CONFIG_INVALID_SETTING;
			valid = 0;
			continue;
		}
		int stored;
		if (!strcmp(key, legacy_spatial_nr_key))
			stored = cfg_store_pair(config, "spatial_nr_strength", value);
		else if (!strcmp(key, "tdc_reference_temperature_c"))
			stored = cfg_parse_tdc_reference_temperature(value, &shared_tdc_reference);
		else if (!strcmp(key, "tdc_correction"))
			stored = cfg_parse_switch(value, &shared_tdc_enable);
		else
			stored = cfg_store_pair(config, key, value);

		if (stored < 0 || !*value) {
			if (mode == CFG_UPLOAD) {
				printf("reject uploaded CFG: invalid %s=%s\n", key, value);
				if (!strcmp(key, "fps")) return APP_CONFIG_INVALID_FPS;
				if (!strncmp(key, "sensor_", 7)) return APP_CONFIG_INVALID_SENSOR;
				return APP_CONFIG_INVALID_SETTING;
			}
			valid = 0;
			if (!strcmp(key, "fps")) {
				config->fps = LIVEVIEW_MIN_UVC_FPS;
				printf("invalid cfg fps=%s, using default %u FPS\n", value, config->fps);
			} else {
				printf("invalid cfg %s=%s\n", key, value);
			}
			continue;
		}
		if (stored > 0) continue; /* Unknown keys from other firmware versions. */
		recognized = 1;
		size_t index = cfg_setting_index(key);
		if (index < sizeof(present)) present[index] = 1;
		if (!strcmp(key, "spatial_nr_strength")) spatial_nr = config->spatial_nr_strength;
	}
	if (ferror(fp)) return -1;
	if (!recognized && mode == CFG_UPLOAD) return APP_CONFIG_INVALID_SETTING;

	/* Explicit keys win over their legacy equivalents in either order. */
	if (spatial_nr >= 0) config->spatial_nr_strength = spatial_nr;
	if (!cfg_has_key(present, "tdc_sensor_reference_temperature_c"))
		config->tdc_sensor_reference_temperature_tenths = shared_tdc_reference;
	if (!cfg_has_key(present, "tdc_lens_reference_temperature_c"))
		config->tdc_lens_reference_temperature_tenths = shared_tdc_reference;
	if (!cfg_has_key(present, "tdc_sensor_enable")) config->tdc_sensor_enable = shared_tdc_enable;
	if (!cfg_has_key(present, "tdc_lens_enable")) config->tdc_lens_enable = shared_tdc_enable;

	if (agc_weighted_validate_params(&config->weighted)) {
		if (mode == CFG_UPLOAD) return APP_CONFIG_INVALID_SETTING;
		valid = 0;
		printf("Invalid Adaptive Gain range, keeping previous limits\n");
		config->weighted.adaptive_min_tenths = g_app_config.weighted.adaptive_min_tenths;
		config->weighted.adaptive_max_tenths = g_app_config.weighted.adaptive_max_tenths;
	}
	if (agc_histogram_p1_p99_validate_params(&config->histogram_p1_p99)) {
		if (mode == CFG_UPLOAD) return APP_CONFIG_INVALID_SETTING;
		valid = 0;
		printf("Invalid Histogram percentile combination, keeping previous Histogram parameters\n");
		config->histogram_p1_p99 = g_app_config.histogram_p1_p99;
	}
	if (mode == CFG_STARTUP) cfg_profile_complete = valid && !memchr(present, 0, sizeof(present));
	return 0;
}

static int app_config_load_impl(void)
{
	FILE *fp;
	APP_CONFIG_VALUES loaded_config;
	cfg_initialize_from_runtime();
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
		cfg_reset_sensor_overrides(&g_app_config);
		cfg_profile_defaults(&g_app_config);
		g_app_config.spatial_nr_strength = SPATIAL_NR_DEFAULT;
		if (app_config_save() != 0) {
			return -1;
		}
		return cfg_apply_runtime(&g_app_config);
	}

	int result = cfg_read_profile(fp, &loaded_config, CFG_STARTUP);
	if (fclose(fp) || result) return -1;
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
	} else if (strcmp(key, "output_route") == 0) {
		*value = g_app_config.output_route;
	} else if (!strcmp(key, "mipi_source")) {
		*value = g_app_config.mipi_source;
	} else if (strcmp(key, "liveview_mirror") == 0) {
		*value = g_app_config.liveview_mirror;
	} else if (strcmp(key, "pseudo_color_mode") == 0) {
		*value = g_app_config.pseudo_color_mode;
	} else if (strcmp(key, "temporal_nr_strength") == 0) {
		*value = g_app_config.temporal_nr_strength;
	} else if (strcmp(key, "spatial_nr_strength") == 0) {
		*value = g_app_config.spatial_nr_strength;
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

int app_config_update_int(const char *key, int value)
{
    char text[32];
    snprintf(text, sizeof(text), "%d", value);
    return app_config_update_text(key, text);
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
	fprintf(fp, "output_route=%d\n", g_app_config.output_route);
	fprintf(fp, "mipi_source=%d\n", g_app_config.mipi_source);
	fprintf(fp, "pseudo_color_mode=%d\n", g_app_config.pseudo_color_mode);
	fprintf(fp, "temporal_nr_strength=%d\n", g_app_config.temporal_nr_strength);
	fprintf(fp, "spatial_nr_strength=%d\n", g_app_config.spatial_nr_strength);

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

	cfg_profile_complete = 1;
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

/* Caller holds cfg_lock. Only skip persistence, never a hardware retry,
 * a runtime pattern clear or an explicit Save from the menu. */
int cfg_save_if_changed(const APP_CONFIG_VALUES *previous)
{
	if (cfg_profile_complete && !g_app_config_uploaded && !memcmp(previous, &g_app_config, sizeof(*previous)) &&
	    access(APP_CONFIG_PATH, F_OK) == 0)
		return 0;
	return app_config_save_impl();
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
		APP_CONFIG_VALUES saved = g_app_config;
		g_app_config.sensor[field] = value;
		if (cfg_save_if_changed(&saved) != 0) {
			g_app_config = saved;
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
    OUTPUT_ERROR error = {0};
    return cfg_update_text(key, value, &error);
}

int cfg_update_text(const char *key, const char *value, OUTPUT_ERROR *error)
{
    int ret;
    if (!key || !value) return -1;
    liveview_control_lock();
    cfg_lock(); ret=app_config_update_text_impl(key,value,error); cfg_unlock();
    liveview_control_unlock();
    return ret;
}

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

const char *app_config_path(void) { return APP_CONFIG_PATH; }

static int cfg_validate_upload(const char *path)
{
	FILE *fp = cfg_open_read(path);
	APP_CONFIG_VALUES candidate;
	if (!fp) return -1;
	int result = cfg_read_profile(fp, &candidate, CFG_UPLOAD);
	return fclose(fp) ? -1 : result;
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
