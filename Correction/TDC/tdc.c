#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <pthread.h>
#ifdef __linux__
#include <unistd.h>
#endif
#include "tdc.h"
#include "../../Control/Menu/menu.h"
#include "tdc_diagnostic.h"
#include "tdc_files.h"
#include "../../Config/config_file.h"
#include "../../Pipeline/liveview.h"
#include "../../Device/SensorTemp/sensor_temp.h"
#include "../../Device/SensorTemp/vtemp_d.h"
#include "vendor_gfx.h"


#define TDC_DEFAULT_INTERVAL_SEC 60U
#define TDC_SETTINGS_RETRY_MS 1000U
#define TDC_CORRECTION_BANK_BYTES (2U * TDC_RAW_BYTES)
_Static_assert(sizeof(float) == 4, "TDC coefficient files contain float32 values");

typedef struct {
	HD_COMMON_MEM_VB_BLK blk;
	UINTPTR pa;
	void *va;
} TDC_BUFFER;

enum {
	TDC_OP_SUBTRACT = 1U,
	TDC_OP_ADD = 2U
};

static struct {
	TDC_BUFFER sensor;
	TDC_BUFFER lens;
	TDC_BUFFER correction[2];
	unsigned correction_ops[2]; /* Published with the corresponding bank. */
	TDC_BUFFER scratch;
} g_tdc;

static const struct {
	TDC_BUFFER *buffer;
	UINT32 size;
	int cpu_mapped;
} tdc_allocations[] = {
	{&g_tdc.sensor, TDC_TABLE_BYTES, 1},
	{&g_tdc.lens, TDC_TABLE_BYTES, 1},
	{&g_tdc.correction[0], TDC_CORRECTION_BANK_BYTES, 1},
	{&g_tdc.correction[1], TDC_CORRECTION_BANK_BYTES, 1},
	{&g_tdc.scratch, TDC_RAW_BYTES, 0},
};

static unsigned g_tdc_active_components;
static unsigned g_tdc_active_bank;
static pthread_mutex_t g_tdc_update_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_tdc_update_cond = PTHREAD_COND_INITIALIZER;
typedef struct {
	int sensor_tenths;
	int lens_tenths;
	unsigned components;
} TDC_SETTINGS;
static TDC_SETTINGS g_tdc_requested_settings = {
	.sensor_tenths = TDC_DEFAULT_REFERENCE_TEMPERATURE_TENTHS,
	.lens_tenths = TDC_DEFAULT_REFERENCE_TEMPERATURE_TENTHS,
	.components = 0
};
static TDC_SETTINGS g_tdc_applied_settings;
static struct {
	pthread_t thread;
	enum { TDC_IDLE, TDC_QUEUED, TDC_BUILDING, TDC_READY } state;
	int started;
	int paused;
	int stopping;
	int settings_pending;
	UINT64 settings_retry_after_ms;
	int ready_changes_dn;
	unsigned ready_components;
} g_tdc_update;
static void *tdc_update_worker(void *unused);
static UINT32 g_tdc_generation;
UINT32 tdc_correction_generation(void)
{
    return __atomic_load_n(&g_tdc_generation, __ATOMIC_RELAXED);
}
static int g_tdc_sensor_table_loaded;
static int g_tdc_lens_table_loaded;
static UINT32 g_tdc_interval_sec = TDC_DEFAULT_INTERVAL_SEC;
static void tdc_print_diagnostic(void);

static unsigned tdc_component_mask(int sensor, int lens)
{
	return (sensor ? TDC_COMPONENT_SENSOR : 0U) | (lens ? TDC_COMPONENT_LENS : 0U);
}

static unsigned tdc_loaded_components(void)
{
	return tdc_component_mask(g_tdc_sensor_table_loaded, g_tdc_lens_table_loaded);
}

static int tdc_read_table_file(const char *path, float *table)
{
	FILE *fp = fopen(path, "rb");
	if (!fp) {
		printf("Open TDC table failed: %s\n", path);
		return -1;
	}
	int exact = fread(table, 1, TDC_TABLE_BYTES, fp) == TDC_TABLE_BYTES &&
	            fgetc(fp) == EOF && !ferror(fp);
	if (fclose(fp) != 0 || !exact) {
		printf("TDC table must contain exactly %u bytes: %s\n", TDC_TABLE_BYTES, path);
		return -1;
	}

	/* A uint16 DN difference divided by the calibration minimum of 0.1 C. */
	for (UINT32 i = 0; i < TDC_RAW_PIXELS; ++i) {
		if (!isfinite(table[i]) || fabsf(table[i]) > 655350.0f) {
			printf("Invalid TDC slope in %s at pixel %u\n", path, i);
			return -1;
		}
	}
	return 0;
}

static int tdc_show_sensor_temperature(void)
{
	float temp_c;

	if (sensor_temp_read(&temp_c) != 0) {
		printf("Read Sensor Temperature fail\n");
		return -1;
	}

	printf("Current Sensor Temperature = %.4f C\n", temp_c);
	return 0;
}

static int tdc_show_lens_temperature(void)
{
	float temp_c;

	if (lens_temp_read(&temp_c) != 0) {
		printf("Read Lens Temperature fail\n");
		return -1;
	}

	printf("Current Lens Temperature = %.4f C\n", temp_c);
	return 0;
}

int tdc_menu_run(void)
{
	for (;;) {
		printf("----------------------------------------\n");
		printf("TDC menu\n");
		printf("1. Calibrate TDC (Toolkit)\n");
		printf("2. Reload TDC tables\n");
		printf("3. Show Sensor Temperature (ADC)\n");
		printf("4. Show Current Lens Temperature\n");
		printf("5. Run TDC GFX Diagnostic\n");
		printf("6. Show Sensor Temperature (VTEMP_D)\n");
		printf("0. Back\n");
		liveview_control_lock();
		printf("runtime: %s, Sensor table=%s, Lens table=%s, interval=%u sec\n",
		       liveview_tdc_can_load_tables() && tdc_is_active() ? "on" : "off",
		       g_tdc_sensor_table_loaded ? "loaded" : "not loaded",
		       g_tdc_lens_table_loaded ? "loaded" : "not loaded",
		       g_tdc_interval_sec);
		liveview_control_unlock();

		switch (menu_read_option()) {
		case 1:
			printf("Use Toolkit -> Serial Terminal -> Calibrate TDC\n");
			break;
		case 2:
			printf("Reload TDC: %s\n", liveview_reload_tdc_tables() ? "failed" : "applied");
			break;
		case 3: tdc_show_sensor_temperature(); break;
		case 4: tdc_show_lens_temperature(); break;
		case 5: tdc_print_diagnostic(); break;
		case 6: {
			VTEMP_D_READING reading;
			if (vtemp_d_read(&reading) == 0)
				printf("VTEMP_D = %.4f C (%u frames, age %u ms)\n",
				       (double)reading.celsius, reading.frames, reading.age_ms);
			else
				puts("VTEMP_D unavailable. Check Liveview and the 648x480 ATTO640 driver.");
			break;
		}
		case 0:
		case -1: return 0;
		case MENU_OPTION_REFRESH: break;
		default: printf("Invalid option\n"); break;
		}
	}
}

static unsigned tdc_active_components(void)
{
	return __atomic_load_n(&g_tdc_active_components, __ATOMIC_RELAXED);
}

int tdc_is_active(void)
{
	return tdc_active_components() != 0;
}

void tdc_set_interval_sec(UINT32 interval_sec)
{
	if (interval_sec == 0) {
		printf("TDC interval must be greater than 0 sec\n");
		return;
	}

	g_tdc_interval_sec = interval_sec;
	printf("TDC interval=%u sec\n", g_tdc_interval_sec);
}

UINT32 tdc_get_interval_sec(void)
{
	return g_tdc_interval_sec;
}

static int tdc_same_reference(TDC_SETTINGS a, TDC_SETTINGS b)
{
	return a.sensor_tenths == b.sensor_tenths && a.lens_tenths == b.lens_tenths;
}

static int tdc_same_settings(TDC_SETTINGS a, TDC_SETTINGS b)
{
	return a.components == b.components && tdc_same_reference(a, b);
}

void tdc_set_parameters(int sensor_enabled, int lens_enabled, int sensor_tenths, int lens_tenths)
{
	TDC_SETTINGS settings = {sensor_tenths, lens_tenths, tdc_component_mask(sensor_enabled, lens_enabled)};
	pthread_mutex_lock(&g_tdc_update_lock);
	if (!tdc_same_settings(settings, g_tdc_requested_settings)) {
		g_tdc_requested_settings.sensor_tenths = settings.sensor_tenths;
		g_tdc_requested_settings.lens_tenths = settings.lens_tenths;
		__atomic_store_n(&g_tdc_update.settings_pending, 1, __ATOMIC_RELAXED);
		__atomic_store_n(&g_tdc_requested_settings.components, settings.components, __ATOMIC_RELEASE);
		g_tdc_update.settings_retry_after_ms = 0;
		if (g_tdc_update.state == TDC_READY)
			g_tdc_update.state = TDC_IDLE;
	}
	pthread_mutex_unlock(&g_tdc_update_lock);
}

int tdc_get_correction_status(float *sensor, float *lens, unsigned *active_components)
{
	pthread_mutex_lock(&g_tdc_update_lock);
	unsigned active = tdc_active_components();
	TDC_SETTINGS settings = active ? g_tdc_applied_settings : g_tdc_requested_settings;
	int pending = active && !tdc_same_reference(settings, g_tdc_requested_settings);
	pthread_mutex_unlock(&g_tdc_update_lock);
	*sensor = settings.sensor_tenths / 10.0f;
	*lens = settings.lens_tenths / 10.0f;
	*active_components = active;
	return pending;
}

HD_RESULT init_thermal_TDC_mem(void)
{
	g_tdc_sensor_table_loaded = 0;
	g_tdc_lens_table_loaded = 0;
	__atomic_store_n(&g_tdc_active_components, 0, __ATOMIC_RELAXED);

	for (unsigned i = 0; i < sizeof(tdc_allocations) / sizeof(tdc_allocations[0]); ++i) {
		TDC_BUFFER *buffer = tdc_allocations[i].buffer;
		UINT32 size = tdc_allocations[i].size;
		HD_COMMON_MEM_VB_BLK blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, size, DDR_ID0);
		if (!blk || blk == HD_COMMON_MEM_VB_INVALID_BLK)
			return HD_ERR_NG;
		buffer->blk = blk;
		buffer->pa = hd_common_mem_blk2pa(blk);
		if (!buffer->pa)
			return HD_ERR_NG;
		if (tdc_allocations[i].cpu_mapped) {
			void *va = hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, buffer->pa, size);
			if (!va || va == (void *)-1)
				return HD_ERR_NG;
			buffer->va = va;
		}
	}

	/* The slopes are CPU-only; the GFX correction planes are built on the first update. */
	g_tdc_sensor_table_loaded = tdc_read_table_file(TDC_FILE_DCC, g_tdc.sensor.va) == 0;
	g_tdc_lens_table_loaded = tdc_read_table_file(TDC_FILE_LC, g_tdc.lens.va) == 0;
	int error = pthread_create(&g_tdc_update.thread, NULL, tdc_update_worker, NULL);
	if (error != 0) {
		printf("TDC update worker start failed: %d\n", error);
		return HD_ERR_NG;
	}
	g_tdc_update.started = 1;
	return HD_OK;
}

HD_RESULT exit_TDC_mem(void)
{
	if (g_tdc_update.started) {
		pthread_mutex_lock(&g_tdc_update_lock);
		g_tdc_update.stopping = 1;
		pthread_cond_signal(&g_tdc_update_cond);
		pthread_mutex_unlock(&g_tdc_update_lock);
		if (pthread_join(g_tdc_update.thread, NULL) != 0)
			return HD_ERR_NG;
		memset(&g_tdc_update, 0, sizeof(g_tdc_update));
	}

	for (unsigned i = 0; i < sizeof(tdc_allocations) / sizeof(tdc_allocations[0]); ++i) {
		TDC_BUFFER *buffer = tdc_allocations[i].buffer;
		if (buffer->va) {
			HD_RESULT ret = hd_common_mem_munmap(buffer->va, tdc_allocations[i].size);
			if (ret != HD_OK)
				return ret;
			buffer->va = NULL;
		}
		if (buffer->blk) {
			HD_RESULT ret = hd_common_mem_release_block(buffer->blk);
			if (ret != HD_OK)
				return ret;
			buffer->blk = 0;
		}
	}
	memset(&g_tdc, 0, sizeof(g_tdc));
	g_tdc_active_bank = 0;
	g_tdc_sensor_table_loaded = 0;
	g_tdc_lens_table_loaded = 0;
	__atomic_store_n(&g_tdc_active_components, 0, __ATOMIC_RELAXED);
	return HD_OK;
}

static int16_t tdc_clip_correction(float correction)
{
	if (correction > 32767.0f) {
		return 32767;
	}
	if (correction < -32768.0f) {
		return -32768;
	}

	return (int16_t)lroundf(correction);
}

static inline float tdc_drift_dn(const float *sensor_k, const float *lens_k, UINT32 pixel,
                                 float sensor_delta, float lens_delta)
{
	float drift = sensor_k ? sensor_k[pixel] * sensor_delta : 0.0f;
	if (lens_k)
		drift += lens_k[pixel] * lens_delta;
	return drift;
}

static void tdc_prepare_diagnostic(TDC_DIAGNOSTIC *result)
{
	*result = (TDC_DIAGNOSTIC){
		.reference_c = TDC_DEFAULT_REFERENCE_TEMPERATURE_TENTHS / 10.0f,
		.sensor_c = 30.0f,
		.lens_c = 21.0f,
		.raw_in_dn = 2000,
		.points = {
			{.sensor_k = 2.0f, .expected_drift_dn = 10, .expected_dn = 10},
			{.sensor_k = -2.0f, .expected_drift_dn = -10, .expected_dn = -10},
			{.lens_k = 1.5f, .expected_drift_dn = -6, .expected_dn = -6},
			{.lens_k = -1.5f, .expected_drift_dn = 6, .expected_dn = 6},
			{.sensor_k = 2.0f, .lens_k = 2.5f, .expected_dn = 0},
			{.sensor_k = 1.5f, .lens_k = 0.75f, .expected_drift_dn = 4.5f, .expected_dn = 5},
			{.sensor_k = -1.5f, .lens_k = -0.75f, .expected_drift_dn = -4.5f, .expected_dn = -5},
			{.sensor_k = 0.5f, .lens_k = 0.25f, .expected_drift_dn = 1.5f, .expected_dn = 2},
			{.expected_dn = 0},
			{.sensor_k = -1.0f, .lens_k = 0.625f, .expected_drift_dn = -7.5f, .expected_dn = -8},
		},
	};
	float sensor_delta = result->sensor_c - result->reference_c;
	float lens_delta = result->lens_c - result->reference_c;
	for (unsigned i = 0; i < TDC_DIAGNOSTIC_POINTS; ++i) {
		TDC_DIAGNOSTIC_POINT *point = &result->points[i];
		point->drift_dn = tdc_drift_dn(&point->sensor_k, &point->lens_k, 0U, sensor_delta, lens_delta);
		point->correction_dn = tdc_clip_correction(point->drift_dn);
		/* The synthetic inputs and expected drifts are exactly representable. */
		point->passed = point->drift_dn == point->expected_drift_dn &&
		                point->correction_dn == point->expected_dn;
	}
}

static void tdc_print_diagnostic(void)
{
	TDC_DIAGNOSTIC result;
	const char *error = liveview_run_tdc_diagnostic(&result);
	if (error) {
		printf("TDC GFX diagnostic failed: %s\n", error);
		return;
	}
	printf("TDC GFX diagnostic (synthetic data)\n");
	printf("Reference %.1f C  Sensor %.1f C  Lens %.1f C  Input %d DN\n",
	       result.reference_c, result.sensor_c, result.lens_c, result.raw_in_dn);
	printf("Pt  Sensor K   Lens K    Drift   Exp Drift  Corr  Exp Corr  Pred RAW  GFX RAW  Result\n");
	for (unsigned i = 0; i < TDC_DIAGNOSTIC_POINTS; ++i) {
		const TDC_DIAGNOSTIC_POINT *point = &result.points[i];
		printf("%2u  %8.3f  %7.3f  %7.3f  %9.3f  %4d  %8d  %8d  %7d  %s\n",
		       i + 1, point->sensor_k, point->lens_k, point->drift_dn,
		       point->expected_drift_dn, point->correction_dn, point->expected_dn,
		       result.raw_in_dn - point->correction_dn, point->gfx_raw_dn,
		       point->passed ? "PASS" : "FAIL");
	}
	printf("%u/%u passed. K in DN/C; predicted RAW = input - correction.\n",
	       result.passed, TDC_DIAGNOSTIC_POINTS);
}

int tdc_read_temperatures(float *sensor, float *lens)
{
	if (sensor && (sensor_temp_read(sensor) != 0 || !isfinite(*sensor)))
		return -1;
	if (lens && (lens_temp_read(lens) != 0 || !isfinite(*lens)))
		return -1;
	return 0;
}

static int tdc_read_correction_deltas(unsigned components, TDC_SETTINGS settings,
                                      float *sensor_delta, float *lens_delta)
{
	const float sensor_reference = settings.sensor_tenths / 10.0f;
	const float lens_reference = settings.lens_tenths / 10.0f;
	*sensor_delta = sensor_reference;
	*lens_delta = lens_reference;
	if (tdc_read_temperatures(
			(components & TDC_COMPONENT_SENSOR) ? sensor_delta : NULL,
			(components & TDC_COMPONENT_LENS) ? lens_delta : NULL) != 0)
		return -1;
	*sensor_delta -= sensor_reference;
	*lens_delta -= lens_reference;
	return 0;
}

static inline void tdc_split_correction(int16_t correction, UINT16 *positive, UINT16 *negative)
{
	*positive = correction > 0 ? (UINT16)correction : 0;
	*negative = correction < 0 ? (UINT16)(-(INT32)correction) : 0;
}

/* The inactive bank contains the positive plane followed by the negative plane. */
static int tdc_build_correction(unsigned components, float sensor_delta, float lens_delta,
                                const float *sensor_k, const float *lens_k)
{
	if (!components)
		return 0;
	if (!(components & TDC_COMPONENT_SENSOR))
		sensor_k = NULL;
	if (!(components & TDC_COMPONENT_LENS))
		lens_k = NULL;
	const UINT16 *front = g_tdc.correction[g_tdc_active_bank].va;
	unsigned back_bank = 1U - g_tdc_active_bank;
	UINT16 *back = g_tdc.correction[back_bank].va;
	UINT16 positive_or = 0, negative_or = 0;
	int changed = !tdc_is_active();

	for (UINT32 i = 0; i < TDC_RAW_PIXELS; ++i) {
		float drift = tdc_drift_dn(sensor_k, lens_k, i, sensor_delta, lens_delta);
		tdc_split_correction(tdc_clip_correction(drift), &back[i], &back[TDC_RAW_PIXELS + i]);
		positive_or |= back[i];
		negative_or |= back[TDC_RAW_PIXELS + i];
		if (!changed && (front[i] != back[i] || front[TDC_RAW_PIXELS + i] != back[TDC_RAW_PIXELS + i]))
			changed = 1;
	}

	if (changed) {
		if (hd_common_mem_flush_cache(back, TDC_CORRECTION_BANK_BYTES) != HD_OK)
			return -1;
		g_tdc.correction_ops[back_bank] =
			(positive_or ? TDC_OP_SUBTRACT : 0U) | (negative_or ? TDC_OP_ADD : 0U);
	}
	return changed;
}

/* Called with the update lock held, between frames or with RAW corrections excluded. */
static void tdc_publish_correction(TDC_SETTINGS settings, unsigned components, int changed)
{
	if (changed) {
		g_tdc_active_bank = 1U - g_tdc_active_bank;
		__atomic_add_fetch(&g_tdc_generation, 1U, __ATOMIC_RELAXED);
	}
	g_tdc_applied_settings = settings;
	__atomic_store_n(&g_tdc_update.settings_pending, 0, __ATOMIC_RELAXED);
	g_tdc_update.settings_retry_after_ms = 0;
	__atomic_store_n(&g_tdc_active_components, components, __ATOMIC_RELAXED);
}

static TDC_SETTINGS tdc_settings_snapshot(void)
{
	pthread_mutex_lock(&g_tdc_update_lock);
	TDC_SETTINGS settings = g_tdc_requested_settings;
	pthread_mutex_unlock(&g_tdc_update_lock);
	return settings;
}

static HD_RESULT tdc_publish_if_current(TDC_SETTINGS settings, unsigned components, int changed)
{
	pthread_mutex_lock(&g_tdc_update_lock);
	int current = tdc_same_settings(settings, g_tdc_requested_settings);
	if (current)
		tdc_publish_correction(settings, components, changed);
	pthread_mutex_unlock(&g_tdc_update_lock);
	return current ? HD_OK : HD_ERR_NG;
}

static int tdc_runtime_ready(void)
{
	return g_tdc.sensor.va && g_tdc.lens.va && g_tdc.correction[0].va &&
	       g_tdc.correction[1].va && g_tdc.scratch.pa;
}

static int tdc_build_from_temperature(TDC_SETTINGS settings, unsigned components)
{
	float sensor_delta, lens_delta;
	if (tdc_read_correction_deltas(components, settings, &sensor_delta, &lens_delta) != 0)
		return -1;
	return tdc_build_correction(components, sensor_delta, lens_delta, g_tdc.sensor.va, g_tdc.lens.va);
}

HD_RESULT tdc_update_correction_table(void)
{
	if (!tdc_runtime_ready())
		return HD_ERR_NG;

	TDC_SETTINGS settings = tdc_settings_snapshot();
	unsigned components = settings.components & tdc_loaded_components();
	int updated = tdc_build_from_temperature(settings, components);
	if (updated < 0)
		return HD_ERR_NG;
	return tdc_publish_if_current(settings, components, updated);
}

static void *tdc_update_worker(void *unused)
{
	(void)unused;
#ifdef __linux__
	(void)nice(5);
#endif
	pthread_mutex_lock(&g_tdc_update_lock);
	for (;;) {
		while (!g_tdc_update.stopping && g_tdc_update.state != TDC_QUEUED)
			pthread_cond_wait(&g_tdc_update_cond, &g_tdc_update_lock);
		if (g_tdc_update.stopping)
			break;

		/* Active bank and coefficients remain fixed until this job finishes. */
		TDC_SETTINGS settings = g_tdc_requested_settings;
		unsigned components = settings.components & tdc_loaded_components();
		g_tdc_update.state = TDC_BUILDING;
		pthread_mutex_unlock(&g_tdc_update_lock);
		int updated = tdc_build_from_temperature(settings, components);
		if (updated < 0)
			printf("TDC background update failed; keeping the current table\n");
		pthread_mutex_lock(&g_tdc_update_lock);
		g_tdc_update.state = TDC_IDLE;
		if (updated >= 0 && !g_tdc_update.paused && !g_tdc_update.stopping &&
		    tdc_same_settings(settings, g_tdc_requested_settings)) {
			if (updated || !tdc_same_settings(settings, g_tdc_applied_settings)) {
				g_tdc_update.ready_changes_dn = updated;
				g_tdc_update.ready_components = components;
				g_tdc_update.state = TDC_READY;
			} else {
				__atomic_store_n(&g_tdc_update.settings_pending, 0, __ATOMIC_RELAXED);
			}
		}
		pthread_cond_broadcast(&g_tdc_update_cond);
	}
	pthread_mutex_unlock(&g_tdc_update_lock);
	return NULL;
}

static int tdc_settings_change_correction(TDC_SETTINGS settings, unsigned components)
{
	return components != tdc_active_components() ||
	       ((components & TDC_COMPONENT_SENSOR) && settings.sensor_tenths != g_tdc_applied_settings.sensor_tenths) ||
	       ((components & TDC_COMPONENT_LENS) && settings.lens_tenths != g_tdc_applied_settings.lens_tenths);
}

int tdc_update_needed(void)
{
	/* The component setting also covers periodic work in progress. A
	 * pending edit still needs service when both components are off. */
	return __atomic_load_n(&g_tdc_requested_settings.components, __ATOMIC_ACQUIRE) != 0 ||
	       __atomic_load_n(&g_tdc_update.settings_pending, __ATOMIC_RELAXED);
}

int tdc_poll_update(int request, UINT64 now_ms)
{
	if (pthread_mutex_trylock(&g_tdc_update_lock) != 0)
		return 0;

	int queued = 0;
	if (g_tdc_update.started && !g_tdc_update.paused && !g_tdc_update.stopping) {
		if (g_tdc_update.state == TDC_READY) {
			tdc_publish_correction(g_tdc_requested_settings, g_tdc_update.ready_components,
			                       g_tdc_update.ready_changes_dn);
			g_tdc_update.state = TDC_IDLE;
		}
		int due = g_tdc_update.settings_pending ?
			now_ms >= g_tdc_update.settings_retry_after_ms : request;
		if (due && g_tdc_update.state == TDC_IDLE) {
			TDC_SETTINGS settings = g_tdc_requested_settings;
			unsigned components = settings.components & tdc_loaded_components();
			if (g_tdc_update.settings_pending &&
			    (!components || (!request && !tdc_settings_change_correction(settings, components)))) {
				/* Bypass or accept metadata-only edits without rebuilding a table. */
				tdc_publish_correction(settings, components, 0);
			} else if (components) {
				/* Keep failed edits pending. Limit retries without blocking RAW. */
				if (g_tdc_update.settings_pending)
					g_tdc_update.settings_retry_after_ms = now_ms + TDC_SETTINGS_RETRY_MS;
				g_tdc_update.state = TDC_QUEUED;
				pthread_cond_signal(&g_tdc_update_cond);
				queued = 1;
			}
		}
	}
	pthread_mutex_unlock(&g_tdc_update_lock);
	return queued;
}

void tdc_pause_updates(void)
{
	pthread_mutex_lock(&g_tdc_update_lock);
	g_tdc_update.paused = 1;
	while (g_tdc_update.state == TDC_BUILDING)
		pthread_cond_wait(&g_tdc_update_cond, &g_tdc_update_lock);
	g_tdc_update.state = TDC_IDLE;
	pthread_mutex_unlock(&g_tdc_update_lock);
}

void tdc_resume_updates(void)
{
	pthread_mutex_lock(&g_tdc_update_lock);
	g_tdc_update.paused = 0;
	pthread_mutex_unlock(&g_tdc_update_lock);
}

int tdc_table_loaded(int sensor)
{
	return sensor ? g_tdc_sensor_table_loaded : g_tdc_lens_table_loaded;
}

int tdc_reload_tables(void)
{
	float sensor_delta, lens_delta;
	if (!tdc_runtime_ready())
		return -1;

	float *tables = malloc(2U * TDC_TABLE_BYTES);
	if (!tables)
		return -1;

	float *lens_table = tables + TDC_TABLE_BYTES / sizeof(*tables);
	int sensor_loaded = tdc_read_table_file(TDC_FILE_DCC, tables) == 0;
	int lens_loaded = tdc_read_table_file(TDC_FILE_LC, lens_table) == 0;
	TDC_SETTINGS settings = tdc_settings_snapshot();
	unsigned components = settings.components & tdc_component_mask(sensor_loaded, lens_loaded);
	int ret = -1;
	/* A failed reload must retain any table that is already in use. */
	if ((sensor_loaded || lens_loaded) &&
	    (sensor_loaded || !g_tdc_sensor_table_loaded) && (lens_loaded || !g_tdc_lens_table_loaded) &&
	    tdc_read_correction_deltas(components, settings, &sensor_delta, &lens_delta) == 0) {
		int updated = tdc_build_correction(components, sensor_delta, lens_delta,
		                                  sensor_loaded ? tables : g_tdc.sensor.va,
		                                  lens_loaded ? lens_table : g_tdc.lens.va);
		if (updated < 0) {
			free(tables);
			return -1;
		}
		if (sensor_loaded)
			memcpy(g_tdc.sensor.va, tables, TDC_TABLE_BYTES);
		if (lens_loaded)
			memcpy(g_tdc.lens.va, lens_table, TDC_TABLE_BYTES);
		g_tdc_sensor_table_loaded = sensor_loaded;
		g_tdc_lens_table_loaded = lens_loaded;
		tdc_publish_if_current(settings, components, updated);
		ret = 0;
	}
	free(tables);
	return ret;
}

const char *tdc_install_table(const char *temporary, int sensor_table, int running)
{
	float sensor_delta, lens_delta;
	const char *target = sensor_table ? TDC_FILE_DCC : TDC_FILE_LC;

	if (running && !tdc_runtime_ready())
		return "TDC_RUNTIME_UNAVAILABLE";

	float *table = malloc(TDC_TABLE_BYTES);
	if (!table)
		return "TDC_MEMORY_FAILED";

	const char *error = NULL;
	int updated = 0;
	TDC_SETTINGS settings = tdc_settings_snapshot();
	unsigned uploaded_component = sensor_table ? TDC_COMPONENT_SENSOR : TDC_COMPONENT_LENS;
	unsigned components = settings.components & (tdc_loaded_components() | uploaded_component);
	int rebuild = running && (components & uploaded_component);
	if (tdc_read_table_file(temporary, table) != 0)
		error = "TDC_FORMAT_REJECTED";
	else if (rebuild && tdc_read_correction_deltas(components, settings, &sensor_delta, &lens_delta) != 0)
		error = "TDC_TEMPERATURE_READ_FAILED";
	else if (rebuild && (updated = tdc_build_correction(components, sensor_delta, lens_delta,
	                                                    sensor_table ? table : g_tdc.sensor.va,
	                                                    sensor_table ? g_tdc.lens.va : table)) < 0)
		error = "TDC_CACHE_SYNC_FAILED";
	else if (config_file_commit(temporary, target) != 0)
		error = "TDC_SAVE_FAILED";
	else if (running) {
		void *destination = sensor_table ? g_tdc.sensor.va : g_tdc.lens.va;
		memcpy(destination, table, TDC_TABLE_BYTES);
		if (sensor_table)
			g_tdc_sensor_table_loaded = 1;
		else
			g_tdc_lens_table_loaded = 1;
		if (rebuild)
			tdc_publish_if_current(settings, components, updated);
	}
	free(table);
	return error;
}


static HD_RESULT tdc_apply_gfx(UINTPTR raw_pa, UINTPTR positive_pa, UINTPTR negative_pa,
                               UINTPTR scratch_pa, UINTPTR out_pa, UINT32 raw_width, UINT32 raw_height,
                               UINT32 raw_stride)
{
	VENDOR_GFX_GRPH_TRIGGER_PARAM param = {0};
	param.format = VENDOR_GFX_GRPH_FORMAT_16BITS;
	param.property[0].en = 1;
	param.property[0].id = VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL;

	param.images[0].img_id = VENDOR_GFX_GRPH_IMG_ID_A;
	param.images[0].dram_addr = raw_pa;
	param.images[0].lineoffset = raw_stride;
	param.images[0].width = raw_width * 2;
	param.images[0].height = raw_height;
	param.images[1].img_id = VENDOR_GFX_GRPH_IMG_ID_B;
	param.images[1].lineoffset = raw_width * 2;
	param.images[2].img_id = VENDOR_GFX_GRPH_IMG_ID_C;
	param.images[2].lineoffset = raw_width * 2;

	if (positive_pa) {
		VENDOR_GFX_GRPH_TRIGGER_PARAM subtract = param;
		subtract.command = VENDOR_GFX_GRPH_CMD_MINUS_SHF;
		subtract.images[1].dram_addr = positive_pa;
		subtract.images[2].dram_addr = negative_pa ? scratch_pa : out_pa;
		HD_RESULT ret = vendor_gfx_grph_trigger(0, &subtract);
		if (ret != HD_OK) {
			printf("TDC positive correction failed=%d\n", ret);
			return ret;
		}
	}

	if (negative_pa) {
		param.command = VENDOR_GFX_GRPH_CMD_PLUS_SHF;
		param.images[0].dram_addr = positive_pa ? scratch_pa : raw_pa;
		if (positive_pa) param.images[0].lineoffset = raw_width * 2;
		param.images[1].dram_addr = negative_pa;
		param.images[2].dram_addr = out_pa;
		HD_RESULT ret = vendor_gfx_grph_trigger(0, &param);
		if (ret != HD_OK) {
			printf("TDC negative correction failed=%d\n", ret);
			return ret;
		}
	}
	return HD_OK;
}

#define TDC_DIAG_HEIGHT 16U
#define TDC_DIAG_PIXELS (TDC_RAW_WIDTH * TDC_DIAG_HEIGHT)
#define TDC_DIAG_PLANE_BYTES (TDC_DIAG_PIXELS * sizeof(UINT16))

const char *tdc_run_diagnostic(TDC_DIAGNOSTIC *result)
{
	/* Keep the production RAW row width. Each plane starts on its own cache line. */
	const UINT32 bytes = 5U * TDC_DIAG_PLANE_BYTES;
	void *memory = NULL;
	UINTPTR pa;
	if (hd_common_mem_alloc("tdc_diag", &pa, &memory, bytes, DDR_ID0) != HD_OK)
		return "TDC_DIAGNOSTIC_ALLOC_FAILED";

	tdc_prepare_diagnostic(result);
	memset(memory, 0, bytes);
	UINT16 *raw = memory;
	UINT16 *positive = raw + TDC_DIAG_PIXELS;
	UINT16 *negative = positive + TDC_DIAG_PIXELS;
	UINT16 *output = raw + 4U * TDC_DIAG_PIXELS;
	unsigned sample[TDC_DIAGNOSTIC_POINTS];
	for (unsigned i = 0; i < TDC_DIAGNOSTIC_POINTS; ++i) {
		sample[i] = i * (TDC_DIAG_PIXELS - 1U) / (TDC_DIAGNOSTIC_POINTS - 1U);
		unsigned pixel = sample[i];
		raw[pixel] = (UINT16)result->raw_in_dn;
		tdc_split_correction(result->points[i].correction_dn, &positive[pixel], &negative[pixel]);
	}

	const char *error = NULL;
	if (hd_common_mem_cache_sync(memory, bytes, HD_COMMON_MEM_DMA_TO_DEVICE) != HD_OK)
		error = "TDC_DIAGNOSTIC_CACHE_FAILED";
	else if (tdc_apply_gfx(pa, pa + TDC_DIAG_PLANE_BYTES, pa + 2U * TDC_DIAG_PLANE_BYTES,
	                       pa + 3U * TDC_DIAG_PLANE_BYTES, pa + 4U * TDC_DIAG_PLANE_BYTES,
	                       TDC_RAW_WIDTH, TDC_DIAG_HEIGHT, TDC_RAW_WIDTH * 2U) != HD_OK)
		error = "TDC_DIAGNOSTIC_GFX_FAILED";
	else if (hd_common_mem_cache_sync(output, TDC_DIAG_PLANE_BYTES, HD_COMMON_MEM_DMA_FROM_DEVICE) != HD_OK)
		error = "TDC_DIAGNOSTIC_CACHE_FAILED";
	else {
		for (unsigned i = 0; i < TDC_DIAGNOSTIC_POINTS; ++i) {
			TDC_DIAGNOSTIC_POINT *point = &result->points[i];
			point->gfx_raw_dn = output[sample[i]];
			point->passed = point->passed &&
			                point->gfx_raw_dn == result->raw_in_dn - point->correction_dn;
			result->passed += point->passed;
		}
	}

	if (hd_common_mem_free(pa, memory) != HD_OK && !error)
		error = "TDC_DIAGNOSTIC_FREE_FAILED";
	return error;
}

HD_RESULT tdc_apply(HD_VIDEO_FRAME *in_frame,
		    HD_VIDEO_FRAME *out_frame,
		    UINTPTR out_pa,
		    HD_COMMON_MEM_VB_BLK out_blk,
		    UINT32 raw_width,
		    UINT32 raw_height)
{
	if (in_frame == NULL || out_frame == NULL ||
	    in_frame->phy_addr[0] == 0 || out_pa == 0 || out_blk == 0) {
		printf("TDC apply frame buffer is invalid\n");
		return HD_ERR_NG;
	}
	unsigned bank = g_tdc_active_bank;
	UINTPTR correction_pa = g_tdc.correction[bank].pa;
	if (!correction_pa) {
		printf("TDC correction table is not ready\n");
		return HD_ERR_NG;
	}
	if (raw_width != TDC_RAW_WIDTH || raw_height != TDC_RAW_HEIGHT) {
		printf("TDC raw size must be %ux%u, got %ux%u\n",
		       TDC_RAW_WIDTH, TDC_RAW_HEIGHT, raw_width, raw_height);
		return HD_ERR_NG;
	}

	unsigned ops = g_tdc.correction_ops[bank];
	if (!ops) {
		*out_frame = *in_frame;
		return HD_OK;
	}
	UINTPTR positive_pa = (ops & TDC_OP_SUBTRACT) ? correction_pa : 0;
	UINTPTR negative_pa = (ops & TDC_OP_ADD) ? correction_pa + TDC_RAW_BYTES : 0;
	HD_RESULT ret = tdc_apply_gfx(in_frame->phy_addr[0], positive_pa, negative_pa,
	                              g_tdc.scratch.pa, out_pa, raw_width, raw_height, in_frame->loff[0]);
	if (ret != HD_OK)
		return ret;

	memcpy(out_frame, in_frame, sizeof(*out_frame));
	out_frame->phy_addr[0] = out_pa;
	out_frame->blk = out_blk;
	out_frame->loff[0] = raw_width * 2;
	out_frame->ph[0] = raw_height;
	return HD_OK;
}
