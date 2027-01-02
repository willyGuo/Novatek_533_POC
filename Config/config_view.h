#ifndef CONFIG_CONFIG_VIEW_H
#define CONFIG_CONFIG_VIEW_H

#include "app_config.h"

#include "../Enhancement/AGC/agc_histogram_p1_p99.h"
#include "../Enhancement/AGC/agc_mode.h"
#include "../Enhancement/AGC/agc_weighted.h"
#include "../Enhancement/Noise/Temporal_NR/temporal_nr.h"
#include "../Enhancement/Noise/Spatial_NR/spatial_nr.h"

typedef struct {
	int initialized;
	unsigned int fps;
	int liveview_mirror;
	int output_route;
	int mipi_source;
	int pseudo_color_mode;
	int temporal_nr_strength;
	int spatial_nr_strength;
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

typedef struct { const char *key, *label; size_t offset; int min, max; } HIST_CFG_ITEM;

enum { HIST_CFG_COUNT = 4 };
extern const HIST_CFG_ITEM histogram_items[HIST_CFG_COUNT];
extern const char *const output_names[];
extern const char *const noise_level_names[];
APP_CONFIG_VALUES cfg_snapshot(void);
/* Read-only hints before calibration tables are available. A nonzero return
 * permits early shutter capture. fps can still be used independently. */
int cfg_read_startup(APP_CONFIG_VALUES *startup);
uint32_t *cfg_histogram_value(AGC_HISTOGRAM_P1_P99_PARAMS *p, unsigned int i);

#endif
