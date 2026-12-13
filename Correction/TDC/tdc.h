#ifndef TDC_H
#define TDC_H

#include "hdal.h"

#define TDC_DEFAULT_REFERENCE_TEMPERATURE_TENTHS 250
#define TDC_MIN_REFERENCE_TEMPERATURE_TENTHS (-400)
#define TDC_MAX_REFERENCE_TEMPERATURE_TENTHS 1250
#define TDC_COMPONENT_SENSOR 1U
#define TDC_COMPONENT_LENS 2U

HD_RESULT init_thermal_TDC_mem(void);
/* Build the initial table before RAW begins. Periodic updates use tdc_poll_update(). */
HD_RESULT tdc_update_correction_table(void);
/* Configured components or a settings change that still needs service. */
int tdc_update_needed(void);
/* Call between frames under the correction lock with a monotonic time in ms.
 * Returns 1 if a job was queued. */
int tdc_poll_update(int request, UINT64 now_ms);
/* Upload and reload must quiesce the worker before replacing coefficients. */
void tdc_pause_updates(void);
void tdc_resume_updates(void);
/* With zero correction, out_frame aliases the input buffer and its lease. */
HD_RESULT tdc_apply(HD_VIDEO_FRAME *in_frame,
		    HD_VIDEO_FRAME *out_frame,
		    UINTPTR out_pa,
		    HD_COMMON_MEM_VB_BLK out_blk,
		    UINT32 raw_width,
		    UINT32 raw_height);
HD_RESULT exit_TDC_mem(void);
int tdc_is_active(void);
void tdc_set_interval_sec(UINT32 interval_sec);
UINT32 tdc_get_interval_sec(void);
/* Schedule a background update when a component or reference changes. */
void tdc_set_parameters(int sensor_enabled, int lens_enabled, int sensor_tenths, int lens_tenths);
/* Report the active components and references. Returns 1 if a reference edit is pending. */
int tdc_get_correction_status(float *sensor, float *lens, unsigned *active_components);
int tdc_menu_run(void);
UINT32 tdc_correction_generation(void);
/* A NULL output skips that component's temperature read. */
int tdc_read_temperatures(float *sensor, float *lens);
int tdc_table_loaded(int sensor);
int tdc_reload_tables(void);
const char *tdc_install_table(const char *temporary, int sensor_table, int running);

#endif /* TDC_H */
