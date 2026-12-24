#ifndef FFC_H
#define FFC_H

#include "hdal.h"
#include "ffc_files.h"

typedef int (*FFC_TEST_CB)(void);
typedef struct {
    int table_ready;
    UINT32 table_generation;
    int has_b_plus;
} FFC_FRAME_STATE;

int ffc_menu_run(void);
void ffc_set_startup_enabled(int enabled);
int ffc_is_startup_enabled(void);
/* Record the current upstream correction and return whether FFC needs a new reference. */
int ffc_set_upstream_state(int nuc_enabled, int tdc_enabled,
    UINT32 nuc_generation, UINT32 tdc_generation, UINT32 calibration_generation);
int ffc_refresh_is_required(void);
/* Synchronize upstream correction and shading input, then return a state snapshot. */
FFC_FRAME_STATE ffc_prepare_live_frame(int nuc_enabled, int tdc_enabled,
    UINT32 nuc_generation, UINT32 tdc_generation, UINT32 calibration_generation);
void ffc_bind_shading_callback(FFC_TEST_CB calibrate);
void ffc_set_shading_enabled(int enabled);
int ffc_is_shading_enabled(void);
int ffc_shading_is_active(void);
/* Update shading and snapshot the table without publishing an upstream change. */
FFC_FRAME_STATE ffc_set_shading_input_mode(int nuc_enabled, int tdc_enabled);
/* Optional exclusion masks are row-major, packed LSB first over the active area. */
int ffc_shading_calibrate(const UINT16 *open_raw, const UINT16 *shutter_raw, int tdc_enabled, const unsigned char *exclude);
void ffc_bind_test_callback(FFC_TEST_CB run_test);
void ffc_bind_runtime(UINTPTR b_plus_va, UINTPTR b_minus_va, UINT32 table_size);
int ffc_init_table(void);
int ffc_update_table_from_raw(UINTPTR raw_va,
			      UINT32 lineoffset,
			      UINT32 active_x,
			      UINT32 active_y,
			      UINT32 active_w,
			      UINT32 active_h, const unsigned char *exclude);
void ffc_set_enabled(int enable);
int ffc_is_enabled(void);
void ffc_set_shutter_interval_sec(UINT32 interval_sec);
UINT32 ffc_get_shutter_interval_sec(void);
int ffc_table_is_ready(void);
int ffc_compare_gfx_samples(UINTPTR input_va,
			    UINTPTR output_va,
			    UINT32 lineoffset,
			    UINT32 active_x,
			    UINT32 active_y,
			    UINT32 active_w,
			    UINT32 active_h,
			    UINT32 sample_count);

/* Return the selected table state if requested. A packed input is forwarded
 * with its original buffer ownership when both offset planes are zero.
 * A deferred NUC subtraction uses combined_pa as a persistent DMA table.
 * For standalone FFC pass zero for both trailing addresses. */
HD_RESULT ffc_apply(HD_VIDEO_FRAME *in_frame,
		    HD_VIDEO_FRAME *out_frame,
		    UINTPTR b_plus_pa,
		    UINTPTR b_minus_pa,
		    UINTPTR ffc_interval_pa,
		    UINTPTR out_pa,
		    HD_COMMON_MEM_VB_BLK out_blk,
		    UINT32 raw_width,
		    UINT32 raw_height,
		    FFC_FRAME_STATE *state,
		    UINTPTR nuc_minus_pa,
		    UINTPTR combined_pa);

#endif
