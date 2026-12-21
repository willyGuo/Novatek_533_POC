#ifndef NUC_H
#define NUC_H

#include "hdal.h"
#include "nuc_files.h"

#define NUC_GAIN_SHIFT 7		// MAX: 7
#define NUC_OUTPUT_FRAC_BITS 3U
#define NUC_PRODUCT_SHIFT (NUC_GAIN_SHIFT - NUC_OUTPUT_FRAC_BITS)
#define NUC_GAIN_ONE (1U << NUC_GAIN_SHIFT)

typedef int (*NUC_CAPTURE_RAW_CB)(UINTPTR dst_va, UINT32 size);
typedef int (*NUC_CALIBRATION_STATE_CB)(const char *name, int active);

typedef struct {
	UINT32 raw_width;
	UINT32 raw_height;
	UINT32 active_x;
	UINT32 active_y;
	UINT32 active_width;
	UINT32 active_height;
} NUC_IMAGE_LAYOUT;

int nuc_menu_run(void);
void nuc_bind_runtime(UINTPTR k_va, UINTPTR b_plus_va, UINTPTR b_minus_va, UINT32 table_size,
		      const NUC_IMAGE_LAYOUT *layout);
void nuc_bind_capture_callback(NUC_CAPTURE_RAW_CB capture_raw);
void nuc_bind_calibration_state_callback(
	NUC_CALIBRATION_STATE_CB calibration_state);
int nuc_init_table(void);
int nuc_reload_table(void);
UINT32 nuc_correction_generation(void);
/* Remote phase operations are serialized by the Liveview control lock. */
const char *nuc_calibration_begin(void);
const char *nuc_calibration_capture(int high, void *raw);
const char *nuc_calibration_finish_point(int high);
void nuc_calibration_cancel(void);
int nuc_table_is_loaded(void);
void nuc_set_enabled(int enable);
int nuc_is_enabled(void);

/* The RAW worker may defer the negative plane to the following FFC pass
 * by passing zero for b_minus_pa. Calibration always applies both planes. */
int nuc_has_negative_offset(void);
HD_RESULT nuc_apply(HD_VIDEO_FRAME *in_frame,
		    HD_VIDEO_FRAME *out_frame,
		    UINTPTR k_frame_pa,
		    UINTPTR b_plus_pa,
		    UINTPTR b_minus_pa,
		    UINTPTR nuc_minus_pa,
		    UINTPTR nuc_plus_pa,
		    UINTPTR out_pa,
		    HD_COMMON_MEM_VB_BLK out_blk,
		    UINT32 raw_width,
		    UINT32 raw_height);

#endif
