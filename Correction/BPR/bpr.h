#ifndef BPR_H
#define BPR_H

#include <stdint.h>

#define BPR_DPC_DIR "/mnt/userdata/thermal_op"
#ifndef BPR_DPC_PATH
#define BPR_DPC_PATH BPR_DPC_DIR "/dpc_table.bin"
#endif
#define BPR_DPC_TABLE_BYTES 16384U
#define BPR_DPC_MAX_POINTS 4095U
#define BPR_RAW_WIDTH 640U
#define BPR_RAW_HEIGHT 480U

typedef int (*BPR_CALIBRATION_STATE_CB)(const char *name, int active);

int bpr_menu_run(void);
void bpr_bind_calibration_state_callback(
	BPR_CALIBRATION_STATE_CB calibration_state);
void bpr_set_threshold(unsigned int threshold);
unsigned int bpr_get_threshold(void);
int bpr_disable_isp(void);
int bpr_set_enabled(int enable);
int bpr_is_enabled(void);
int bpr_load_table(void);
void bpr_clear_table(void);
int bpr_cpu_active(void);
void bpr_apply(volatile uint16_t *pixels, unsigned stride_pixels);

#endif
