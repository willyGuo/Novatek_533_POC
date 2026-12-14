#ifndef BPR_H
#define BPR_H

#define BPR_DPC_DIR "/mnt/userdata/thermal_op"
#ifndef BPR_DPC_PATH
#define BPR_DPC_PATH BPR_DPC_DIR "/dpc_table.bin"
#endif
#define BPR_DPC_TABLE_BYTES 16384U
#define BPR_DPC_MAX_POINTS 4095U

typedef int (*BPR_CALIBRATION_STATE_CB)(const char *name, int active);

int bpr_menu_run(void);
void bpr_bind_calibration_state_callback(
	BPR_CALIBRATION_STATE_CB calibration_state);
void bpr_set_threshold(unsigned int threshold);
unsigned int bpr_get_threshold(void);
/* Temporary hardware switch for RAW calibration, independent of the CFG state. */
int bpr_set_isp_enabled(int enable, int *previous);
int bpr_set_enabled(int enable);
int bpr_is_enabled(void);
/* Startup applies the CFG switch. A live reload preserves the ISP switch. */
int bpr_apply_startup(int enabled);
int bpr_load_table(void);

#endif
