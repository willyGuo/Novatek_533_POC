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

int bpr_disable_isp(void);
/* bpr_correction controls only the static DPC table. */
int bpr_set_enabled(int enable);
int bpr_is_enabled(void);
void bpr_set_runtime_enabled(int enable);
int bpr_runtime_is_enabled(void);
int bpr_load_table(void);
void bpr_clear_table(void);
/* True when at least one enabled source has pixels to repair. */
int bpr_cpu_active(void);
/* Bounded cache-clean plan, copied while the repair table is locked. */
#define BPR_MAX_SPANS 4U
typedef struct {
    uint16_t first, count;
} BPR_ROW_SPAN;
typedef struct {
    unsigned count;
    BPR_ROW_SPAN spans[BPR_MAX_SPANS];
} BPR_DIRTY_ROWS;
BPR_DIRTY_ROWS bpr_apply(volatile uint16_t *pixels, unsigned stride_pixels);

#endif
