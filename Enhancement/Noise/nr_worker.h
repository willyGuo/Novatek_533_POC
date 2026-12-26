#ifndef ENHANCEMENT_NOISE_NR_WORKER_H
#define ENHANCEMENT_NOISE_NR_WORKER_H

#include <stdint.h>

/* One RAW producer per stream. A NULL worker leaves all rows with the caller. */
typedef struct NR_WORKER NR_WORKER;
typedef void (*NR_ROWS)(const void *frame, uint32_t first, uint32_t end);

NR_WORKER *nr_worker_start(uint32_t height);
void nr_worker_stop(NR_WORKER *worker);

/* A nonzero split stays fixed until run returns. Prepare shared border rows
 * before calling run. Neither thread retains frame or its buffers afterwards. */
uint32_t nr_worker_split(const NR_WORKER *worker, uint32_t height);
void nr_worker_run(NR_WORKER *worker, NR_ROWS rows, const void *frame);

#endif
