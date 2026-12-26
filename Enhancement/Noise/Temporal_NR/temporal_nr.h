#ifndef TEMPORAL_NR_H
#define TEMPORAL_NR_H

#include <stdint.h>

typedef enum {
    TEMPORAL_NR_OFF, TEMPORAL_NR_LOW, TEMPORAL_NR_MEDIUM, TEMPORAL_NR_HIGH
} TEMPORAL_NR_LEVEL;
#define TEMPORAL_NR_DEFAULT TEMPORAL_NR_HIGH

/* RAW owns the history. Each packing thread updates only its assigned rows. */
typedef struct TEMPORAL_NR {
    uint32_t width, height;
    unsigned history_q8;
    int valid, input_q3;
    uint16_t history[];
} TEMPORAL_NR;

TEMPORAL_NR *temporal_nr_create(uint32_t width, uint32_t height);
void temporal_nr_destroy(TEMPORAL_NR *nr);
void temporal_nr_set_level(TEMPORAL_NR *nr, unsigned level);
void temporal_nr_reset(TEMPORAL_NR *nr);

/* Begin only after validating all input and output planes. A disabled or NULL
 * filter returns an empty view. Fill each Q4 history pixel once per frame. */
typedef struct {
    uint16_t *history;
    unsigned history_q8;
    int valid;
} TEMPORAL_NR_FRAME;
int temporal_nr_begin(TEMPORAL_NR *nr, uint32_t width, uint32_t height,
    int input_q3, TEMPORAL_NR_FRAME *frame);

#endif
