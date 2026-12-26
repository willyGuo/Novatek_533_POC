#include "temporal_nr.h"
#include <stdlib.h>

TEMPORAL_NR *temporal_nr_create(uint32_t width, uint32_t height)
{
    const uint64_t pixels = (uint64_t)width * height;
    if (!pixels || pixels > UINT32_MAX ||
        pixels > (SIZE_MAX - sizeof(TEMPORAL_NR)) / sizeof(uint16_t))
        return NULL;
    TEMPORAL_NR *nr = calloc(1, sizeof(*nr) + (size_t)pixels * sizeof(uint16_t));
    if (!nr) return NULL;
    nr->width = width;
    nr->height = height;
    temporal_nr_set_level(nr, TEMPORAL_NR_DEFAULT);
    return nr;
}

void temporal_nr_destroy(TEMPORAL_NR *nr)
{
    free(nr);
}

void temporal_nr_reset(TEMPORAL_NR *nr)
{
    if (nr) nr->valid = 0;
}

void temporal_nr_set_level(TEMPORAL_NR *nr, unsigned level)
{
    /* int13 Mode 4 amounts 0/30/60/90. Compute the Q8 weight once per frame. */
    if (!nr || level > TEMPORAL_NR_HIGH) return;
    unsigned history_q8 = (level * 30U * 208U + 50U) / 100U;
    if (nr->history_q8 != history_q8) {
        nr->history_q8 = history_q8;
        temporal_nr_reset(nr);
    }
}

int temporal_nr_begin(TEMPORAL_NR *nr, uint32_t width, uint32_t height,
    int input_q3, TEMPORAL_NR_FRAME *frame)
{
    if (!frame) return -1;
    *frame = (TEMPORAL_NR_FRAME){0};
    if (!nr || !nr->history_q8) return 0;
    if (width != nr->width || height != nr->height) return -1;
    frame->history = nr->history;
    frame->history_q8 = nr->history_q8;
    frame->valid = nr->valid && nr->input_q3 == input_q3;
    nr->input_q3 = input_q3;
    nr->valid = 1;
    return 0;
}
