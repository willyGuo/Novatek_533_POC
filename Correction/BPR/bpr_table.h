#ifndef BPR_TABLE_H
#define BPR_TABLE_H
#include "bpr.h"
#include <stddef.h>

/* Build a replacement without touching the active repair list. Publication cannot fail. */
typedef struct BPR_PLAN BPR_PLAN;
BPR_PLAN *bpr_prepare_table(const unsigned char *table);
void bpr_publish_table(BPR_PLAN *plan);
void bpr_discard_table(BPR_PLAN *plan);

/* Packed sums of 4 or 32 pre-FFC frames. The pending mask excludes only
 * enabled sources from FFC/Shading. Publish only after a successful cycle. */
BPR_PLAN *bpr_prepare_runtime(const uint32_t *sum, unsigned frames);
const unsigned char *bpr_plan_mask(const BPR_PLAN *plan);
void bpr_publish_runtime(BPR_PLAN *plan);

/* SIE stores ascending row markers and X positions as little-endian words. */
static inline int bpr_dpc_table_valid(const unsigned char *table, size_t size)
{
    if (size != BPR_DPC_TABLE_BYTES)
        return 0;
    int y = -1;
    int last_x = -1;
    unsigned points = 0;
    for (size_t i = 0; i + 1 < size; i += 2) {
        int word = table[i] | (table[i + 1] << 8);
        if (word == 0xffff)
            return (y < 0 || last_x >= 0) && i + 3 < size &&
                table[i + 2] == 0 && table[i + 3] == 0;
        if (word & 0x8000) {
            int next_y = word & 0x7fff;
            if (next_y >= (int)BPR_RAW_HEIGHT || next_y <= y || (y >= 0 && last_x < 0))
                return 0;
            y = next_y;
            last_x = -1;
        } else {
            if (y < 0 || word >= (int)BPR_RAW_WIDTH || word <= last_x || ++points > BPR_DPC_MAX_POINTS)
                return 0;
            last_x = word;
        }
    }
    return 0;
}
#endif
