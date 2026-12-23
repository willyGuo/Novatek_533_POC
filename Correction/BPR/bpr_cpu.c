#include "bpr_table.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>

typedef struct { uint16_t x, y; } Pixel;
typedef struct { Pixel dst, a, b; } Repair;

struct BPR_PLAN {
    Repair *repairs;
    unsigned count;
};

/* UART and NUC can reload outside the RAW worker's correction lock. */
static pthread_mutex_t table_lock = PTHREAD_MUTEX_INITIALIZER;
static Repair *repairs;
static unsigned repair_count;
static int enabled = 1;

int bpr_set_enabled(int enable)
{
    __atomic_store_n(&enabled, !!enable, __ATOMIC_RELAXED);
    printf("CPU BPR %s\n", enable ? "on" : "off");
    return 0;
}

int bpr_is_enabled(void)
{
    return __atomic_load_n(&enabled, __ATOMIC_RELAXED);
}

int bpr_cpu_active(void)
{
    return bpr_is_enabled() && __atomic_load_n(&repair_count, __ATOMIC_ACQUIRE) != 0;
}

static void publish(Repair *next, unsigned count)
{
    pthread_mutex_lock(&table_lock);
    Repair *old = repairs;
    repairs = next;
    __atomic_store_n(&repair_count, count, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&table_lock);
    free(old);
}

void bpr_clear_table(void)
{
    publish(NULL, 0);
}

static int good(const unsigned char *mask, int x, int y)
{
    if ((unsigned)x >= BPR_RAW_WIDTH || (unsigned)y >= BPR_RAW_HEIGHT)
        return 0;
    unsigned i = y * BPR_RAW_WIDTH + x;
    return !(mask[i >> 3] & (1U << (i & 7)));
}

/* Plan once. Prefer an opposing pair. At an edge or inside a cluster,
 * use the closest two valid samples, never another repaired pixel. */
static void choose_sources(Repair *r, const unsigned char *mask)
{
    static const int axis[][2] = {{1,0}, {0,1}, {1,1}, {1,-1}};
    int x = r->dst.x, y = r->dst.y;
    for (unsigned i = 0; i < 4; ++i) {
        int dx = axis[i][0], dy = axis[i][1];
        if (good(mask, x-dx, y-dy) && good(mask, x+dx, y+dy)) {
            r->a = (Pixel){x-dx, y-dy};
            r->b = (Pixel){x+dx, y+dy};
            return;
        }
    }
    /* At most 4095 of the 640x480 samples can be defective. */
    int found = 0;
    for (int d = 1; d < (int)(BPR_RAW_WIDTH + BPR_RAW_HEIGHT); ++d) {
        for (int dy = -d; dy <= d; ++dy) {
            int dx = d - abs(dy);
            for (int side = 0; side < (dx ? 2 : 1); ++side) {
                int sx = side ? dx : -dx;
                if (!good(mask, x+sx, y+dy)) continue;
                Pixel p = {x+sx, y+dy};
                if (found) {
                    r->b = p;
                    return;
                }
                r->a = p;
                found = 1;
            }
        }
    }
}

BPR_PLAN *bpr_prepare_table(const unsigned char *table)
{
    if (!bpr_dpc_table_valid(table, BPR_DPC_TABLE_BYTES))
        return NULL;
    unsigned char *mask = calloc((BPR_RAW_WIDTH * BPR_RAW_HEIGHT + 7) / 8, 1);
    if (!mask) return NULL;
    unsigned count = 0, y = 0;
    for (unsigned i = 0; i < BPR_DPC_TABLE_BYTES; i += 2) {
        unsigned word = table[i] | (table[i+1] << 8);
        if (word == 0xffff) break;
        if (word & 0x8000) {
            y = word & 0x7fff;
        } else {
            unsigned pos = y * BPR_RAW_WIDTH + word;
            mask[pos >> 3] |= 1U << (pos & 7);
            ++count;
        }
    }
    Repair *next = count ? malloc(count * sizeof(*next)) : NULL;
    BPR_PLAN *plan = malloc(sizeof(*plan));
    if (!plan || (count && !next)) {
        free(plan);
        free(next);
        free(mask);
        return NULL;
    }
    for (unsigned i = 0, n = 0; n < count; i += 2) {
        unsigned word = table[i] | (table[i+1] << 8);
        if (word & 0x8000) {
            y = word & 0x7fff;
        } else {
            next[n].dst = (Pixel){word, y};
            choose_sources(&next[n], mask);
            ++n;
        }
    }
    free(mask);
    plan->repairs = next;
    plan->count = count;
    return plan;
}

void bpr_discard_table(BPR_PLAN *plan)
{
    if (!plan) return;
    free(plan->repairs);
    free(plan);
}

void bpr_publish_table(BPR_PLAN *plan)
{
    publish(plan->repairs, plan->count);
    printf("CPU BPR table loaded: %u points\n", plan->count);
    free(plan);
}

int bpr_load_table(void)
{
    FILE *fp = fopen(BPR_DPC_PATH, "rb");
    if (!fp) return -1;
    unsigned char *table = malloc(BPR_DPC_TABLE_BYTES);
    int ok = table && fread(table, 1, BPR_DPC_TABLE_BYTES, fp) == BPR_DPC_TABLE_BYTES &&
             fgetc(fp) == EOF && !ferror(fp);
    BPR_PLAN *plan = !fclose(fp) && ok ? bpr_prepare_table(table) : NULL;
    free(table);
    if (!plan) return -1;
    bpr_publish_table(plan);
    return 0;
}

void bpr_apply(volatile uint16_t *pixels, unsigned stride_pixels)
{
    pthread_mutex_lock(&table_lock);
    unsigned count = __atomic_load_n(&repair_count, __ATOMIC_RELAXED);
    for (unsigned i = 0; i < count; ++i) {
        const Repair *r = &repairs[i];
        unsigned a = pixels[r->a.y * stride_pixels + r->a.x];
        unsigned b = pixels[r->b.y * stride_pixels + r->b.x];
        pixels[r->dst.y * stride_pixels + r->dst.x] = (a + b + 1U) >> 1;
    }
    pthread_mutex_unlock(&table_lock);
}
