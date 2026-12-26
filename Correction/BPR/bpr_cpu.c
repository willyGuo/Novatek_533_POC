#include "bpr_table.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(__ARM_NEON) || defined(__ARM_NEON__) || defined(__aarch64__)
#include <arm_neon.h>
#define BPR_NEON 1
#endif

#define BPR_PIXELS (BPR_RAW_WIDTH * BPR_RAW_HEIGHT)
#define MASK_BYTES ((BPR_PIXELS + 7U) / 8U)

/* UINT16 element offsets from the current frame base, never frame pointers. */
typedef struct { uint32_t dst, a, b; } Repair;

typedef struct {
    Repair *repairs;
    unsigned count;
    unsigned stride_pixels;
    BPR_DIRTY_ROWS dirty;
    unsigned char mask[MASK_BYTES];
} BPR_MAP;

struct BPR_PLAN {
    BPR_MAP points; /* The table's own coordinates, including any overlap. */
    BPR_MAP *combined; /* Optional union for a shutter snapshot with a static table. */
    unsigned generation;
};

/* UART and NUC can reload outside the RAW worker's correction lock. */
static pthread_mutex_t table_lock = PTHREAD_MUTEX_INITIALIZER;
/* Keep static source pairs intact. A union may have chosen different
 * neighbours even for the same static pixel. */
static BPR_PLAN *static_plan;
static BPR_PLAN *runtime_plan;
static unsigned plan_generation;
static int runtime_enabled = 1;
static unsigned repair_count;
static int static_enabled = 1;

int bpr_is_enabled(void)
{
    return __atomic_load_n(&static_enabled, __ATOMIC_RELAXED);
}

int bpr_cpu_active(void)
{
    return __atomic_load_n(&repair_count, __ATOMIC_ACQUIRE) != 0;
}

int bpr_runtime_is_enabled(void)
{
    return __atomic_load_n(&runtime_enabled, __ATOMIC_ACQUIRE);
}

/* A shutter plan keeps both choices ready so toggling Static BPR never
 * needs a new shutter, a per-frame mask scan or an allocation. */
static BPR_MAP *shutter_map(BPR_PLAN *plan)
{
    return bpr_is_enabled() && plan->combined ? plan->combined : &plan->points;
}

/* Hold table_lock. A Runtime BPR off transition drops runtime_plan. */
static BPR_MAP *active_map_locked(void)
{
    if (runtime_plan) return shutter_map(runtime_plan);
    return bpr_is_enabled() && static_plan ? &static_plan->points : NULL;
}

static void refresh_count_locked(void)
{
    const BPR_MAP *active = active_map_locked();
    __atomic_store_n(&repair_count, active ? active->count : 0, __ATOMIC_RELEASE);
}

int bpr_set_enabled(int enable)
{
    pthread_mutex_lock(&table_lock);
    __atomic_store_n(&static_enabled, !!enable, __ATOMIC_RELAXED);
    refresh_count_locked();
    pthread_mutex_unlock(&table_lock);
    printf("Static BPR %s\n", enable ? "on" : "off");
    return 0;
}

/* Hold table_lock. Switching off needs neither disk I/O nor allocation.
 * Reject any pending detector result from a previous setting or base table. */
static void reset_runtime_locked(void)
{
    ++plan_generation;
    bpr_discard_table(runtime_plan);
    runtime_plan = NULL;
    refresh_count_locked();
}

void bpr_set_runtime_enabled(int enable)
{
    pthread_mutex_lock(&table_lock);
    if (bpr_runtime_is_enabled() != !!enable) {
        reset_runtime_locked();
        __atomic_store_n(&runtime_enabled, !!enable, __ATOMIC_RELEASE);
    }
    pthread_mutex_unlock(&table_lock);
}

static void replace_static(BPR_PLAN *plan)
{
    pthread_mutex_lock(&table_lock);
    BPR_PLAN *old = static_plan;
    static_plan = plan;
    reset_runtime_locked();
    pthread_mutex_unlock(&table_lock);
    bpr_discard_table(old);
}

void bpr_clear_table(void)
{
    replace_static(NULL);
}

static uint32_t packed_index(unsigned x, unsigned y)
{
    return y * BPR_RAW_WIDTH + x;
}

static int good(const unsigned char *mask, int x, int y)
{
    if ((unsigned)x >= BPR_RAW_WIDTH || (unsigned)y >= BPR_RAW_HEIGHT)
        return 0;
    unsigned i = packed_index(x, y);
    return !(mask[i >> 3] & (1U << (i & 7)));
}

/* Plan once. Prefer an opposing pair. At an edge or inside a cluster,
 * use the closest two valid samples, never another repaired pixel. */
static void choose_sources(Repair *r, const unsigned char *mask)
{
    static const int axis[][2] = {{1,0}, {0,1}, {1,1}, {1,-1}};
    int x = r->dst % BPR_RAW_WIDTH, y = r->dst / BPR_RAW_WIDTH;
    for (unsigned i = 0; i < 4; ++i) {
        int dx = axis[i][0], dy = axis[i][1];
        if (good(mask, x-dx, y-dy) && good(mask, x+dx, y+dy)) {
            r->a = packed_index(x-dx, y-dy);
            r->b = packed_index(x+dx, y+dy);
            return;
        }
    }
    /* Static and dynamic coordinates share the same source exclusion mask. */
    int found = 0;
    for (int d = 1; d < (int)(BPR_RAW_WIDTH + BPR_RAW_HEIGHT); ++d) {
        for (int dy = -d; dy <= d; ++dy) {
            int dx = d - abs(dy);
            for (int side = 0; side < (dx ? 2 : 1); ++side) {
                int sx = side ? dx : -dx;
                if (!good(mask, x+sx, y+dy)) continue;
                uint32_t p = packed_index(x+sx, y+dy);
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

static int plan_sources(BPR_MAP *map)
{
    if (!map->count) return 0;
    map->repairs = malloc(map->count * sizeof(*map->repairs));
    if (!map->repairs) return -1;
    /* Repairs are in raster order. Split only across at least 80 KiB of
     * untouched rows. Coalesce the tail to bound cache calls on sparse maps. */
    enum { MIN_CLEAN_ROWS = 64 };
    BPR_ROW_SPAN *span = NULL;
    unsigned n = 0;
    for (unsigned i = 0; i < BPR_PIXELS; ++i) {
        if (!(map->mask[i >> 3] & (1U << (i & 7)))) continue;
        Repair *r = &map->repairs[n++];
        r->dst = i;
        choose_sources(r, map->mask);
        unsigned y = i / BPR_RAW_WIDTH;
        if (!span || (map->dirty.count < BPR_MAX_SPANS &&
                y >= (unsigned)span->first + span->count + MIN_CLEAN_ROWS)) {
            span = &map->dirty.spans[map->dirty.count++];
            span->first = y;
        }
        span->count = y + 1U - span->first;
    }
    map->stride_pixels = BPR_RAW_WIDTH;
    return 0;
}

BPR_PLAN *bpr_prepare_table(const unsigned char *table)
{
    if (!bpr_dpc_table_valid(table, BPR_DPC_TABLE_BYTES))
        return NULL;
    BPR_PLAN *plan = calloc(1, sizeof(*plan));
    if (!plan) return NULL;
    unsigned y = 0;
    for (unsigned i = 0; i < BPR_DPC_TABLE_BYTES; i += 2) {
        unsigned word = table[i] | (table[i+1] << 8);
        if (word == 0xffff) break;
        if (word & 0x8000) {
            y = word & 0x7fff;
        } else {
            unsigned pos = y * BPR_RAW_WIDTH + word;
            plan->points.mask[pos >> 3] |= 1U << (pos & 7);
            ++plan->points.count;
        }
    }
    if (plan_sources(&plan->points) != 0) {
        bpr_discard_table(plan);
        return NULL;
    }
    return plan;
}

/* Both paths need just the sum of the middle two of eight samples. */
#define BPR_MIDDLE_PAIR(ORDER) do { \
    ORDER(0,2); ORDER(1,3); ORDER(4,6); ORDER(5,7); \
    ORDER(0,4); ORDER(1,5); ORDER(2,6); ORDER(3,7); \
    ORDER(0,1); ORDER(2,3); ORDER(4,5); ORDER(6,7); \
    ORDER(2,4); ORDER(3,5); ORDER(1,4); ORDER(3,6); \
} while (0)

/* Twice the absolute residual, in frame-sum units. Keep fractional means,
 * including both middle values of the eight neighbours. Reflect at edges. */
static inline uint32_t shutter_residual(const uint32_t *prev, const uint32_t *row,
                                        const uint32_t *next, unsigned x)
{
    unsigned l = x ? x - 1 : 1;
    unsigned r = x + 1 < BPR_RAW_WIDTH ? x + 1 : x - 1;
    uint32_t v[] = {prev[l], prev[x], prev[r], row[l], row[r], next[l], next[x], next[r]};
#define ORDER(a,b) do { if (v[a] > v[b]) { uint32_t t = v[a]; v[a] = v[b]; v[b] = t; } } while (0)
    BPR_MIDDLE_PAIR(ORDER);
#undef ORDER
    uint32_t center = 2U * row[x], middle = v[3] + v[4];
    return center > middle ? center - middle : middle - center;
}

static void shutter_residual_row(const uint32_t *prev, const uint32_t *row,
                                 const uint32_t *next, uint32_t *out)
{
    unsigned x = 0;
#ifdef BPR_NEON
    out[0] = shutter_residual(prev, row, next, 0);
    /* Four centres per vector. The rightmost load ends at x+4, so both
     * reflected edges and the short tail stay in the scalar path. */
    for (x = 1; x + 4 < BPR_RAW_WIDTH; x += 4) {
        uint32x4_t v[] = {
            vld1q_u32(prev+x-1), vld1q_u32(prev+x), vld1q_u32(prev+x+1),
            vld1q_u32(row+x-1),                     vld1q_u32(row+x+1),
            vld1q_u32(next+x-1), vld1q_u32(next+x), vld1q_u32(next+x+1)
        };
#define ORDER4(a,b) do { \
    uint32x4_t lo = vminq_u32(v[a], v[b]); \
    v[b] = vmaxq_u32(v[a], v[b]); \
    v[a] = lo; \
} while (0)
        BPR_MIDDLE_PAIR(ORDER4);
#undef ORDER4
        uint32x4_t center = vld1q_u32(row+x);
        vst1q_u32(out+x, vabdq_u32(vaddq_u32(center, center), vaddq_u32(v[3], v[4])));
    }
#endif
    for (; x < BPR_RAW_WIDTH; ++x)
        out[x] = shutter_residual(prev, row, next, x);
}
#undef BPR_MIDDLE_PAIR

/* At most 32 UINT16 exposures, so each doubled residual fits in 22 bits.
 * Select the two central ranks with coarse and fine histograms, no full sort. */
#define BIN_COUNT 2048U
static unsigned select_bin(const unsigned *hist, unsigned *rank)
{
    unsigned i = 0;
    while (*rank >= hist[i]) *rank -= hist[i++];
    return i;
}

static uint32_t median_pair(const uint32_t *diff, unsigned *hist)
{
    unsigned lo = BPR_PIXELS / 2 - 1, hi = BPR_PIXELS / 2;
    unsigned a = select_bin(hist, &lo), b = select_bin(hist, &hi);
    unsigned *second = a == b ? hist : hist + BIN_COUNT;
    memset(hist, 0, 2 * BIN_COUNT * sizeof(*hist));
    for (unsigned i = 0; i < BPR_PIXELS; ++i) {
        unsigned bin = diff[i] / BIN_COUNT;
        if (bin == a) ++hist[diff[i] % BIN_COUNT];
        else if (bin == b) ++second[diff[i] % BIN_COUNT];
    }
    return (a + b) * BIN_COUNT + select_bin(hist, &lo) + select_bin(second, &hi);
}

BPR_PLAN *bpr_prepare_runtime(const uint32_t *sum, unsigned frames)
{
    if (!sum || (frames != 4 && frames != 32)) return NULL;
    BPR_PLAN *plan = calloc(1, sizeof(*plan));
    if (!plan) return NULL;

    pthread_mutex_lock(&table_lock);
    plan->generation = plan_generation;
    int detect = bpr_runtime_is_enabled();
    if (static_plan && static_plan->points.count && (detect || bpr_is_enabled())) {
        /* With detection off, FFC needs just one static snapshot. */
        BPR_MAP *snapshot = &plan->points;
        if (detect) {
            plan->combined = calloc(1, sizeof(*plan->combined));
            snapshot = plan->combined;
        }
        if (!snapshot) {
            pthread_mutex_unlock(&table_lock);
            bpr_discard_table(plan);
            return NULL;
        }
        memcpy(snapshot->mask, static_plan->points.mask, MASK_BYTES);
        snapshot->count = static_plan->points.count;
    }
    pthread_mutex_unlock(&table_lock);

    /* FFC still needs the static exclusions when dynamic detection is off. */
    if (!detect) return plan;
    uint32_t *diff = malloc(BPR_PIXELS * sizeof(*diff));
    unsigned *hist = calloc(2 * BIN_COUNT, sizeof(*hist));
    if (!diff || !hist) goto fail;

    for (unsigned y = 0; y < BPR_RAW_HEIGHT; ++y) {
        const uint32_t *row = sum + y * BPR_RAW_WIDTH;
        const uint32_t *prev = y ? row - BPR_RAW_WIDTH : row + BPR_RAW_WIDTH;
        const uint32_t *next = y + 1 < BPR_RAW_HEIGHT ? row + BPR_RAW_WIDTH : row - BPR_RAW_WIDTH;
        uint32_t *residuals = diff + y * BPR_RAW_WIDTH;
        shutter_residual_row(prev, row, next, residuals);
        /* Bin one row at a time. Multiple lanes can update the same bin. */
        for (unsigned x = 0; x < BPR_RAW_WIDTH; ++x) {
            uint32_t d = residuals[x];
            if (d >= BIN_COUNT * BIN_COUNT) goto fail;
            ++hist[d / BIN_COUNT];
        }
    }
    /* D > 4.8 * 1.4826 * median(D). Floor only the final comparison limit. */
    uint32_t pair = median_pair(diff, hist);
    const unsigned scale = 711648U; /* 4.8 * 1.4826 in units of 1/100000 */
    uint32_t limit = (uint32_t)((uint64_t)pair * scale / 200000U);
    BPR_MAP *combined = plan->combined;
    unsigned detected = 0, unique = 0, fixed = combined ? combined->count : 0;
    for (unsigned i = 0; i < BPR_PIXELS; ++i) {
        if (diff[i] > limit) {
            /* Record every detection, including coordinates in both tables. */
            unsigned bit = 1U << (i & 7);
            plan->points.mask[i >> 3] |= bit;
            ++detected;
            if (!combined || !(combined->mask[i >> 3] & bit)) ++unique;
        }
    }
    /* Reject a runaway detection as a whole. Never truncate or drop static points. */
    if (unique > BPR_DPC_MAX_POINTS) {
        printf("Runtime BPR: rejected %u new points, dropping dynamic mask\n", unique);
        memset(plan->points.mask, 0, MASK_BYTES);
        unique = 0;
    } else if (detected) {
        plan->points.count = detected;
        if (combined) {
            for (unsigned i = 0; i < MASK_BYTES; ++i)
                combined->mask[i] |= plan->points.mask[i];
            combined->count += unique;
        }
    }
    double median = (double)pair / (4U * frames);
    printf("Runtime BPR: frames=%u median=%.4f threshold=%.4f (FFC input units) "
           "static=%u detected=%u added=%u total=%u active=%u\n",
           frames, median, median * scale / 100000.0, fixed, detected, unique,
           fixed + unique, shutter_map(plan)->count);
    free(diff);
    free(hist);
    if (plan->points.count && (plan_sources(&plan->points) != 0 ||
            (combined && plan_sources(combined) != 0))) {
        bpr_discard_table(plan);
        return NULL;
    }
    return plan;
fail:
    bpr_discard_table(plan);
    free(diff);
    free(hist);
    return NULL;
}

const unsigned char *bpr_plan_mask(const BPR_PLAN *plan)
{
    if (!plan) return NULL;
    const BPR_MAP *map = bpr_is_enabled() && plan->combined ? plan->combined : &plan->points;
    return map->count ? map->mask : NULL;
}

void bpr_publish_runtime(BPR_PLAN *plan)
{
    if (!plan) return;
    pthread_mutex_lock(&table_lock);
    if (plan->generation == plan_generation && bpr_runtime_is_enabled()) {
        BPR_PLAN *old = runtime_plan;
        runtime_plan = plan->points.count ? plan : NULL;
        refresh_count_locked();
        if (runtime_plan) plan = NULL;
        bpr_discard_table(old);
    }
    pthread_mutex_unlock(&table_lock);
    bpr_discard_table(plan);
}

void bpr_discard_table(BPR_PLAN *plan)
{
    if (!plan) return;
    free(plan->points.repairs);
    if (plan->combined) {
        free(plan->combined->repairs);
        free(plan->combined);
    }
    free(plan);
}

void bpr_publish_table(BPR_PLAN *plan)
{
    printf("Static BPR table loaded: %u points\n", plan->points.count);
    replace_static(plan);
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

/* A padded VCAP frame may have a different pitch from a packed correction
 * plane or export. Rebase only on pitch changes while holding table_lock. */
static uint32_t rebase_index(uint32_t index, unsigned old_stride, unsigned new_stride)
{
    return (index / old_stride) * new_stride + index % old_stride;
}

static void rebase_repairs(BPR_MAP *map, unsigned stride)
{
    const unsigned old = map->stride_pixels;
    for (unsigned i = 0; i < map->count; ++i) {
        Repair *r = &map->repairs[i];
        r->dst = rebase_index(r->dst, old, stride);
        r->a = rebase_index(r->a, old, stride);
        r->b = rebase_index(r->b, old, stride);
    }
    map->stride_pixels = stride;
}

BPR_DIRTY_ROWS bpr_apply(volatile uint16_t *pixels, unsigned stride_pixels)
{
    BPR_DIRTY_ROWS dirty = {0};
    if (!pixels || stride_pixels < BPR_RAW_WIDTH || stride_pixels > UINT32_MAX / BPR_RAW_HEIGHT)
        return dirty;
    pthread_mutex_lock(&table_lock);
    BPR_MAP *active = active_map_locked();
    if (active && active->count) {
        if (active->stride_pixels != stride_pixels) rebase_repairs(active, stride_pixels);
        dirty = active->dirty;
        for (unsigned i = 0; i < active->count; ++i) {
            const Repair *r = &active->repairs[i];
            unsigned a = pixels[r->a];
            unsigned b = pixels[r->b];
            pixels[r->dst] = (a + b + 1U) >> 1;
        }
    }
    pthread_mutex_unlock(&table_lock);
    return dirty;
}
