/* Exercise the real pthread dispatch and force reproducible load imbalances. */
#define nr_worker_run dispatch_rows
#include "Enhancement/Noise/nr_worker.c"
#undef nr_worker_run
#include "Enhancement/Preview/preview_pack.h"
#include "Enhancement/Noise/Spatial_NR/spatial_nr.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Detect regressions that silently bypass the worker in the preview path. */
static unsigned dispatches;
void nr_worker_run(NR_WORKER *worker, NR_ROWS rows, const void *frame)
{
    ++dispatches;
    dispatch_rows(worker, rows, frame);
}

typedef struct {
    pthread_t producer;
    uint32_t split, height;
    unsigned called[2];
} PROBE;

static void probe_rows(const void *context, uint32_t first, uint32_t end)
{
    PROBE *probe = (PROBE *)context;
    if (!first) {
        assert(end == probe->split && pthread_equal(pthread_self(), probe->producer));
        ++probe->called[0];
    } else {
        assert(first == probe->split && end == probe->height);
        assert(!pthread_equal(pthread_self(), probe->producer));
        ++probe->called[1];
    }
}

static void check_dispatch(void)
{
    assert(!nr_worker_start(8));
    assert(!nr_worker_split(NULL, 480));
    nr_worker_stop(NULL);
    for (unsigned run = 0; run < 4; ++run) {
        NR_WORKER *worker = nr_worker_start(480);
        assert(worker && !nr_worker_split(worker, 479));
        assert(nr_worker_split(worker, 480) == 240);
        for (unsigned i = 0; i < 16; ++i) {
            PROBE probe = {pthread_self(), nr_worker_split(worker, 480), 480, {0, 0}};
            nr_worker_run(worker, probe_rows, &probe);
            assert(probe.called[0] == 1 && probe.called[1] == 1);
        }
        for (unsigned i = 0; i < 12; ++i) nr_balance(worker, 10000, 1);
        assert(nr_worker_split(worker, 480) == 120);
        for (unsigned i = 0; i < 12; ++i) nr_balance(worker, 1, 10000);
        assert(nr_worker_split(worker, 480) == 360);
        nr_worker_stop(worker);
    }
}

/* The same history must survive rebalancing, input-scale changes, and
 * toggling Spatial NR. A spatial-only frame needs no temporal object. */
static void compare_frames(uint32_t w, uint32_t h, int spatial_only)
{
    const size_t count = (size_t)w * h, bytes = count * sizeof(uint16_t);
    uint16_t *raw = malloc((w + 8U) * h * sizeof(*raw));
    uint16_t *a = malloc(bytes + 2), *b = malloc(bytes + 2);
    uint16_t *stats_a = malloc(bytes + 2), *stats_b = malloc(bytes + 2);
    NR_WORKER *worker = nr_worker_start(h);
    TEMPORAL_NR *nr_a = spatial_only ? NULL : temporal_nr_create(w, h);
    TEMPORAL_NR *nr_b = spatial_only ? NULL : temporal_nr_create(w, h);
    assert(raw && a && b && stats_a && stats_b && worker);
    assert(spatial_only || (nr_a && nr_b));
    AGC_ISP_PREVIEW serial = {.pixels = a, .nr = nr_a};
    AGC_ISP_PREVIEW parallel = {.pixels = b, .nr = nr_b, .nr_worker = worker};
    for (unsigned temporal = 0; temporal < (spatial_only ? 1U : 4U); ++temporal) {
        temporal_nr_set_level(nr_a, temporal);
        temporal_nr_set_level(nr_b, temporal);
        for (unsigned q3 = 0; q3 < 2; ++q3) {
            serial.input_q3 = parallel.input_q3 = q3;
            for (unsigned f = 0; f < 16; ++f) {
                unsigned spatial = (f / 4U + f) % 4U;
                serial.spatial_nr_strength = parallel.spatial_nr_strength = spatial;
                const int copy = !!(f & 1U), in_place = (f & 7U) == 6U;
                const uint32_t pitch = w + ((f & 4U) && !in_place ? 8U : 0U);
                const AGC_WEIGHTED_TONE tone = {.input_offset_dn = 946, .input_gain_shift = 4};
                const AGC_WEIGHTED_TONE *scale = (f & 2U) ? &tone : NULL;
                if (f == 10) {
                    temporal_nr_reset(nr_a);
                    temporal_nr_reset(nr_b);
                }
                /* Adjacent rows differ, with slow drift, moving edges and saturation. */
                for (uint32_t y = 0; y < h; ++y) {
                    for (uint32_t x = 0; x < pitch; ++x) {
                        unsigned dn = 970U + (y * 29U + x * 17U) % 122U + (f % 5U);
                        unsigned v = q3 ? dn * 8U + (x + y + f) % 8U : dn;
                        if (x == (y + f) % w) v = (y & 1U) ? 65535U : 0U;
                        raw[y * pitch + x] = x < w ? (uint16_t)v : 0xbeef;
                    }
                }
                memset(a, 0x55, bytes);
                memset(b, 0xaa, bytes);
                memset(stats_a, 0x55, bytes);
                memset(stats_b, 0xaa, bytes);
                if (in_place) { memcpy(a, raw, bytes); memcpy(b, raw, bytes); }
                a[count] = b[count] = stats_a[count] = stats_b[count] = 0xf137;
                uint32_t split = nr_worker_split(worker, h);
                assert(!(split & 1U) && split >= h / 4U && split <= 3U * h / 4U);
                dispatches = 0;
                assert(!preview_pack_with_stats(in_place ? a : raw, 2U * pitch, w, h,
                    scale, &serial, copy ? stats_a : NULL));
                assert(!dispatches);
                assert(!preview_pack_with_stats(in_place ? b : raw, 2U * pitch, w, h,
                    scale, &parallel, copy ? stats_b : NULL));
                assert(dispatches == (unsigned)(temporal || spatial));
                assert(serial.ready && parallel.ready && !memcmp(a, b, bytes));
                assert(!copy || !memcmp(stats_a, stats_b, bytes));
                assert(a[count] == 0xf137 && b[count] == 0xf137);
                assert(stats_a[count] == 0xf137 && stats_b[count] == 0xf137);
                if (nr_a) {
                    assert(nr_a->valid == nr_b->valid);
                    assert(!memcmp(nr_a->history, nr_b->history, bytes));
                }
                nr_balance(worker, f & 1U ? 100U : 900U, f & 1U ? 900U : 100U);
            }
        }
    }
    nr_worker_stop(worker);
    temporal_nr_destroy(nr_a);
    temporal_nr_destroy(nr_b);
    free(raw); free(a); free(b); free(stats_a); free(stats_b);
}

int main(void)
{
#ifdef NR_CPU_AFFINITY
    unsigned long mask = 0;
    if (syscall(SYS_sched_getaffinity, 0, sizeof(mask), &mask) > 0 && !(mask & (mask - 1UL))) {
        assert(!nr_worker_start(480));
        puts("PASS: single CPU affinity keeps the RAW-only path");
        return 0;
    }
#endif
    check_dispatch();
    compare_frames(640, 480, 0);
    compare_frames(19, 161, 0);
    compare_frames(640, 480, 1);
    puts("PASS: dual NR rows, moving split, all strengths, Q3/RAW12, history, AGC copy and in-place output");
    return 0;
}
