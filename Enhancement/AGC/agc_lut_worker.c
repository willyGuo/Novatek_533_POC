/* Ported from Tiffany_thermal/agc_weighted.c; specialized for NT533 RAW12.
 * Fixed: 4096 native RAW12 bins, populated-bin redistribution, global mapping,
 * output brightness stabilization.
 */
#include "agc_internal.h"
#include "agc_frame.h"
#include "../Preview/preview_pack.h"
#include "agc_tone_fit.h"
#include "agc_mode.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <limits.h>
#include <pthread.h>
#ifdef __linux__
#include <unistd.h>
#endif

typedef enum {
    AGC_LUT_IDLE,
    AGC_LUT_CALCULATING,
    /* Completed jobs start here. */
    AGC_LUT_ERROR,
    AGC_LUT_TONE_READY
} AGC_LUT_STATE;

typedef union {
    AGC_WEIGHTED_PARAMS weighted;
    AGC_HISTOGRAM_P1_P99_PARAMS histogram;
} AGC_LUT_PARAMS;

struct AGC_WEIGHTED_WORKER {
    pthread_t thread;
    pthread_mutex_t lock;
    pthread_cond_t ready;
    uint32_t width, height;

    /* RAW thread only. */
    int active_valid;
    int input_q3;
    AGC_MODE previous_mode;
    AGC_LUT_PARAMS previous_params;
    unsigned generation;

    /* Shared under lock. One job may be pending or running at a time. */
    int stop;
    AGC_LUT_STATE job_state;
    unsigned job_generation;
    AGC_MODE job_mode;
    AGC_LUT_PARAMS job_params;
    const uint16_t *job_input;
    /* The RAW thread swaps slots under the lock. The worker writes only
     * the inactive slot and cannot change the LUT the current frame uses. */
    unsigned active_slot;
    AGC_WEIGHTED_LUT results[2];

    /* Private copy for temporary VCAP maps and capture requests. */
    AGC_WEIGHTED_WORKSPACE workspace;
    AGC_HISTOGRAM_P1_P99_STATE histogram_state;
    uint16_t input[]; /* Unfiltered statistics job only. */
};

/* One brightness anchor per worker. Never blend a previous scene into the CDF. */
typedef struct {
    int valid;
    double raw_mean, gray_mean;
} WEIGHTED_BRIGHTNESS;

static int weighted_brightness_bias(WEIGHTED_BRIGHTNESS *anchor, const uint32_t *histogram,
    uint64_t pixels, const uint16_t *lut, unsigned first)
{
    /* Use the actual scene, never the synthetic Hot Memory counts. Trim
     * exactly floor(2%) per tail, including partial boundary bins. */
    uint64_t trim = pixels / 50U, end = pixels - trim, seen = 0;
    uint64_t raw_sum = 0, lut_sum = 0;
    for (unsigned i = first; i < AGC_WEIGHTED_BINS && seen < end; ++i) {
        if (!histogram[i]) continue;
        uint64_t left = seen > trim ? seen : trim;
        seen += histogram[i];
        uint64_t right = seen < end ? seen : end;
        if (right <= left) continue;
        uint64_t count = right - left;
        raw_sum += count * i;
        lut_sum += count * lut[i];
    }
    double n = (double)(pixels - 2 * trim);
    double raw = raw_sum / n;
    double gray = lut_sum / (16.0 * n);
    if (!anchor->valid || fabs(raw - anchor->raw_mean) > 6.0) {
        *anchor = (WEIGHTED_BRIGHTNESS){1, raw, gray};
        return 0;
    }

    anchor->raw_mean += (raw - anchor->raw_mean) / 16.0;
    /* Hold only the gray reference inside the deadband. Still apply the
     * bias below to cancel jitter. Ramp smoothly to normal tracking at 2 Gray. */
    double delta = gray - anchor->gray_mean;
    double magnitude = fabs(delta);
    if (magnitude >= 2.0)
        anchor->gray_mean += delta / 16.0;
    else if (magnitude > 0.5)
        anchor->gray_mean += delta * (magnitude - 0.5) / 24.0;

    /* Only shift brightness. One Gray is 16 LUT codes, so +/-8 is +/-128. */
    int bias = (int)lround((anchor->gray_mean - gray) * 16.0);
    return bias > 128 ? 128 : bias < -128 ? -128 : bias;
}

static void weighted_stabilize(WEIGHTED_BRIGHTNESS *anchor, const uint32_t *histogram,
    uint64_t pixels, const uint16_t *lut, unsigned first, uint16_t *out)
{
    int bias = weighted_brightness_bias(anchor, histogram, pixels, lut, first);
    if (!bias) {
        if (out != lut) memcpy(out, lut, AGC_WEIGHTED_BINS * sizeof(*out));
        return;
    }
    for (unsigned i = 0; i < AGC_WEIGHTED_BINS; ++i) {
        int value = lut[i] + bias;
        out[i] = (uint16_t)(value < 0 ? 0 : value > 4095 ? 4095 : value);
    }
}

static void *weighted_worker_run(void *arg)
{
    AGC_WEIGHTED_WORKER *worker = arg;
#ifdef __linux__
    (void)nice(5);
#endif
    unsigned history_generation = 0;
    WEIGHTED_BRIGHTNESS brightness = {0};
    const size_t row_bytes = worker->width * sizeof(uint16_t);

    pthread_mutex_lock(&worker->lock);
    while (!worker->stop) {
        if (worker->job_state != AGC_LUT_CALCULATING) {
            pthread_cond_wait(&worker->ready, &worker->lock);
            continue;
        }
        unsigned generation = worker->job_generation;
        AGC_MODE mode = worker->job_mode;
        /* RAW cannot overwrite these settings while the job is calculating. */
        const AGC_WEIGHTED_PARAMS *params = &worker->job_params.weighted;
        const AGC_HISTOGRAM_P1_P99_PARAMS *histogram_params = &worker->job_params.histogram;
        const int histogram_job = mode == AGC_MODE_HISTOGRAM_P1_P99;
        AGC_WEIGHTED_LUT *published = &worker->results[worker->active_slot ^ 1U];
        pthread_mutex_unlock(&worker->lock);

        if (generation != history_generation) {
            agc_weighted_state_reset(&worker->workspace);
            agc_histogram_p1_p99_state_reset(&worker->histogram_state);
            brightness.valid = 0;
            history_generation = generation;
        }
        uint64_t pixels = (uint64_t)worker->width * worker->height;
        AGC_WEIGHTED_WORKSPACE *ws = &worker->workspace;
        int result;
        if (histogram_job) {
            uint16_t low, high;
            weighted_histogram(ws, worker->job_input, row_bytes, worker->width, worker->height);
            result = agc_histogram_p1_p99_build_lut(ws->histogram, ws->scratch, pixels,
                histogram_params, &worker->histogram_state, &low, &high);
            if (result >= 0) {
                unsigned span = AGC_WEIGHTED_BINS - 1U;
                if (result == AGC_HISTOGRAM_P1_P99_STATUS_MIN_SPAN)
                    span = histogram_params->minimum_span_dn;
                else if (result == AGC_HISTOGRAM_P1_P99_STATUS_OK)
                    span = (unsigned)high - low;
                ws->stats_valid = 0;
                ws->adaptive_caps_valid = 0;
                ws->tone_slope_limit_q8 = WEIGHTED_RAW12_MAX_Q8 / span;
            }
        } else {
            result = agc_weighted_build_lut_u12(worker->job_input, row_bytes,
                worker->width, worker->height, ws, params);
        }
        if (result >= 0) {
            if (histogram_job) {
                const int flat = result == AGC_HISTOGRAM_P1_P99_STATUS_FLAT_RANGE;
                for (unsigned i = 0; i < AGC_WEIGHTED_BINS; ++i)
                    published->points[i] = flat ? (uint16_t)i : (uint16_t)ws->scratch[i];
            } else {
                if (ws->scene_changed) brightness.valid = 0;
                weighted_stabilize(&brightness, ws->histogram, pixels, ws->lut,
                    ws->stats.first, published->points);
            }
            published->tone = weighted_build_tone(ws, published->points, pixels);
        }
        pthread_mutex_lock(&worker->lock);
        worker->job_state = result < 0 ? AGC_LUT_ERROR : AGC_LUT_TONE_READY;
    }
    pthread_mutex_unlock(&worker->lock);
    return NULL;
}

AGC_WEIGHTED_WORKER *agc_weighted_worker_start(uint32_t width, uint32_t height)
{
    const uint64_t pixels = (uint64_t)width * height;
    if (!pixels || pixels > UINT32_MAX ||
        pixels > (SIZE_MAX - sizeof(AGC_WEIGHTED_WORKER)) / sizeof(uint16_t))
        return NULL;
    AGC_WEIGHTED_WORKER *worker = calloc(1, sizeof(*worker) + (size_t)pixels * sizeof(uint16_t));
    if (!worker) return NULL;
    worker->width = width;
    worker->height = height;
    if (pthread_mutex_init(&worker->lock, NULL) != 0)
        goto free_worker;
    if (pthread_cond_init(&worker->ready, NULL) != 0)
        goto destroy_lock;
    if (pthread_create(&worker->thread, NULL, weighted_worker_run, worker) == 0)
        return worker;
    pthread_cond_destroy(&worker->ready);
destroy_lock:
    pthread_mutex_destroy(&worker->lock);
free_worker:
    free(worker);
    return NULL;
}

void agc_weighted_worker_stop(AGC_WEIGHTED_WORKER *worker)
{
    if (!worker) return;
    pthread_mutex_lock(&worker->lock);
    worker->stop = 1;
    pthread_cond_signal(&worker->ready);
    pthread_mutex_unlock(&worker->lock);
    pthread_join(worker->thread, NULL);
    pthread_cond_destroy(&worker->ready);
    pthread_mutex_destroy(&worker->lock);
    free(worker);
}

void agc_weighted_worker_reset(AGC_WEIGHTED_WORKER *worker)
{
    if (!worker) return;
    ++worker->generation;
}

void agc_lut_worker_clear(AGC_WEIGHTED_WORKER *worker)
{
    if (!worker) return;
    worker->active_valid = 0;
    agc_weighted_worker_reset(worker);
}

int agc_lut_worker_update_frame(AGC_WEIGHTED_WORKER *worker, const uint16_t *input,
    size_t stride, const AGC_WEIGHTED_PARAMS *params, const AGC_HISTOGRAM_P1_P99_PARAMS *histogram_params,
    const AGC_WEIGHTED_LUT **lut, AGC_ISP_PREVIEW *preview)
{
    if (preview) {
        preview->ready = 0;
        preview->borrowed = 0;
    }
    if (!worker || !lut || !weighted_frame_layout_valid(input, stride, worker->width, worker->height) ||
        (params ? agc_weighted_validate_params(params) : agc_histogram_p1_p99_validate_params(histogram_params)))
        return -1;

    AGC_MODE mode = params ? AGC_MODE_WEIGHTED : AGC_MODE_HISTOGRAM_P1_P99;
    int input_q3 = preview && preview->input_q3;
    int mode_changed = worker->previous_mode != mode || worker->input_q3 != input_q3;
    worker->input_q3 = input_q3;
    if (mode_changed)
        worker->active_valid = 0;
    int history_matches = !mode_changed &&
        (params ? weighted_history_matches(&worker->previous_params.weighted, params) :
        agc_histogram_p1_p99_history_matches(&worker->previous_params.histogram, histogram_params));
    if (!history_matches) {
        if (preview) temporal_nr_reset(preview->nr);
        agc_weighted_worker_reset(worker);
        worker->previous_mode = mode;
        if (params)
            worker->previous_params.weighted = *params;
        else
            worker->previous_params.histogram = *histogram_params;
    }
    int status = 0;
    int locked = pthread_mutex_trylock(&worker->lock) == 0;
    if (locked && worker->job_state >= AGC_LUT_ERROR) {
        AGC_LUT_STATE completed = worker->job_state;
        worker->job_state = AGC_LUT_IDLE;
        if (worker->job_generation == worker->generation) {
            if (completed == AGC_LUT_ERROR) {
                status = -1;
            } else {
                uint64_t revision = worker->results[worker->active_slot].revision + 1U;
                worker->active_slot ^= 1U;
                worker->results[worker->active_slot].revision = revision;
                worker->active_valid = 1;
            }
        }
    }
    *lut = worker->active_valid ? &worker->results[worker->active_slot] : NULL;
    if (locked) {
        /* Keep one job in flight. Busy frames reuse the last usable LUT. */
        if (status == 0 && worker->job_state == AGC_LUT_IDLE) {
            worker->job_input = worker->input;
            /* Both modes can borrow an unfiltered, packed RAW12 plane. */
            if (!input_q3 && preview && preview->lend_input && stride == worker->width * sizeof(*input)) {
                /* The caller applies the current LUT after we release this lock.
                 * Both threads only read the completed DMA plane. */
                worker->job_input = input;
                preview->borrowed = 1;
            } else if (preview && preview->pixels && *lut) {
                /* Write this frame's RAWALL input in the job-copy pass. */
                status = preview_pack_with_stats(input, stride, preview->pixels, worker->width,
                    worker->height, &(*lut)->tone, worker->input, preview->nr, input_q3);
                preview->ready = status == 0;
            } else {
                size_t row_bytes = worker->width * sizeof(*input);
                if (input_q3) {
                    /* First statistics job has no tone yet. Convert only the
                     * histogram copy. Keep the display/source plane in Q3. */
                    for (uint32_t y = 0; y < worker->height; ++y) {
                        const uint16_t *row = (const uint16_t *)((const uint8_t *)input + y * stride);
                        uint16_t *dst = worker->input + (size_t)y * worker->width;
                        for (uint32_t x = 0; x < worker->width; ++x)
                            dst[x] = row[x] >= 32760U ? 4095U : (uint16_t)((row[x] + 4U) >> 3);
                    }
                } else if (stride == row_bytes) {
                    memcpy(worker->input, input, row_bytes * worker->height);
                } else {
                    for (uint32_t y = 0; y < worker->height; ++y)
                        memcpy(worker->input + (size_t)y * worker->width,
                            (const uint8_t *)input + y * stride, row_bytes);
                }
            }
            if (status == 0) {
                worker->job_mode = mode;
                if (params)
                    worker->job_params.weighted = *params;
                else
                    worker->job_params.histogram = *histogram_params;
                worker->job_generation = worker->generation;
                worker->job_state = AGC_LUT_CALCULATING;
                pthread_cond_signal(&worker->ready);
            }
        }
        pthread_mutex_unlock(&worker->lock);
    }
    return status;
}
