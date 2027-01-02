#include "test_pattern.h"
#include "../liveview.h"
#include "../Output/output_route.h"
#include "../../Config/app_config.h"
#include <stdio.h>
#include <pthread.h>
#include <string.h>

enum {
    PATTERN_WIDTH = 640,
    PATTERN_HEIGHT = 480,
    PATTERN_Y_BYTES = PATTERN_WIDTH * PATTERN_HEIGHT,
    PATTERN_UV_BYTES = PATTERN_Y_BYTES / 2,
    PATTERN_FRAME_BYTES = PATTERN_Y_BYTES + PATTERN_UV_BYTES
};

typedef struct {
    HD_VIDEO_FRAME frame;
    void *mapping;
    unsigned id;
} TEST_PATTERN_BUFFER;

/* One selected image, one frame possibly still in JPEG, and a slot to
 * prepare a replacement before publishing it. Published pixels are immutable. */
static TEST_PATTERN_BUFFER buffers[DISPLAY_TEST_PATTERN_BUFFER_COUNT];
static TEST_PATTERN_BUFFER *selected, *in_flight;
static int leaving_raw;
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;

static HD_RESULT release_buffer(TEST_PATTERN_BUFFER *buffer)
{
    if (buffer->mapping) {
        HD_RESULT ret = hd_common_mem_munmap(buffer->mapping, PATTERN_FRAME_BYTES);
        if (ret != HD_OK) return ret;
        buffer->mapping = NULL;
    }
    if (buffer->frame.blk) {
        HD_RESULT ret = hd_common_mem_release_block(buffer->frame.blk);
        if (ret != HD_OK) return ret;
        buffer->frame.blk = 0;
    }
    return HD_OK;
}

/* Grayscale patterns from the 2026-12-26 video_liveview sample. */
static UINT8 pattern_luma(unsigned pattern, unsigned x, unsigned y)
{
    switch (pattern) {
    case 1: return y % 256U;
    case 2: return y >> 1;
    case 3: return y >> 2;
    case 4: return y < PATTERN_HEIGHT / 2 ? 0 : 255;
    case 5: return x % 256U;
    case 6:
        if (x < 256U) return x;
        if (x < 512U) return 511U - x;
        return x - 512U;
    case 7: return x >> 2;
    case 8: return (PATTERN_WIDTH - x) >> 2;
    case 9:
        if (x < 240U) return 64U * (1U + x / 80U);
        return x < 560U ? 0 : 255;
    case 10:
        if (x < 4U) return 64;
        return x < 628U ? 0 : 255;
    default: return 0;
    }
}

static void fill_pattern(UINT8 *pixels, unsigned pattern)
{
    if (pattern <= 4) {
        for (unsigned y = 0; y < PATTERN_HEIGHT; ++y)
            memset(pixels + y * PATTERN_WIDTH, pattern_luma(pattern, 0, y), PATTERN_WIDTH);
    } else {
        for (unsigned x = 0; x < PATTERN_WIDTH; ++x)
            pixels[x] = pattern_luma(pattern, x, 0);
        for (unsigned y = 1; y < PATTERN_HEIGHT; ++y)
            memcpy(pixels + y * PATTERN_WIDTH, pixels, PATTERN_WIDTH);
    }
    memset(pixels + PATTERN_Y_BYTES, 0x80, PATTERN_UV_BYTES);
}

static HD_RESULT prepare_buffer(TEST_PATTERN_BUFFER *buffer, unsigned id)
{
    HD_COMMON_MEM_VB_BLK block =
        hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, PATTERN_FRAME_BYTES, DDR_ID0);
    if (!block || block == HD_COMMON_MEM_VB_INVALID_BLK) return HD_ERR_NG;
    buffer->frame.blk = block;
    UINTPTR pa = hd_common_mem_blk2pa(block);
    if (!pa) return HD_ERR_NG;
    void *pixels = hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, pa, PATTERN_FRAME_BYTES);
    if (!pixels || (UINTPTR)pixels == (UINTPTR)-1) return HD_ERR_NG;
    buffer->mapping = pixels;
    fill_pattern(pixels, id);
    HD_RESULT ret = hd_common_mem_flush_cache(pixels, PATTERN_FRAME_BYTES);
    if (ret != HD_OK) return ret;

    buffer->frame = (HD_VIDEO_FRAME){
        .sign = MAKEFOURCC('V','F','R','M'),
        .ddr_id = DDR_ID0,
        .pxlfmt = HD_VIDEO_PXLFMT_YUV420,
        .dim = {PATTERN_WIDTH, PATTERN_HEIGHT},
        .pw = {PATTERN_WIDTH, PATTERN_WIDTH},
        .ph = {PATTERN_HEIGHT, PATTERN_HEIGHT / 2},
        .loff = {PATTERN_WIDTH, PATTERN_WIDTH},
        .phy_addr = {pa, pa + PATTERN_Y_BYTES},
        .blk = block
    };
    buffer->id = id;
    return HD_OK;
}

/* The control lock serializes source writes and Stop. The display worker
 * only sees published buffers and can finish its JPEG during a DSI switch. */
static void select_buffer(TEST_PATTERN_BUFFER *next)
{
    pthread_mutex_lock(&lock);
    TEST_PATTERN_BUFFER *previous = selected;
    selected = next;
    if (next) leaving_raw = 0;
    /* A display worker that leased the previous source must not submit it
     * to LCD0 after this change. Its source remains pinned until completion. */
    if (previous != next) output_route_video_changed();
    if (previous && previous != in_flight) (void)release_buffer(previous);
    pthread_mutex_unlock(&lock);
}

void liveview_clear_test_pattern(void)
{
    select_buffer(NULL);
}

static HD_RESULT prepare_pattern(unsigned id, TEST_PATTERN_BUFFER **next)
{
    pthread_mutex_lock(&lock);
    HD_RESULT ret = HD_ERR_NG;
    for (unsigned i = 0; i < DISPLAY_TEST_PATTERN_BUFFER_COUNT; ++i) {
        TEST_PATTERN_BUFFER *buffer = &buffers[i];
        if (buffer == selected || buffer == in_flight) continue;
        ret = release_buffer(buffer);
        if (ret != HD_OK) break;
        *next = buffer;
    }
    if (ret == HD_OK) {
        ret = prepare_buffer(*next, id);
        if (ret != HD_OK) (void)release_buffer(*next);
    }
    pthread_mutex_unlock(&lock);
    return ret;
}

/* The new video ticket can be visible while CFG is still being saved.
 * Do not let an intermediate camera frame reach MIPI in that interval. */
static int leave_raw(OUTPUT_ERROR *error)
{
    int source;
    if (app_config_get_int("mipi_source", &source)) return -1;
    if (!source) return 0;
    pthread_mutex_lock(&lock);
    leaving_raw = 1;
    pthread_mutex_unlock(&lock);
    if (!app_config_set_remote("mipi_source", "0", error)) return 0;
    pthread_mutex_lock(&lock);
    leaving_raw = 0;
    pthread_mutex_unlock(&lock);
    return -1;
}

const char *liveview_remote_test_pattern(unsigned id)
{
    if (id > LIVEVIEW_TEST_PATTERN_MAX) return "INVALID_TEST_PATTERN";

    const char *failure = NULL;
    liveview_control_lock();
    if (!liveview_is_running()) {
        failure = "LIVEVIEW_REQUIRED";
    } else if (!id) {
        liveview_clear_test_pattern();
    } else if (id != display_test_pattern_get()) {
        /* Allocate before leaving RAW. No pattern lock is held during CFG
         * save or a source change. The private slot is never leased on failure. */
        TEST_PATTERN_BUFFER *next = NULL;
        HD_RESULT ret = prepare_pattern(id, &next);
        OUTPUT_ERROR error = {0};
        if (ret != HD_OK) {
            printf("Display test pattern %u failed=%d\n", id, ret);
            failure = "TEST_PATTERN_FAILED";
        } else if (leave_raw(&error)) {
            (void)release_buffer(next);
            failure = error.code ? error.code : "TEST_PATTERN_FAILED";
        } else {
            select_buffer(next);
        }
    }
    liveview_control_unlock();
    return failure;
}

unsigned display_test_pattern_get(void)
{
    pthread_mutex_lock(&lock);
    unsigned id = selected ? selected->id : 0;
    pthread_mutex_unlock(&lock);
    return id;
}

int display_test_pattern_active(void)
{
    pthread_mutex_lock(&lock);
    int active = leaving_raw || selected != NULL;
    pthread_mutex_unlock(&lock);
    return active;
}

int display_test_pattern_acquire(HD_VIDEO_FRAME *frame)
{
    pthread_mutex_lock(&lock);
    int acquired = leaving_raw ? DISPLAY_PATTERN_PENDING : (selected ? (int)selected->id : 0);
    if (acquired > 0) {
        in_flight = selected;
        *frame = in_flight->frame;
    }
    pthread_mutex_unlock(&lock);
    return acquired;
}

void display_test_pattern_complete(void)
{
    pthread_mutex_lock(&lock);
    if (in_flight && in_flight != selected) (void)release_buffer(in_flight);
    in_flight = NULL;
    pthread_mutex_unlock(&lock);
}

HD_RESULT display_test_pattern_stop(void)
{
    pthread_mutex_lock(&lock);
    in_flight = selected = NULL;
    HD_RESULT ret = HD_OK;
    for (unsigned i = 0; i < DISPLAY_TEST_PATTERN_BUFFER_COUNT; ++i) {
        ret = release_buffer(&buffers[i]);
        if (ret != HD_OK) break;
    }
    pthread_mutex_unlock(&lock);
    return ret;
}
