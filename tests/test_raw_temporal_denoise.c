#include "Enhancement/Denoise/raw_temporal_denoise.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef RAW_TEMPORAL_TEST_ALLOCATOR
static int fail_after = -1, allocations;

void *raw_test_malloc(size_t size)
{
    void *p;
    if (fail_after == 0) return NULL;
    if (fail_after > 0) --fail_after;
    p = malloc(size);
    if (p) ++allocations;
    return p;
}

void raw_test_free(void *p)
{
    if (p) --allocations;
    free(p);
}

static void test_allocation_failure(void)
{
    RAW_TEMPORAL_DENOISE_STATE s = {0};
    RAW_TEMPORAL_DENOISE_PARAMS p = RAW_TEMPORAL_DENOISE_DEFAULTS;
    uint16_t a[25], before[25];
    uint32_t *history, *row, *legacy_history;
    uint16_t *motion, *previous_raw, *input_copy;
    unsigned i;
    int failure;
    p.legacy_enable = p.spatial_enable = p.motion_protection_enable = 1;
    for (i = 0; i < 25; ++i) a[i] = 1000;
    memcpy(before, a, sizeof(a));
    for (failure = 0; failure < 6; ++failure) {
        fail_after = failure;
        assert(raw_temporal_denoise_process(&s, a, 6, 3, 3, 1000, &p) == RAW_TEMPORAL_ERROR_MEMORY);
        assert(!s.history_q8 && !s.motion && !s.spatial_rows && !s.previous_raw && !s.spatial_input_copy && !s.valid);
        assert(!s.legacy_history_q8);
        assert(!allocations && !memcmp(a, before, sizeof(a)));
    }
    fail_after = -1;
    assert(raw_temporal_denoise_process(&s, a, 6, 3, 3, 1000, &p) == 2);
    history = s.history_q8; motion = s.motion; row = s.spatial_rows;
    legacy_history = s.legacy_history_q8;
    previous_raw = s.previous_raw; input_copy = s.spatial_input_copy;
    for (i = 0; i < 25; ++i) a[i] = 2000;
    memcpy(before, a, sizeof(a));
    for (failure = 0; failure < 6; ++failure) {
        fail_after = failure;
        assert(raw_temporal_denoise_process(&s, a, 10, 5, 5, 34000, &p) == RAW_TEMPORAL_ERROR_MEMORY);
        assert(s.history_q8 == history && s.motion == motion && s.spatial_rows == row);
        assert(s.valid && s.timestamp_us == 1000 && s.width == 3 && s.height == 3);
        assert(s.capacity == 9 && s.motion_capacity == 9 && s.spatial_width_capacity == 3);
        assert(s.previous_raw == previous_raw && s.previous_raw_capacity == 9 && previous_raw[0] == 1000);
        assert(history[0] == 1000U * 256U && !motion[0]);
        assert(s.legacy_history_q8 == legacy_history && s.legacy_history_capacity == 9);
        assert(legacy_history[0] == 1000U * 256U);
        assert(s.spatial_input_copy == input_copy && s.spatial_copy_capacity == 9);
        assert(allocations == 6 && !memcmp(a, before, sizeof(a)));
    }
    fail_after = -1;
    assert(raw_temporal_denoise_process(&s, a, 10, 5, 5, 34000, &p) == 2);
    raw_temporal_denoise_destroy(&s);
    assert(!allocations);
    puts("PASS: initial/growth allocation failures preserve pixels/state and leak no buffers");
}
#endif

static unsigned clamped(int index, unsigned length)
{
    if (index < 0) return 0;
    return (unsigned)index < length ? (unsigned)index : length - 1;
}

static void test_spatial(void)
{
    static const unsigned sizes[] = {3, 5, 9};
    static const unsigned shapes[][2] = {{1, 1}, {1, 6}, {7, 1}, {2, 3}, {5, 5}, {7, 6}};
    RAW_TEMPORAL_DENOISE_STATE s = {0};
    RAW_TEMPORAL_DENOISE_PARAMS p = RAW_TEMPORAL_DENOISE_DEFAULTS;
    uint16_t source[6][9], image[6][9], repeated[6][9];

    p.spatial_enable = 1;
    for (unsigned k = 0; k < sizeof(sizes) / sizeof(sizes[0]); ++k) {
        unsigned size = sizes[k], area = size * size;
        int radius = (int)size / 2;
        p.spatial_kernel_size = size;
        for (unsigned t = 0; t < sizeof(shapes) / sizeof(shapes[0]); ++t) {
            unsigned width = shapes[t][0], height = shapes[t][1];
            for (unsigned y = 0; y < height; ++y)
                for (unsigned x = 0; x < 9; ++x)
                    source[y][x] = x >= width ? 0x9876 :
                        (x + y) % 3 == 0 ? 65535 : (uint16_t)(1000 + x * 137 + y * 211);
            memcpy(image, source, sizeof(image));
            assert(raw_temporal_denoise_process(&s, &image[0][0], sizeof(image[0]),
                width, height, 1000, &p) == 2);
            for (unsigned y = 0; y < height; ++y) {
                for (unsigned x = 0; x < width; ++x) {
                    uint32_t sum = 0, mean;
                    for (int dy = -radius; dy <= radius; ++dy)
                        for (int dx = -radius; dx <= radius; ++dx)
                            sum += source[clamped((int)y + dy, height)][clamped((int)x + dx, width)];
                    mean = (sum * 256U + area / 2U) / area;
                    assert(image[y][x] == (mean + 128U) / 256U);
                }
                for (unsigned x = width; x < 9; ++x)
                    assert(image[y][x] == 0x9876);
            }
            memcpy(repeated, source, sizeof(repeated));
            assert(raw_temporal_denoise_process(&s, &repeated[0][0], sizeof(repeated[0]),
                width, height, 34000, &p) == 1);
            assert(!memcmp(image, repeated, sizeof(image)));
            assert(!s.history_q8 && !s.legacy_history_q8 && !s.motion);
        }
    }
    raw_temporal_denoise_destroy(&s);
    assert(!s.spatial_rows && !s.spatial_width_capacity && !s.spatial_input_copy);
    puts("PASS: 3/5/9 box mean matches naive replicated-border Q8 reference, tiny images and UINT16");
}


static uint16_t motion_frame(RAW_TEMPORAL_DENOISE_STATE *s,
    RAW_TEMPORAL_DENOISE_PARAMS *p, uint16_t value)
{
    assert(raw_temporal_denoise_process(s, &value, 2, 1, 1,
        s->timestamp_us + 33000U, p) > 0);
    return value;
}

static void test_motion_protection(void)
{
    RAW_TEMPORAL_DENOISE_STATE s = {0};
    RAW_TEMPORAL_DENOISE_PARAMS p = RAW_TEMPORAL_DENOISE_DEFAULTS;
    unsigned i;
    p.motion_protection_enable = 1;
    p.motion_history_limit_dn = 0;
    assert(motion_frame(&s, &p, 1000) == 1000);
    assert(motion_frame(&s, &p, 1004) == 1001);
    assert(s.history_q8[0] == 1000U * 256U + 128U && !s.motion[0]);

    p.motion_history_permille = 900;
    assert(motion_frame(&s, &p, 1000) == 1000);
    assert(motion_frame(&s, &p, 1004) == 1000);
    assert(s.history_q8[0] == 1000U * 256U + 102U);
    p.motion_history_permille = 990;
    assert(motion_frame(&s, &p, 1000) == 1000);
    assert(motion_frame(&s, &p, 1004) == 1000);
    assert(s.history_q8[0] == 1000U * 256U + 10U);
    p.motion_history_permille = 0;
    assert(motion_frame(&s, &p, 1000) == 1000);
    assert(motion_frame(&s, &p, 1004) == 1004 && !s.motion[0]);

    p.motion_history_permille = 875;
    assert(motion_frame(&s, &p, 1000) == 1000);
    assert(motion_frame(&s, &p, 1008) == 1008); /* Exact RAW-entry threshold. */
    assert(s.motion[0] == 4);
    for (i = 0; i < 3; ++i) {
        assert(motion_frame(&s, &p, (uint16_t)(1009 + i)) == 1009 + i);
        assert(s.motion[0] == 3 - i && s.history_q8[0] == (1009 + i) * 256U);
    }
    assert(motion_frame(&s, &p, 1009) == 1011 && !s.motion[0]);

    p.motion_hold_frames = 0;
    assert(motion_frame(&s, &p, 1000) == 1000);
    assert(motion_frame(&s, &p, 1008) == 1008 && s.motion[0] == 1);
    /* 7 DN is below RAW entry 8, but meets the relaxed threshold in bypass. */
    assert(motion_frame(&s, &p, 1015) == 1015 && s.motion[0] == 1);
    assert(motion_frame(&s, &p, 1015) == 1015 && !s.motion[0]);
    for (i = 0; i < 8; ++i) {
        RAW_TEMPORAL_DENOISE_PARAMS bad = p;
        uint16_t pixel = 1000;
        if (i == 0) bad.spatial_enable = 2;
        if (i == 1) bad.spatial_kernel_size = 7;
        if (i == 2) bad.motion_protection_enable = 2;
        if (i == 3) bad.motion_history_permille = 991;
        if (i == 4) bad.motion_strong_threshold_dn = 1;
        if (i == 5) bad.motion_hysteresis_dn = bad.motion_strong_threshold_dn;
        if (i == 6) bad.motion_hold_frames = 256;
        if (i == 7) bad.motion_strong_threshold_dn = 16384;
        assert(raw_temporal_denoise_process(&s, &pixel, 2, 1, 1, 1, &bad) == RAW_TEMPORAL_ERROR_PARAMS);
        assert(pixel == 1000 && s.history_q8[0] == 1015U * 256U);
    }

    p.motion_hold_frames = 255;
    assert(motion_frame(&s, &p, 1000) == 1000);
    assert(motion_frame(&s, &p, 65535) == 65535 && s.motion[0] == 256);
    for (i = 0; i < 255; ++i)
        assert(motion_frame(&s, &p, 65535) == 65535 && s.motion[0] == 255 - i);
    assert(motion_frame(&s, &p, 65531) == 65535);
    assert(s.history_q8[0] == 65535U * 256U - 128U);

    p.motion_protection_enable = 0;
    {
        uint16_t pixel = 0;
        assert(!raw_temporal_denoise_process(&s, &pixel, 2, 1, 1, 1, &p) && !s.valid);
    }
    p.motion_protection_enable = 1;
    assert(motion_frame(&s, &p, 0) == 0 && !s.motion[0] && !s.history_q8[0]);
    raw_temporal_denoise_destroy(&s);
    assert(!s.history_q8 && !s.motion && !s.motion_capacity);
}

static void test_motion_history_limit(void)
{
    RAW_TEMPORAL_DENOISE_STATE s = {0};
    RAW_TEMPORAL_DENOISE_PARAMS p = RAW_TEMPORAL_DENOISE_DEFAULTS;
    p.motion_protection_enable = 1;
    p.motion_history_permille = 500;
    assert(p.motion_history_limit_dn == 1);

    for (unsigned spatial = 0; spatial <= 1; ++spatial) {
        p.spatial_enable = spatial;
        raw_temporal_denoise_reset(&s);
        assert(motion_frame(&s, &p, 8005) == 8005);
        assert(motion_frame(&s, &p, 8000) == 8001 && !s.motion[0]);
        assert(s.history_q8[0] == 8001U * 256U);
        assert(motion_frame(&s, &p, 8000) == 8001);
        assert(s.history_q8[0] == 8000U * 256U + 128U);

        raw_temporal_denoise_reset(&s);
        assert(motion_frame(&s, &p, 8000) == 8000);
        assert(motion_frame(&s, &p, 8005) == 8004 && !s.motion[0]);
        assert(s.history_q8[0] == 8004U * 256U);
        assert(motion_frame(&s, &p, 8015) == 8015 && s.motion[0] == 4);
        assert(s.history_q8[0] == 8015U * 256U);
    }
    p.motion_history_limit_dn = 0;
    assert(motion_frame(&s, &p, 8005) == 8005);
    assert(motion_frame(&s, &p, 8000) == 8003);
    assert(s.history_q8[0] == 8002U * 256U + 128U);
    p.motion_history_limit_dn = 16384;
    assert(raw_temporal_denoise_validate(&p) == RAW_TEMPORAL_ERROR_PARAMS);
    raw_temporal_denoise_destroy(&s);
    puts("PASS: signed RAW history correction capped at 1 DN, Q8 decay, RAW bypass and limit off");
}

static void test_temporal_cascade(void)
{
    RAW_TEMPORAL_DENOISE_STATE s = {0};
    RAW_TEMPORAL_DENOISE_PARAMS p = RAW_TEMPORAL_DENOISE_DEFAULTS;
    p.legacy_enable = p.motion_protection_enable = 1;
    p.motion_history_permille = 500;
    p.motion_history_limit_dn = 0;
    p.motion_hold_frames = 1;

    for (unsigned spatial = 0; spatial <= 1; ++spatial) {
        p.spatial_enable = spatial;
        assert(motion_frame(&s, &p, 1000) == 1000);
        assert(motion_frame(&s, &p, 1004) == 1001);
        assert(s.legacy_history_q8[0] == 1001U * 256U);
        assert(s.history_q8[0] == 1000U * 256U + 128U && !s.motion[0]);

        /* The Legacy output is 1003 DN, but the unfiltered 1009 DN
         * still reaches the motion threshold and bypasses the cascade. */
        assert(motion_frame(&s, &p, 1009) == 1009);
        assert(s.legacy_history_q8[0] == 1003U * 256U);
        assert(s.history_q8[0] == 1009U * 256U && s.motion[0] == 2);
        assert(motion_frame(&s, &p, 1010) == 1010 && s.motion[0] == 1);
    }
    raw_temporal_denoise_destroy(&s);
    puts("PASS: Legacy and motion use separate histories and RAW bypass in cascade");
}

static void test_legacy_history_limit(void)
{
    RAW_TEMPORAL_DENOISE_STATE s = {0};
    RAW_TEMPORAL_DENOISE_PARAMS p = RAW_TEMPORAL_DENOISE_DEFAULTS;
    p.legacy_enable = 1;
    assert(p.legacy_history_limit_dn == 0);
    p.legacy_history_limit_dn = 3;

    for (unsigned spatial = 0; spatial <= 1; ++spatial) {
        p.spatial_enable = spatial;
        raw_temporal_denoise_reset(&s);
        assert(motion_frame(&s, &p, 8008) == 8008);
        assert(motion_frame(&s, &p, 8000) == 8003);
        assert(s.history_q8[0] == 8003U * 256U);
        assert(motion_frame(&s, &p, 8000) == 8002);
        assert(s.history_q8[0] == 8002U * 256U + 64U);
        assert(motion_frame(&s, &p, 8020) == 8020);
        assert(s.history_q8[0] == 8020U * 256U);

        raw_temporal_denoise_reset(&s);
        assert(motion_frame(&s, &p, 8000) == 8000);
        assert(motion_frame(&s, &p, 8002) == 8001);
        assert(s.history_q8[0] == 8000U * 256U + 128U);
        raw_temporal_denoise_reset(&s);
        assert(motion_frame(&s, &p, 8000) == 8000);
        assert(motion_frame(&s, &p, 8008) == 8005);
        assert(s.history_q8[0] == 8005U * 256U);
    }
    assert(!s.motion && !s.previous_raw);
    p.legacy_history_limit_dn = 0;
    assert(motion_frame(&s, &p, 8008) == 8008);
    assert(motion_frame(&s, &p, 8000) == 8006);
    p.legacy_history_limit_dn = 16384;
    assert(raw_temporal_denoise_validate(&p) == RAW_TEMPORAL_ERROR_PARAMS);
    raw_temporal_denoise_destroy(&s);
    puts("PASS: Legacy history cap, small-change smoothing and large-change pass-through");
}

static void test_mean_separate_output(unsigned legacy_enabled)
{
    enum { HEIGHT = 5, MAX_WIDTH = 640 };
    static const unsigned widths[] = {9, 10, 11, 17, 18, 19, MAX_WIDTH};
    static const unsigned sizes[] = {3, 5, 9};
    uint16_t input[HEIGHT][MAX_WIDTH + 3], in_place[HEIGHT][MAX_WIDTH + 3];
    uint16_t output[HEIGHT][MAX_WIDTH + 5];
    RAW_TEMPORAL_DENOISE_STATE scalar = {0}, separate = {0};
    RAW_TEMPORAL_DENOISE_PARAMS p = RAW_TEMPORAL_DENOISE_DEFAULTS;
    uint64_t timestamp = 1000;
    unsigned i, frame, y, x;

    p.spatial_enable = p.motion_protection_enable = 1;
    p.legacy_enable = legacy_enabled;
    for (i = 0; i < sizeof(widths) / sizeof(widths[0]); ++i) {
        unsigned width = widths[i];
        size_t count = (size_t)width * HEIGHT;
        for (frame = 0; frame < 18; ++frame) {
            int expected, actual;
            p.spatial_kernel_size = sizes[frame / 6];
            if (frame == 4) timestamp += 300000;
            for (y = 0; y < HEIGHT; ++y) {
                for (x = 0; x < MAX_WIDTH + 3; ++x) {
                    /* Near saturation, threshold equality, scene jumps, and
                     * signed differences from neighbors on both sides. */
                    unsigned base = frame % 6 < 4 ? 65535U : 32768U;
                    input[y][x] = x < width ? (uint16_t)(base - ((x <= 1 && y <= 1) ? 0 :
                        (x * 7 + y * 3 + frame) % 17)) : 0x7654;
                }
                for (x = 0; x < MAX_WIDTH + 5; ++x) output[y][x] = 0x4567;
            }
            memcpy(in_place, input, sizeof(input));
            expected = raw_temporal_denoise_process(&scalar, &in_place[0][0], sizeof(input[0]),
                width, HEIGHT, timestamp, &p);
            actual = raw_temporal_denoise_process_to(&separate, &input[0][0], sizeof(input[0]),
                &output[0][0], sizeof(output[0]), width, HEIGHT, timestamp, &p);
            assert(expected > 0 && actual == expected);
            for (y = 0; y < HEIGHT; ++y) {
                assert(!memcmp(in_place[y], output[y], width * sizeof(uint16_t)));
                assert(!memcmp(separate.previous_raw + (size_t)y * width, input[y], width * sizeof(uint16_t)));
                for (x = width; x < MAX_WIDTH + 5; ++x) assert(output[y][x] == 0x4567);
                for (x = width; x < MAX_WIDTH + 3; ++x) assert(input[y][x] == 0x7654);
            }
            assert(!memcmp(scalar.history_q8, separate.history_q8, count * sizeof(uint32_t)));
            if (legacy_enabled)
                assert(!memcmp(scalar.legacy_history_q8, separate.legacy_history_q8, count * sizeof(uint32_t)));
            assert(!memcmp(scalar.motion, separate.motion, count * sizeof(uint16_t)));
            assert(!memcmp(scalar.previous_raw, separate.previous_raw, count * sizeof(uint16_t)));
            assert(!memcmp(scalar.spatial_rows, separate.spatial_rows, 2U * width * sizeof(uint32_t)));
            timestamp += 33333;
        }
    }
    raw_temporal_denoise_destroy(&scalar);
    raw_temporal_denoise_destroy(&separate);
    puts("PASS: 3/5/9 mean + protected temporal smoothing separate output matches in-place processing");
}

static void test_mean_motion(unsigned legacy_enabled)
{
    enum { WIDTH = 9, HEIGHT = 9, CENTER = 4 * WIDTH + 4 };
    RAW_TEMPORAL_DENOISE_STATE s = {0};
    RAW_TEMPORAL_DENOISE_PARAMS p = RAW_TEMPORAL_DENOISE_DEFAULTS;
    uint16_t input[WIDTH * HEIGHT], output[WIDTH * HEIGHT];

    p.spatial_enable = p.motion_protection_enable = 1;
    p.legacy_enable = legacy_enabled;
    p.spatial_kernel_size = 9;
    for (unsigned i = 0; i < WIDTH * HEIGHT; ++i) input[i] = 1000;
    assert(raw_temporal_denoise_process_to(&s, input, WIDTH * 2, output, WIDTH * 2,
        WIDTH, HEIGHT, 1000, &p) == 2);

    /* The 9x9 mean changes by only 24/81 DN. The coherent vertical RAW step
     * still enters RAW immediately, using the original unsmoothed pixel. */
    input[CENTER - WIDTH] = input[CENTER] = input[CENTER + WIDTH] = 1008;
    assert(raw_temporal_denoise_process_to(&s, input, WIDTH * 2, output, WIDTH * 2,
        WIDTH, HEIGHT, 34000, &p) == 1);
    assert(output[CENTER] == 1008 && s.motion[CENTER] == 4);
    assert(s.history_q8[CENTER] == 1008U * 256U && s.previous_raw[CENTER] == 1008);
    assert(!s.spatial_input_copy);
    raw_temporal_denoise_destroy(&s);
    puts("PASS: mean filter retains coherent RAW bypass for strong motion");
}


static void test_fused_reset(void)
{
    RAW_TEMPORAL_DENOISE_STATE s = {0};
    RAW_TEMPORAL_DENOISE_PARAMS p = RAW_TEMPORAL_DENOISE_DEFAULTS;
    uint16_t a[9];
    unsigned i;
    p.spatial_enable = p.motion_protection_enable = 1;
    for (i = 0; i < 9; ++i) a[i] = 1000;
    assert(raw_temporal_denoise_process(&s, a, 6, 3, 3, 1000, &p) == 2);
    for (i = 0; i < 9; ++i) a[i] = 1016;
    a[4] = 1024;
    assert(raw_temporal_denoise_process(&s, a, 6, 3, 3, 34000, &p) == 1);
    assert(a[4] == 1024 && s.history_q8[4] == 1024U * 256U);
    assert(s.motion[4] == 4);
    raw_temporal_denoise_reset(&s);
    for (i = 0; i < 9; ++i) a[i] = 1000;
    a[4] = 1001;
    assert(raw_temporal_denoise_process(&s, a, 6, 3, 3, 67000, &p) == 2);
    assert(a[4] == 1000 && s.history_q8[4] == 1000U * 256U + 28U && !s.motion[4]);
    assert(raw_temporal_denoise_process(&s, a, 6, 3, 3, 67000, &p) == 2);
    assert(raw_temporal_denoise_process(&s, a, 6, 3, 3, 317001, &p) == 2);
    assert(raw_temporal_denoise_process(&s, a, 4, 2, 2, 350001, &p) == 2);
    assert(s.width == 2 && s.height == 2);
    p.spatial_enable = 0;
    assert(raw_temporal_denoise_process(&s, a, 4, 2, 2, 383001, &p) == 2);
    raw_temporal_denoise_destroy(&s);
}

int main(void)
{
    RAW_TEMPORAL_DENOISE_STATE s = {0};
    RAW_TEMPORAL_DENOISE_PARAMS p = {.legacy_enable = 1, .threshold_dn = 12, .history_shift = 2}, got;
    uint16_t pixel = 9400;
    uint32_t history;
    unsigned i;
    raw_temporal_denoise_get_params(&got);
    assert(!raw_temporal_denoise_enabled(&got) &&
        got.threshold_dn == 12 && got.history_shift == 2);
    assert(raw_temporal_denoise_set_params(&p) == 0);
    raw_temporal_denoise_get_params(&got); assert(!memcmp(&p, &got, sizeof(p)));
    assert(raw_temporal_denoise_process(&s, &pixel, 2, 1, 1, 1000, &p) == 2 && pixel == 9400);
    pixel = 9404;
    assert(raw_temporal_denoise_process(&s, &pixel, 2, 1, 1, 34000, &p) == 1 && pixel == 9401);
    pixel = 9398;
    assert(raw_temporal_denoise_process(&s, &pixel, 2, 1, 1, 67000, &p) == 1 && pixel == 9400);
    assert(s.history_q8[0] == 9400U * 256 + 64); /* Preserve 0.25 DN internally. */
    pixel = 9500;
    assert(raw_temporal_denoise_process(&s, &pixel, 2, 1, 1, 100000, &p) == 1 && pixel == 9500);
    pixel = 16384;
    assert(raw_temporal_denoise_process(&s, &pixel, 2, 1, 1, 133000, &p) == 1);
    assert(pixel == 16384 && s.timestamp_us == 133000);
    pixel = 9492;
    assert(raw_temporal_denoise_process(&s, &pixel, 2, 1, 1, 400001, &p) == 2 && pixel == 9492);
    pixel = 9496;
    assert(raw_temporal_denoise_process(&s, &pixel, 2, 1, 1, 400001, &p) == 2 && pixel == 9496);
    p.history_shift = 1; pixel = 9494;
    assert(raw_temporal_denoise_process(&s, &pixel, 2, 1, 1, 433001, &p) == 2 && pixel == 9494);
    p.legacy_enable = 0; pixel = 9480;
    assert(raw_temporal_denoise_process(&s, &pixel, 2, 1, 1, 466001, &p) == 0 && pixel == 9480 && !s.valid);
    p.legacy_enable = 1;
    assert(raw_temporal_denoise_process(&s, &pixel, 2, 1, 1, 499001, &p) == 2 && pixel == 9480);
    for (i = 0; i < 3; ++i) {
        RAW_TEMPORAL_DENOISE_PARAMS bad = p;
        if (i == 0) bad.legacy_enable = 2;
        if (i == 1) bad.threshold_dn = 0;
        if (i == 2) bad.history_shift = 4;
        assert(raw_temporal_denoise_set_params(&bad) == -1);
        assert(raw_temporal_denoise_process(&s, &pixel, 2, 1, 1, 532001, &bad) == -1);
    }
    {
        uint16_t rows[2][3] = {{0, 16383, 65535}, {1000, 1004, 65535}};
        assert(raw_temporal_denoise_process(&s, &rows[0][0], 6, 2, 2, 600000, &p) == 2);
        assert(rows[0][0] == 0 && rows[0][1] == 16383 && rows[0][2] == 65535 && rows[1][2] == 65535);
        rows[1][0] = 1004;
        assert(raw_temporal_denoise_process(&s, &rows[0][0], 6, 2, 2, 633000, &p) == 1 && rows[1][0] == 1002);
        rows[0][1] = 16384;
        assert(raw_temporal_denoise_process(&s, &rows[0][0], 6, 2, 2, 666000, &p) == 1);
        assert(rows[0][1] == 16384 && rows[0][2] == 65535 && rows[1][2] == 65535);
        history = s.history_q8[0];
        assert(raw_temporal_denoise_process(&s, &rows[0][0], 3, 2, 2, 699000, &p) == RAW_TEMPORAL_ERROR_LAYOUT);
        assert(s.history_q8[0] == history && s.timestamp_us == 666000);
    }
    /* Corrected RAW16 keeps native DN units: no mask, clamp or right shift.
     * Exercise all weights at UINT16_MAX, including the largest Q8 sum. */
    for (i = 1; i <= 3; ++i) {
        RAW_TEMPORAL_DENOISE_STATE wide = {0};
        RAW_TEMPORAL_DENOISE_PARAMS q = {.legacy_enable = 1, .threshold_dn = 12, .history_shift = i};
        uint16_t value = 65535;
        assert(raw_temporal_denoise_process(&wide, &value, 2, 1, 1, 1000, &q) == 2);
        assert(value == 65535 && wide.history_q8[0] == 65535U * 256U);
        value = 65527;
        assert(raw_temporal_denoise_process(&wide, &value, 2, 1, 1, 34000, &q) == 1);
        assert(value == 65535U - (8U >> i));
        value = 20000;
        assert(raw_temporal_denoise_process(&wide, &value, 2, 1, 1, 67000, &q) == 1 && value == 20000);
        value = 20012;
        assert(raw_temporal_denoise_process(&wide, &value, 2, 1, 1, 100000, &q) == 1);
        assert(wide.history_q8[0] == 20000U * 256U + 12U * 256U / (1U << i));
        raw_temporal_denoise_destroy(&wide);
    }
    raw_temporal_denoise_destroy(&s); assert(!s.history_q8 && !s.valid && !s.capacity);
    raw_temporal_denoise_destroy(&s);
    test_spatial();

    test_mean_separate_output(0);
    test_mean_separate_output(1);
    test_mean_motion(0);
    test_mean_motion(1);
    test_motion_protection();
    test_motion_history_limit();
    test_temporal_cascade();
    test_legacy_history_limit();
    test_fused_reset();
#ifdef RAW_TEMPORAL_TEST_ALLOCATOR
    test_allocation_failure();
#endif
    puts("PASS: native RAW14/corrected UINT16 through 65535, all Q8 weights, threshold/reset/layout and padding");
    puts("PASS: spatial original-neighbor/Q8/edges, adjustable history, motion entry/hold/hysteresis/reset and fused RAW bypass");
    return 0;
}
