"""Exercise LUT scheduling and ISP preview for both AGCs."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def main():
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    assert compiler, "gcc is required"
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="lut_worker_") as directory:
        tmp = Path(directory)
        unit = tmp / "worker.c"
        source = '"\n#include "'.join((ROOT / filename).as_posix() for filename in (
            "Enhancement/AGC/agc_weighted.c", "Enhancement/AGC/agc_tone_fit.c",
            "Enhancement/AGC/agc_lut_worker.c", "Enhancement/Preview/preview_pack.c"))
        unit.write_text('#include <assert.h>\n#include <stdio.h>\n#include <time.h>\n'
                        '#include "' + source + '"\n' + r'''
static uint64_t test_now_us(void)
{
    struct timespec now;
    assert(clock_gettime(CLOCK_MONOTONIC, &now) == 0);
    return (uint64_t)now.tv_sec * 1000000U + (uint64_t)now.tv_nsec / 1000U;
}
static int has_job(AGC_WEIGHTED_WORKER *w)
{
    pthread_mutex_lock(&w->lock);
    int pending = w->job_state != AGC_LUT_IDLE;
    pthread_mutex_unlock(&w->lock);
    return pending;
}
static void wait_for_job(AGC_WEIGHTED_WORKER *w)
{
    uint64_t deadline = test_now_us() + 2000000U;
    for (;;) {
        pthread_mutex_lock(&w->lock);
        int busy = w->job_state == AGC_LUT_CALCULATING;
        pthread_mutex_unlock(&w->lock);
        if (!busy) return;
        assert(test_now_us() < deadline);
        struct timespec pause = { .tv_nsec = 1000000L };
        nanosleep(&pause, NULL);
    }
}
static void test_tone_results(void)
{
    const uint16_t input[] = {1900, 1902, 1904, 1906, 1908, 1910, 1912, 1914};
    const AGC_WEIGHTED_LUT *lut = NULL;
    AGC_WEIGHTED_PARAMS p = AGC_WEIGHTED_DEFAULT_PARAMS;
    AGC_HISTOGRAM_P1_P99_PARAMS h = AGC_HISTOGRAM_P1_P99_DEFAULT_PARAMS;
    for (unsigned histogram = 0; histogram < 2; ++histogram) {
        AGC_WEIGHTED_WORKER *w = agc_weighted_worker_start(8, 1);
        assert(w);
        AGC_WEIGHTED_TONE sentinel;
        memset(&sentinel, 0xa5, sizeof(sentinel));
        w->results[0].tone = w->results[1].tone = sentinel;
#define PATH_UPDATE() agc_lut_worker_update_frame(w, input, sizeof(input), \
    histogram ? NULL : &p, histogram ? &h : NULL, &lut, NULL)
        uint64_t deadline = test_now_us() + 2000000;
        do { assert(PATH_UPDATE() == 0); assert(test_now_us() < deadline); }
        while (!has_job(w));
        wait_for_job(w);
        assert(PATH_UPDATE() == 0 && lut && w->active_valid);
        assert(memcmp(&lut->tone, &sentinel, sizeof(sentinel)));
        assert(lut->tone.input_gain_shift > 0);
        agc_weighted_worker_stop(w);
#undef PATH_UPDATE
    }
}
static void test_schedule(AGC_MODE mode)
{
    /* No thread: explicitly control busy/completion/lock states without races. */
    AGC_WEIGHTED_WORKER *w = calloc(1, sizeof(*w) + 2U * sizeof(uint16_t));
    assert(w);
    assert(pthread_mutex_init(&w->lock, NULL) == 0);
    assert(pthread_cond_init(&w->ready, NULL) == 0);
    w->width = w->height = 1;
    AGC_WEIGHTED_PARAMS p = AGC_WEIGHTED_DEFAULT_PARAMS;
    AGC_HISTOGRAM_P1_P99_PARAMS h = AGC_HISTOGRAM_P1_P99_DEFAULT_PARAMS;
    w->previous_mode = mode;
    if (mode == AGC_MODE_WEIGHTED)
        w->previous_params.weighted = p;
    else
        w->previous_params.histogram = h;
    agc_weighted_worker_reset(w);
    uint16_t input = 100;
    uint16_t isp_raw = UINT16_MAX;
    AGC_ISP_PREVIEW preview = {.pixels = &isp_raw};
    const AGC_WEIGHTED_LUT *lut;
#define UPDATE() agc_lut_worker_update_frame(w, &input, sizeof(input), \
    mode == AGC_MODE_WEIGHTED ? &p : NULL, \
    mode == AGC_MODE_WEIGHTED ? NULL : &h, &lut, &preview)
    assert(UPDATE() == 0); /* First submission. */
    assert(w->job_state == AGC_LUT_CALCULATING && !lut && w->job_mode == mode && w->input[0] == 100);
    assert(!preview.ready && isp_raw == UINT16_MAX);
    if (mode == AGC_MODE_WEIGHTED) {
        unsigned pending_generation = w->generation;
        ++p.gain_limit_tenths; /* Inactive while adaptive is enabled. */
        assert(UPDATE() == 0 && !lut && w->generation == pending_generation);
    }
    assert(UPDATE() == 0 && !lut); /* Still computing the first LUT. */

    w->job_state = AGC_LUT_TONE_READY;
    AGC_WEIGHTED_LUT *published = &w->results[1];
    published->tone.input_offset_dn = 90;
    published->tone.nodes[0] = 200;
    input = 200;
    assert(UPDATE() == 0); /* Collect result, then submit again. */
    assert(lut == published && lut->revision == 1);
    assert(w->job_state == AGC_LUT_CALCULATING && w->input[0] == 200);
    assert(preview.ready && isp_raw == (200U - 90U) * 16U);
    assert(lut->tone.input_offset_dn == 90 && lut->tone.nodes[0] == 200);
    /* Writes for the next result must never change the active tone. */
    w->results[0].tone.input_offset_dn = 500;
    w->results[0].tone.nodes[0] = 700;
    input = 300;
    assert(UPDATE() == 0 && lut == published && w->input[0] == 200);
    assert(!preview.ready && isp_raw == (200U - 90U) * 16U);
    assert(lut->tone.input_offset_dn == 90 && lut->tone.nodes[0] == 200);
    pthread_mutex_lock(&w->lock);
    assert(UPDATE() == 0 && lut->revision == 1 && !preview.ready);
    pthread_mutex_unlock(&w->lock);

    agc_weighted_worker_reset(w);
    w->job_state = AGC_LUT_TONE_READY;
    input = 4096;
    assert(UPDATE() == 0); /* Discard the stale result and submit the current frame. */
    assert(lut->revision == 1 && lut == published);
    assert(w->job_state == AGC_LUT_CALCULATING && w->input[0] == 4096); /* Background keeps the original UINT16 sample. */
    assert(preview.ready && isp_raw == (4095U - 90U) * 16U);
    w->job_state = AGC_LUT_ERROR;
    assert(UPDATE() == -1);
    assert(w->job_state == AGC_LUT_IDLE && lut->revision == 1);
    assert(UPDATE() == 0 && w->job_state == AGC_LUT_CALCULATING && lut->revision == 1); /* Recover on the next frame. */
    const unsigned generation = w->generation;
    agc_lut_worker_clear(w);
    assert(!w->active_valid && w->generation != generation);
    w->job_state = AGC_LUT_IDLE;
    assert(UPDATE() == 0 && !lut && w->job_state == AGC_LUT_CALCULATING && w->job_generation == w->generation);
    /* Resetting history never lets the producer overwrite the in-flight plane. */
    uint16_t next = 2777;
    preview.lend_input = 1;
    w->job_state = AGC_LUT_TONE_READY;
    w->input[0] = 1234;
    assert(UPDATE() == 0 && preview.borrowed && !preview.ready && w->job_input.data == &input);
    assert(w->input[0] == 1234);
    agc_lut_worker_clear(w);
    assert(agc_lut_worker_update_frame(w, &next, sizeof(next),
        mode == AGC_MODE_WEIGHTED ? &p : NULL, mode == AGC_MODE_WEIGHTED ? NULL : &h,
        &lut, &preview) == 0 && !preview.borrowed && !lut && w->job_input.data == &input);
    w->job_state = AGC_LUT_TONE_READY;
    assert(agc_lut_worker_update_frame(w, &next, sizeof(next),
        mode == AGC_MODE_WEIGHTED ? &p : NULL, mode == AGC_MODE_WEIGHTED ? NULL : &h,
        &lut, &preview) == 0 && preview.borrowed && !lut && w->job_input.data == &next);
    w->job_state = AGC_LUT_IDLE;
    /* A padded frame must use the packed private copy. */
    assert(agc_lut_worker_update_frame(w, &input, 4,
        mode == AGC_MODE_WEIGHTED ? &p : NULL, mode == AGC_MODE_WEIGHTED ? NULL : &h,
        &lut, &preview) == 0 && !preview.borrowed && w->job_input.data == w->input && w->input[0] == input);
    pthread_cond_destroy(&w->ready);
    pthread_mutex_destroy(&w->lock);
    free(w);
#undef UPDATE
}
static void test_tone_preview(AGC_MODE mode)
{
    /* A usable tone result writes RAWALL input in the job-copy pass. */
    AGC_WEIGHTED_WORKER *w = calloc(1, sizeof(*w) + 4U * sizeof(uint16_t));
    assert(w);
    assert(pthread_mutex_init(&w->lock, NULL) == 0);
    assert(pthread_cond_init(&w->ready, NULL) == 0);
    w->width = 2;
    w->height = 1;
    TEMPORAL_NR *nr = temporal_nr_create(2,1);
    assert(nr);
    AGC_WEIGHTED_PARAMS p = AGC_WEIGHTED_DEFAULT_PARAMS;
    AGC_HISTOGRAM_P1_P99_PARAMS h = AGC_HISTOGRAM_P1_P99_DEFAULT_PARAMS;
    w->previous_mode = mode;
    if (mode == AGC_MODE_WEIGHTED)
        w->previous_params.weighted = p;
    else
        w->previous_params.histogram = h;
    agc_weighted_worker_reset(w);
    uint16_t input[2] = {100, 5000};
    uint16_t rawall[3] = {UINT16_MAX, UINT16_MAX, 0x7654};
    AGC_ISP_PREVIEW preview = {.pixels = rawall, .nr = nr};
    const AGC_WEIGHTED_LUT *lut;
#define UPDATE() agc_lut_worker_update_frame(w, input, sizeof(input), \
    mode == AGC_MODE_WEIGHTED ? &p : NULL, \
    mode == AGC_MODE_WEIGHTED ? NULL : &h, &lut, &preview)
    assert(UPDATE() == 0 && !lut && !preview.ready); /* Without a LUT, only copy the job. */
    assert(w->job_state == AGC_LUT_CALCULATING && w->input[0] == 100 && w->input[1] == 5000);
    assert(rawall[0] == UINT16_MAX && rawall[1] == UINT16_MAX);

    w->job_state = AGC_LUT_TONE_READY;
    AGC_WEIGHTED_LUT *published = &w->results[1];
    published->tone.input_offset_dn = 100;
    published->tone.input_gain_shift = 1;
    input[0] = 200;
    input[1] = 4096;
    assert(UPDATE() == 0 && lut == published && preview.ready);
    assert(w->job_state == AGC_LUT_CALCULATING && w->input[0] == 200 && w->input[1] == 4096);
    assert(rawall[0] == 0x0c80 && rawall[1] == 0xfff0 && rawall[2] == 0x7654);

    /* Busy fallback uses the seed from the copied submission. */
    input[0] = 201;
    rawall[0] = 0;
    assert(UPDATE() == 0 && lut == published && !preview.ready); /* Busy: the caller applies it. */
    assert(w->input[0] == 200 && rawall[0] == 0);
    assert(!agc_pack_preview(input, sizeof(input), 2, 1, &lut->tone, &preview));
    assert(rawall[0] == (100*16 + 4)*2);
    w->job_state = AGC_LUT_IDLE;
    assert(UPDATE() == 0 && preview.ready);
    assert(w->input[0] == 201 && w->input[1] == 4096); /* Both collect unfiltered statistics. */
    assert(rawall[0] == (100*16 + 7)*2);
    w->job_state = AGC_LUT_IDLE;
    preview.lend_input = 1;
    assert(UPDATE() == 0);
    assert(preview.borrowed && !preview.ready && w->job_input.data == input);
    assert(!agc_pack_preview(input, sizeof(input), 2, 1, &lut->tone, &preview));
    assert(rawall[0] == (100*16 + 9)*2);
    assert(input[0] == 201 && input[1] == 4096 && rawall[2] == 0x7654);

    /* Loan the Q3 source without touching the private statistics copy. */
    w->job_state = AGC_LUT_IDLE;
    preview.input_q3 = 1;
    input[0] = 8 * 200 + 3;
    input[1] = 65535;
    assert(UPDATE() == 0 && !lut && preview.borrowed && !preview.ready);
    assert(!nr->valid && w->job_input.data == input && w->job_input.format == AGC_INPUT_Q3);
    assert(w->input[0] == 201 && w->input[1] == 4096);
    /* A mode change cannot reinterpret an outstanding Q3 job. */
    preview.input_q3 = 0;
    uint16_t native[2] = {1777, 1900};
    assert(!agc_lut_worker_update_frame(w, native, sizeof(native),
        mode == AGC_MODE_WEIGHTED ? &p : NULL, mode == AGC_MODE_WEIGHTED ? NULL : &h,
        &lut, &preview) && !lut && !preview.borrowed);
    assert(w->job_input.data == input && w->job_input.format == AGC_INPUT_Q3);
    preview.input_q3 = 1;
    preview.lend_input = 0;
    w->job_state = AGC_LUT_TONE_READY;
    assert(!UPDATE() && !lut && !preview.ready && !preview.borrowed);
    assert(w->job_input.data == w->input && w->job_input.format == AGC_INPUT_Q3);
    assert(!memcmp(input, w->input, sizeof(input)));
    w->job_state = AGC_LUT_TONE_READY;
    published = &w->results[w->active_slot ^ 1U];
    published->tone.input_offset_dn = 100;
    published->tone.input_gain_shift = 2;
    assert(!UPDATE() && lut == published && preview.ready && !preview.borrowed);
    assert(rawall[0] == (100 * 16 + 6) * 4 && rawall[1] == 65520);
    assert(w->input[0] == 200 && w->input[1] == 4095);
    assert(w->job_input.format == AGC_INPUT_BOUNDED_U12);
    assert(!agc_pack_preview(input, sizeof(input), 2, 1, &lut->tone, &preview));
    assert(rawall[0] == (100 * 16 + 6) * 4);
    published->points[200] = 400;
    published->points[201] = 480;
    published->points[4095] = 4095;
    assert(!agc_weighted_apply_lut_q3(input, sizeof(input), rawall, sizeof(rawall),
                                      2, 1, published->points));
    assert(rawall[0] == 430 && rawall[1] == 4095 && rawall[2] == 0x7654);
    w->job_state = AGC_LUT_IDLE;
    preview.input_q3 = 0;
    preview.lend_input = 1;
    input[0] = 200;
    assert(!UPDATE() && !lut && !nr->valid && preview.borrowed);
    pthread_cond_destroy(&w->ready);
    pthread_mutex_destroy(&w->lock);
    temporal_nr_destroy(nr);
    free(w);
#undef UPDATE
}
/* Compare direct Q3, a packed copy and the public UINT16 path on the
 * same odd-width image. Exercise adaptive detail, rounding and saturation. */
static void test_q3_views(void)
{
    enum { W = 161, H = 160, PITCH = W + 3 };
    static uint16_t source[H][PITCH], rounded[W*H];
    static AGC_WEIGHTED_WORKSPACE reference, direct, packed;
    AGC_WEIGHTED_PARAMS p = AGC_WEIGHTED_DEFAULT_PARAMS;
    p.hot_memory_enable = 0;
    const AGC_FRAME_VIEW q3 = {source[0], sizeof(source[0]), W, H, AGC_INPUT_Q3};
    const AGC_FRAME_VIEW u12 = {rounded, 2*W, W, H, AGC_INPUT_BOUNDED_U12};
    memset(source, 0xff, sizeof(source));
    for (unsigned frame = 0; frame < 6; ++frame) {
        for (unsigned i = 0; i < W*H; ++i) {
            unsigned sample = 8*(1700 + (i%W)/8) + ((i+frame)%8);
            if (frame >= 3) sample = (i*193U + frame) & 65535U;
            if (i < 4) sample = (unsigned[]){0, 32755, 32756, 65535}[i];
            source[i/W][i%W] = (uint16_t)sample;
            rounded[i] = sample >= 32760U ? 4095U : (sample+4U)/8U;
        }
        assert(!agc_weighted_build_lut_u12(rounded, 2*W, W, H, &reference, &p));
        weighted_histogram(&direct, &q3);
        weighted_histogram(&packed, &u12);
        assert(!memcmp(direct.histogram, reference.histogram, sizeof(reference.histogram)));
        assert(!memcmp(packed.histogram, reference.histogram, sizeof(reference.histogram)));
        assert(weighted_detail_q8(&q3) == weighted_detail_q8(&u12));
        weighted_lut_from_histogram(&direct, &q3, &p);
        weighted_lut_from_histogram(&packed, &u12, &p);
        assert(!memcmp(direct.lut, reference.lut, sizeof(reference.lut)));
        assert(!memcmp(packed.lut, reference.lut, sizeof(reference.lut)));
        if (!frame) assert(direct.detail_age == 1);
        assert(direct.detail_q8 == reference.detail_q8);
    }
}

static const uint32_t *measure_hot(AGC_WEIGHTED_WORKSPACE *ws, unsigned first,
                                   unsigned last, uint64_t pixels, uint64_t ms)
{
    weighted_measure(ws,first,last,pixels);
    return weighted_hot_memory(ws,first,last,pixels,ms);
}

static void test_hot_memory(void)
{
    static AGC_WEIGHTED_WORKSPACE ws;
    uint32_t *h = ws.histogram;
    const uint32_t *m;
    h[1800] = 450; h[1802] = 450; h[1830] = 75; h[1831] = 25;
    assert(measure_hot(&ws, 1800, 1831, 1000, 0) == h && ws.hot_count == 100);
    h[1800] = h[1802] = 475; h[1830] = 30; h[1831] = 20;
    m = measure_hot(&ws, 1800, 1831, 1000, 500);
    assert(m != h && m[1800] == 450 && m[1802] == 450 && m[1830] == 75 && m[1831] == 25);
    assert(h[1800] == 475 && h[1830] == 30);
    h[1800] = h[1802] = 500; h[1830] = h[1831] = 0;
    m = measure_hot(&ws, 1800, 1802, 1000, 3000);
    assert(m[1830] + m[1831] == 100 && m[1800] == 450);
    m = measure_hot(&ws, 1800, 1802, 1000, 8000);
    assert(m[1830] + m[1831] == 50 && m[1800] == 475);
    assert(weighted_hot_fade(&ws, 4000, 2000) == 3000);
    for (unsigned ms = 3000; ms < 13000; ms += 100) {
        m = measure_hot(&ws, 1800, 1802, 1000, ms);
        assert(m[1800] + m[1802] + m[1830] + m[1831] == 1000);
        assert(m[1830] + m[1831] == (13000-ms)/100);
        assert(weighted_hot_fade(&ws, 4000, 2000) == 2000 + (13000-ms)/5);
    }
    assert(measure_hot(&ws, 1800, 1802, 1000, 13000) == h && !ws.hot_count);
    h[1800] = 499; h[4095] = 1;
    assert(measure_hot(&ws, 1800, 4095, 1000, 14000) == h && !ws.hot_count);
    h[4095] = 0; h[1800] = 300; h[1830] = 200;
    assert(measure_hot(&ws, 1800, 1830, 1000, 15000) == h && !ws.hot_count);
    h[1800] = 400; h[1830] = 100;
    assert(measure_hot(&ws, 1800, 1830, 1000, 16000) == h && ws.hot_count);
    h[1800] = 450; h[1830] = 0; h[1835] = 50;
    m = measure_hot(&ws, 1800, 1835, 1000, 16100);
    assert(m[1830] == 50 && m[1835] == 50);
    h[1800] = 400; h[1835] = 100;
    assert(measure_hot(&ws, 1800, 1835, 1000, 16200) == h);
    assert(ws.hot_reference[1835] == 100 && ws.hot_reference[1830] == 0);
    /* A shorter replacement must not revive stale reference bins. */
    h[1835] = 0; h[1820] = 100;
    assert(measure_hot(&ws, 1800, 1820, 1000, 16300) == h);
    h[1820] = 0; h[1800] = 500;
    memset(ws.effective, 0xff, sizeof(ws.effective));
    m = measure_hot(&ws, 1800, 1802, 1000, 16400);
    assert(m[1820] == 100 && m[1835] == 0);
    for (unsigned i=0; i<4096; ++i)
        if (i!=1800 && i!=1802 && i!=1820) assert(!m[i]);
    memset(h, 0, sizeof(ws.histogram));
    h[1200] = h[1202] = 500;
    assert(measure_hot(&ws, 1200, 1202, 1000, 16500) == h && !ws.hot_count);
}

static void test_brightness(void)
{
    uint32_t h[4096] = {0};
    uint16_t lut[4096];
    WEIGHTED_BRIGHTNESS a = {0};
    h[0]=h[4095]=1;
    h[1590]=h[1610]=49;
    uint16_t published[4096] = {0};
    for(unsigned i=0;i<4096;i++) lut[i]=i;
    weighted_stabilize(&a,h,100,lut,0,published);
    assert(memcmp(lut,published,sizeof(lut))==0);
    assert(a.valid && a.raw_mean==1600 && a.gray_mean==100);
    assert(lut[0]==0 && lut[4095]==4095);

    /* Stable RAW, mapped brightness jumps six gray levels. */
    for(unsigned i=0;i<4096;i++) lut[i]=i+96>4095?4095:i+96;
    weighted_stabilize(&a,h,100,lut,0,published);
    for(unsigned i=0;i<4096;i++) {
        assert(lut[i]==(i+96>4095?4095:i+96));
        assert(published[i]==lut[i]-90);
    }
    double after=(published[1590]+published[1610])/32.;
    assert(after==100.375 && a.gray_mean==after && published[1610]-published[1590]==20);
    printf("PASS: synthetic +6 gray, corrected drift %.4f gray\n",after-100);

    /* The bias must preserve contrast between unsaturated codes. */
    for(unsigned i=0;i<4096;i++) lut[i]=i<1500?0:i>1755?4095:(i-1500)*16;
    weighted_stabilize(&a,h,100,lut,0,lut);
    assert(lut[1610]-lut[1590]==320);
    for(unsigned i=1;i<4096;i++) assert(lut[i]>=lut[i-1] && lut[i]<=4095);
    /* A new scene must pass through immediately, even at the same mean gray. */
    h[1590]=h[1610]=0;
    h[1990]=h[2010]=49;
    for(unsigned i=0;i<4096;i++) lut[i]=i>400?i-400:0;
    weighted_stabilize(&a,h,100,lut,0,lut);
    assert(a.raw_mean==2000 && a.gray_mean==100 && lut[2000]==1600);
    for(unsigned i=0;i<4096;i++) lut[i]=1920;
    weighted_stabilize(&a,h,100,lut,0,lut);
    /* A mapping change alone must not reset a stable RAW scene. */
    assert(a.gray_mean==101.25 && lut[2000]==1920-128);
    /* Flat scenes and the signed eight-gray recentering clamp. */
    for(unsigned i=0;i<4096;i++) lut[i]=2160;
    weighted_stabilize(&a,h,100,lut,0,lut);
    assert(lut[2000]==2160-128);
    /* Exact reset thresholds still track; one DN beyond resets both means. */
    memset(h,0,sizeof(h));
    h[2006]=100;
    a=(WEIGHTED_BRIGHTNESS){1,2000,120};
    for(unsigned i=0;i<4096;i++) lut[i]=1664;
    lut[4095]=4095;
    weighted_stabilize(&a,h,100,lut,0,lut);
    assert(a.raw_mean==2000.375 && a.gray_mean==119);
    assert(lut[2006]==1664+128 && lut[4095]==4095);
    h[2006]=0; h[2007]=100;
    weighted_stabilize(&a,h,100,lut,0,lut);
    assert(a.raw_mean==2007 && a.gray_mean==112 && lut[2007]==1792);
    lut[0]=0;
    for(unsigned i=1;i<4096;i++) lut[i]=2048;
    weighted_stabilize(&a,h,100,lut,0,lut);
    assert(lut[0]==0 && lut[2007]==2048-128);
}

static void test_brightness_deadband(void)
{
    uint32_t h[4096] = {0};
    uint16_t lut[4096] = {0}, out[4096];
    h[1600] = 100;
    WEIGHTED_BRIGHTNESS a = {1, 1599, 100};
    /* Hold through both boundaries, but continue tracking the RAW mean. */
    for (int i=0; i<170; ++i) {
        lut[1600] = 1600 + i%17 - 8;
        weighted_stabilize(&a,h,100,lut,1600,out);
        assert(a.gray_mean==100 && out[1600]==1600);
    }
    assert(a.raw_mean>1599.99);
    for (int sign=-1; sign<=1; sign+=2) {
        a.gray_mean=100;
        lut[1600]=1600+sign*20; /* 1.25 Gray, half the normal tracking rate */
        weighted_brightness_bias(&a,h,100,lut,1600);
        assert(a.gray_mean==100+sign*1.25/32);
        a.gray_mean=100;
        lut[1600]=1600+sign*32;
        weighted_brightness_bias(&a,h,100,lut,1600);
        assert(a.gray_mean==100+sign*0.125);
        for (int i=0; i<300; ++i) {
            double prev=a.gray_mean;
            weighted_brightness_bias(&a,h,100,lut,1600);
            assert(sign*(a.gray_mean-prev)>=0 && sign*(a.gray_mean-100)<=2);
        }
        assert(fabs(a.gray_mean-(100+sign*1.5))<0.01);
    }
    puts("PASS: brightness deadband, symmetric ramp and sustained change");
}

static void test_brightness_worker(void)
{
    uint16_t frame[32];
    for(unsigned i=0;i<32;i++) frame[i]=1800+i;
    AGC_WEIGHTED_PARAMS p=AGC_WEIGHTED_DEFAULT_PARAMS;
    p.hot_memory_enable=0;
    p.adaptive_gain_enable=0;
    AGC_WEIGHTED_WORKER *w=agc_weighted_worker_start(32,1);
    assert(w);
    const AGC_WEIGHTED_LUT *lut=NULL;
    for(unsigned j=0;j<3;j++) {
        if(j==1) for(unsigned i=0;i<8;i++) frame[i]+=8;
        if(j==2) agc_weighted_worker_reset(w);
        uint64_t deadline=test_now_us()+2000000;
        do {
            assert(!agc_lut_worker_update_frame(w,frame,sizeof(frame),&p,NULL,&lut,NULL));
            assert(test_now_us()<deadline);
        } while(!has_job(w));
        wait_for_job(w);
        pthread_mutex_lock(&w->lock);
        assert(w->job_state==AGC_LUT_TONE_READY);
        const AGC_WEIGHTED_LUT *result=&w->results[w->active_slot^1U];
        int changed=memcmp(result->points,w->workspace.lut,sizeof(result->points))!=0;
        assert(changed==(j==1));
        AGC_WEIGHTED_TONE fit=weighted_build_tone(&w->workspace,result->points,32);
        assert(!memcmp(fit.nodes,result->tone.nodes,sizeof(fit.nodes)));
        pthread_mutex_unlock(&w->lock);
    }
    agc_weighted_worker_stop(w);
}

static void test_scene_transition(void)
{
    static AGC_WEIGHTED_WORKSPACE ws;
    AGC_WEIGHTED_PARAMS p=AGC_WEIGHTED_DEFAULT_PARAMS;
    WEIGHTED_BRIGHTNESS anchor={0};
    uint16_t frame[64], baseline[64];
    /* Translating the same ramp by 300 DN must not drag the old CDF
     * into the first result for the new scene. Exercise both directions. */
    for(unsigned j=0;j<3;j++) {
        unsigned first=j==1 ? 2100 : 1800;
        for(unsigned i=0;i<64;i++) frame[i]=first+i;
        assert(!agc_weighted_build_lut_u12(frame,sizeof(frame),64,1,&ws,&p));
        weighted_stabilize(&anchor,ws.histogram,64,ws.lut,ws.stats.first,ws.lut);
        if(!j) memcpy(baseline,ws.lut+first,sizeof(baseline));
        else assert(!memcmp(baseline,ws.lut+first,sizeof(baseline)));
    }
}

static void test_weighted_cdf(void)
{
    AGC_WEIGHTED_PARAMS p = AGC_WEIGHTED_DEFAULT_PARAMS;
    uint32_t hist[] = {10, 60, 15, 15}, scratch[4];
    uint16_t lut[AGC_WEIGHTED_BINS];
    p.clip_tenths = 12; /* redistribution yields 20,30,25,25 */
    weighted_build_lut(lut, scratch, &p, hist, 100, 0, 3, 4);
    assert(lut[0] == 0 && lut[1] == 1321 && lut[2] == 2774 && lut[3] == 4095);
    p.clip_tenths = 0;
    weighted_build_lut(lut, scratch, &p, hist, 100, 0, 3, 4);
    assert(lut[0] == 0 && lut[1] == 1638 && lut[2] == 3393 && lut[3] == 4095);
}

static void test_temporal_presets(void)
{
    /* int13 scalar reference in Q4. Include both sides of each threshold,
     * camera motion, both signs, a padded row and a non-vector tail. */
    const unsigned current[] = {256,194,131,69};
    const unsigned delta[] = {0,2,8,16,22,24,26,48,56,86,88,90,320};
    enum { W = 13, H = 2, P = 16 };
    TEMPORAL_NR *nr = temporal_nr_create(W, H);
    assert(nr);
    uint16_t raw[H][P], out[H*W], before[H][P];
    AGC_ISP_PREVIEW preview = {.pixels=out, .nr=nr, .input_q3=1};
    for (int level = 3; level >= 0; --level) {
        temporal_nr_set_level(nr, level);
        assert(!nr->valid);
        for (unsigned y=0;y<H;++y)
            for (unsigned x=0;x<P;++x)
                raw[y][x] = x<W ? 8000 : 0xdead;
        assert(!agc_pack_preview(raw[0],sizeof(raw[0]),W,H,NULL,&preview));
        for (unsigned i=0;i<W*H;++i) assert(out[i]==16000);
        for (unsigned x=0;x<W;++x) {
            raw[0][x]+=delta[x]/2;
            raw[1][x]-=delta[x]/2;
        }
        memcpy(before,raw,sizeof raw);
        temporal_nr_set_level(nr, level); /* Same level must retain history. */
        assert(!agc_pack_preview(raw[0],sizeof(raw[0]),W,H,NULL,&preview));
        for (unsigned x=0;x<W;++x) {
            unsigned d=delta[x], r=d<=24 ? 0 : d>=88 ? 64 : d-24;
            unsigned k=current[level]+((256-current[level])*r)/64;
            unsigned step=(d*k+128)/256;
            assert(out[x]==16000+step && out[W+x]==16000-step);
        }
        assert(nr->valid == (level != 0) && !memcmp(before,raw,sizeof raw));
    }
    temporal_nr_set_level(nr,TEMPORAL_NR_HIGH);
    assert(!agc_pack_preview(raw[0],sizeof(raw[0]),W,H,NULL,&preview));
    assert(out[3]==16016);
    temporal_nr_set_level(nr,TEMPORAL_NR_OFF);
    raw[0][3]=8000;
    assert(!agc_pack_preview(raw[0],sizeof(raw[0]),W,H,NULL,&preview) && out[3]==16000);
    temporal_nr_set_level(nr,TEMPORAL_NR_MEDIUM);
    assert(!agc_pack_preview(raw[0],sizeof(raw[0]),W,H,NULL,&preview) && out[3]==16000);
    raw[0][3]=1001;
    preview.input_q3=0;
    assert(!agc_pack_preview(raw[0],sizeof(raw[0]),W,H,NULL,&preview) && out[3]==16016);
    temporal_nr_destroy(nr);
    puts("PASS: Temporal_NR Off/Low/Medium/High, Q3/RAW12, AGC Off, reseeding and motion thresholds");
}

static void test_display_nr(void)
{
    enum { W = 19, H = 3, PITCH = 23 };
    TEMPORAL_NR *nr = temporal_nr_create(W,H);
    assert(nr);
    uint16_t job[W*H];
    AGC_WEIGHTED_TONE tone = {0};
    uint16_t input[H][PITCH], original[H][PITCH], out[H*W+1], ref[H*W] = {0};
    out[W*H] = 0xdead;
    for (unsigned frame = 0; frame < 160; ++frame) {
        if (frame == 37 || frame == 94) temporal_nr_reset(nr);
        tone.input_offset_dn = frame%2 ? 1998 : 0;
        tone.input_gain_shift = frame%12;
        memset(input, 0xff, sizeof(input));
        for (unsigned i = 0; i < W*H; ++i)
            input[i/W][i%W] = i == 0 ? UINT16_MAX : i == 1 ? 0 :
                2000 + (frame*(i%9+1) + i)%13;
        memcpy(original, input, sizeof(input));
        AGC_ISP_PREVIEW preview = {.pixels=out, .nr=nr};
        assert(!preview_pack_with_stats(input[0], sizeof(input[0]), W, H, &tone, &preview, job));
        assert(!memcmp(input, original, sizeof(input)) && out[W*H] == 0xdead);
        for (unsigned i = 0; i < W*H; ++i) {
            int raw = input[i/W][i%W];
            int q = (raw > 4095 ? 4095 : raw)*16;
            int delta = q - ref[i];
            int d = abs(delta);
            int ramp = d <= 24 ? 0 : d >= 88 ? 64 : d-24;
            int weight = 69 + 187*ramp/64;
            int step = (d*weight+128)/256;
            ref[i] = (!frame || frame==37 || frame==94) ? q :
                ref[i] + (delta < 0 ? -step : step);
            assert(nr->history[i] == ref[i]);
            assert(job[i] == raw);
            int v = ref[i] - 16*tone.input_offset_dn;
            unsigned packed = v > 0 ? (unsigned)v << tone.input_gain_shift : 0;
            assert(out[i] == (packed > 65520 ? 65520 : packed));
        }
    }
    temporal_nr_destroy(nr);
    puts("PASS: 160 frames of display NR and independent Weighted stats, motion, reset, offsets and padded RAW");
}

static void test_live_adaptive_endpoints(void)
{
    static AGC_WEIGHTED_WORKSPACE live, held;
    uint16_t frame[10000];
    AGC_WEIGHTED_PARAMS p=AGC_WEIGHTED_DEFAULT_PARAMS;
    p.adaptive_gain_enable=1;
    unsigned initial_high=0;
    for(unsigned j=0;j<80;j++) {
        for(unsigned i=0;i<10000;i++)
            frame[i]=(j>=10 && j<16 && i>=9700) ? 1880 : 1800+i%30;
        p.hot_memory_enable=0;
        assert(!agc_weighted_build_lut_u12(frame,200,100,100,&live,&p));
        p.hot_memory_enable=1;
        assert(!agc_weighted_build_lut_u12(frame,200,100,100,&held,&p));
        if(j==9) initial_high=live.upper_dn[1];
        if(j==15) assert(live.upper_dn[1]>initial_high);
        if(j>=16) {
            assert(held.hot_remaining_ms && held.hot_reference[1880]==300);
            assert(!held.histogram[1880]);
        }
        assert(held.lower_dn==live.lower_dn);
        assert(held.upper_dn[0]==live.upper_dn[0]);
        assert(held.upper_dn[1]==live.upper_dn[1]);
        assert(held.tone_slope_limit_q8==live.tone_slope_limit_q8);
    }
    assert(held.upper_dn[1]==initial_high);
}

static void test_warm_curve(void)
{
    static AGC_WEIGHTED_WORKSPACE ws;
    ws.warm_q8[0] = 100*256;
    ws.warm_q8[1] = 104*256;
    ws.warm_q8[2] = 112*256;
    ws.upper_dn[0] = 116;
    ws.upper_dn[1] = 124;
    assert(weighted_boost_gain(&ws,100)==0);
    assert(weighted_boost_gain(&ws,101)==8);
    assert(weighted_boost_gain(&ws,105)==72);
    assert(weighted_boost_gain(&ws,113)==192);
    assert(weighted_boost_gain(&ws,117)==185);
    assert(weighted_boost_gain(&ws,125)==84);
    assert(weighted_boost_gain(&ws,133)==0);
    for(unsigned i=101;i<133;i++) {
        unsigned a=weighted_boost_gain(&ws,i), b=weighted_boost_gain(&ws,i+1);
        assert(a<=192 && (i<113 ? a<=b : a>=b));
    }
    ws.warm_q8[1]=ws.warm_q8[2]=ws.warm_q8[0];
    ws.upper_dn[0]=100;
    assert(weighted_boost_gain(&ws,100)==0 && weighted_boost_gain(&ws,101)<=192);
    puts("PASS: fractional warm gain, highlight roll-off and coincident percentiles");
}

int main(void)
{
    test_warm_curve();
    test_temporal_presets();
    test_display_nr();
    test_brightness();
    test_brightness_deadband();
    test_brightness_worker();
    test_scene_transition();
    test_hot_memory();
    test_live_adaptive_endpoints();
    test_weighted_cdf();
    test_schedule(AGC_MODE_WEIGHTED);
    test_schedule(AGC_MODE_HISTOGRAM_P1_P99);
    test_tone_preview(AGC_MODE_WEIGHTED);
    test_tone_preview(AGC_MODE_HISTOGRAM_P1_P99);
    test_tone_results();
    test_q3_views();
    return 0;
}
''', encoding="utf-8")
        executable = tmp / ("worker.exe" if os.name == "nt" else "worker")
        subprocess.run([compiler, "-std=gnu11", "-D__LINUX", "-O2", "-pthread",
                        "-Wall", "-Wextra", "-Werror", str(unit),
                        str(ROOT / "Control/Menu/menu_input.c"),
                        str(ROOT / "Enhancement/Noise/nr_worker.c"),
                        str(ROOT / "Enhancement/Noise/Temporal_NR/temporal_nr.c"),
                        str(ROOT / "Enhancement/AGC/agc_histogram_p1_p99.c"),
                        str(ROOT / "Enhancement/AGC/agc_mode.c"), "-lm", "-o", str(executable)],
                       env=env, check=True)

        subprocess.run([str(executable)], env=env, check=True, timeout=15)
        print("PASS: idle submission, busy/locked fallback, stale/error rejection and packed ISP preview")
        print("PASS: Tone preview writes RAWALL input in the job-copy pass; busy frames leave it to the caller")
        print("PASS: both AGCs publish ISP curves with their first completed LUT")
        print("PASS: borrowed planes survive reset, busy frames and stale results; padded input is copied")


if __name__ == "__main__":
    main()
