"""Exercise LUT scheduling and ISP preview for both AGCs."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def main():
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    assert compiler, "gcc is required"
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="lut_worker_") as directory:
        tmp = Path(directory)
        unit = tmp / "worker.c"
        source = (ROOT / "Enhancement/AGC/agc_weighted.c").as_posix()
        unit.write_text('#include <assert.h>\n#include <time.h>\n'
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
    AGC_WEIGHTED_WORKER *w = calloc(1, sizeof(*w) + sizeof(uint16_t));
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
    assert(UPDATE() == 0 && preview.borrowed && !preview.ready && w->job_input == &input);
    assert(w->input[0] == 1234);
    agc_lut_worker_clear(w);
    assert(agc_lut_worker_update_frame(w, &next, sizeof(next),
        mode == AGC_MODE_WEIGHTED ? &p : NULL, mode == AGC_MODE_WEIGHTED ? NULL : &h,
        &lut, &preview) == 0 && !preview.borrowed && !lut && w->job_input == &input);
    w->job_state = AGC_LUT_TONE_READY;
    assert(agc_lut_worker_update_frame(w, &next, sizeof(next),
        mode == AGC_MODE_WEIGHTED ? &p : NULL, mode == AGC_MODE_WEIGHTED ? NULL : &h,
        &lut, &preview) == 0 && preview.borrowed && !lut && w->job_input == &next);
    w->job_state = AGC_LUT_IDLE;
    /* A padded frame must use the packed private copy. */
    assert(agc_lut_worker_update_frame(w, &input, 4,
        mode == AGC_MODE_WEIGHTED ? &p : NULL, mode == AGC_MODE_WEIGHTED ? NULL : &h,
        &lut, &preview) == 0 && !preview.borrowed && w->job_input == w->input && w->input[0] == input);
    pthread_cond_destroy(&w->ready);
    pthread_mutex_destroy(&w->lock);
    free(w);
#undef UPDATE
}
static void test_tone_preview(AGC_MODE mode)
{
    /* A usable tone result writes RAWALL input in the job-copy pass. */
    AGC_WEIGHTED_WORKER *w = calloc(1, sizeof(*w) + 2U * sizeof(uint16_t));
    assert(w);
    assert(pthread_mutex_init(&w->lock, NULL) == 0);
    assert(pthread_cond_init(&w->ready, NULL) == 0);
    w->width = 2;
    w->height = 1;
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
    AGC_ISP_PREVIEW preview = {.pixels = rawall};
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

    input[0] = 300;
    rawall[0] = 0;
    assert(UPDATE() == 0 && lut == published && !preview.ready); /* Busy: the caller applies it. */
    assert(w->input[0] == 200 && rawall[0] == 0);
    pthread_cond_destroy(&w->ready);
    pthread_mutex_destroy(&w->lock);
    free(w);
#undef UPDATE
}
static void test_hot_memory(void)
{
    static AGC_WEIGHTED_WORKSPACE ws;
    uint32_t *h = ws.histogram;
    const uint32_t *m;
    h[1800] = 450; h[1802] = 450; h[1830] = 75; h[1831] = 25;
    assert(weighted_hot_memory(&ws, 1800, 1831, 1000, 0) == h && ws.hot_count == 100);
    ws.temporal_valid = 1;
    h[1800] = h[1802] = 475; h[1830] = 30; h[1831] = 20;
    m = weighted_hot_memory(&ws, 1800, 1831, 1000, 500);
    assert(m != h && m[1800] == 450 && m[1802] == 450 && m[1830] == 75 && m[1831] == 25);
    assert(h[1800] == 475 && h[1830] == 30);
    h[1800] = h[1802] = 500; h[1830] = h[1831] = 0;
    m = weighted_hot_memory(&ws, 1800, 1802, 1000, 3000);
    assert(m[1830] + m[1831] == 100 && m[1800] == 450);
    m = weighted_hot_memory(&ws, 1800, 1802, 1000, 8000);
    assert(m[1830] + m[1831] == 50 && m[1800] == 475);
    assert(weighted_hot_fade(&ws, 4000, 2000) == 3000);
    for (unsigned ms = 3000; ms < 13000; ms += 100) {
        m = weighted_hot_memory(&ws, 1800, 1802, 1000, ms);
        assert(m[1800] + m[1802] + m[1830] + m[1831] == 1000);
        assert(m[1830] + m[1831] == (13000-ms)/100);
        assert(weighted_hot_fade(&ws, 4000, 2000) == 2000 + (13000-ms)/5);
    }
    assert(weighted_hot_memory(&ws, 1800, 1802, 1000, 13000) == h && !ws.hot_count);
    h[1800] = 499; h[4095] = 1;
    assert(weighted_hot_memory(&ws, 1800, 4095, 1000, 14000) == h && !ws.hot_count);
    h[4095] = 0; h[1800] = 300; h[1830] = 200;
    assert(weighted_hot_memory(&ws, 1800, 1830, 1000, 15000) == h && !ws.hot_count);
    h[1800] = 400; h[1830] = 100;
    assert(weighted_hot_memory(&ws, 1800, 1830, 1000, 16000) == h && ws.hot_count);
    h[1800] = 450; h[1830] = 0; h[1835] = 50;
    m = weighted_hot_memory(&ws, 1800, 1835, 1000, 16100);
    assert(m[1830] == 50 && m[1835] == 50);
    h[1800] = 400; h[1835] = 100;
    assert(weighted_hot_memory(&ws, 1800, 1835, 1000, 16200) == h);
    assert(ws.hot_reference[1835] == 100 && ws.hot_reference[1830] == 0);
    memset(h, 0, sizeof(ws.histogram));
    h[1200] = h[1202] = 500;
    assert(weighted_hot_memory(&ws, 1200, 1202, 1000, 16500) == h && !ws.hot_count);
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

int main(void)
{
    test_hot_memory();
    test_weighted_cdf();
    test_schedule(AGC_MODE_WEIGHTED);
    test_schedule(AGC_MODE_HISTOGRAM_P1_P99);
    test_tone_preview(AGC_MODE_WEIGHTED);
    test_tone_preview(AGC_MODE_HISTOGRAM_P1_P99);
    test_tone_results();
    return 0;
}
''', encoding="utf-8")
        executable = tmp / ("worker.exe" if os.name == "nt" else "worker")
        subprocess.run([compiler, "-std=gnu11", "-D__LINUX", "-O2", "-pthread",
                        "-Wall", "-Wextra", "-Werror", str(unit),
                        str(ROOT / "Pipeline/menu_input.c"),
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
