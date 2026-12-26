/**
	@brief Thermal camera pipeline profile.

	@file pipeline_profile.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include <string.h>
#include <time.h>
#include <stdio.h>
#include <pthread.h>
#include "pipeline_profile.h"

typedef struct {
    UINT64 us[RAW_PROFILE_SAMPLES][RAW_PROFILE_STAGES];
    unsigned count, next;
} RAW_PROFILE;
static RAW_PROFILE g_raw_profile;
static pthread_mutex_t g_raw_profile_lock = PTHREAD_MUTEX_INITIALIZER;

UINT64 raw_profile_us(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts)) return 0;
    return (UINT64)ts.tv_sec * 1000000U + ts.tv_nsec / 1000U;
}

void raw_profile_record(const UINT64 *times)
{
    if (!times[0]) return;
    for (unsigned i = 0; i < RAW_PROFILE_STAGES; ++i)
        if (times[i+1] < times[i]) return;
    if (pthread_mutex_trylock(&g_raw_profile_lock) != 0) return;
    RAW_PROFILE *p = &g_raw_profile;
    for (unsigned i = 0; i < RAW_PROFILE_STAGES; ++i)
        p->us[p->next][i] = times[i+1] - times[i];
    p->next = (p->next + 1U) % RAW_PROFILE_SAMPLES;
    if (p->count < RAW_PROFILE_SAMPLES) ++p->count;
    pthread_mutex_unlock(&g_raw_profile_lock);
}

void raw_profile_print(void)
{
    pthread_mutex_lock(&g_raw_profile_lock);
    RAW_PROFILE p = g_raw_profile;
    pthread_mutex_unlock(&g_raw_profile_lock);
    if (!p.count) return;
    static const char *const labels[] = {"pull", "correct", "display", "export", "drain", "submit"};
    printf("RAW %u samples, mean/peak us:", p.count);
    for (unsigned i = 0; i < RAW_PROFILE_STAGES; ++i) {
        UINT64 sum = 0, peak = 0;
        for (unsigned j = 0; j < p.count; ++j) {
            UINT64 dt = p.us[j][i];
            sum += dt;
            if (dt > peak) peak = dt;
        }
        printf(" %s=%llu/%llu", labels[i], (unsigned long long)(sum/p.count),
            (unsigned long long)peak);
    }
    printf("\n");
}

void raw_profile_reset(void)
{
    pthread_mutex_lock(&g_raw_profile_lock);
    memset(&g_raw_profile, 0, sizeof(g_raw_profile));
    pthread_mutex_unlock(&g_raw_profile_lock);
}
