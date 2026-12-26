#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "nr_worker.h"
#include <pthread.h>
#include <stdlib.h>
#include <time.h>
#if defined(__linux__)
#include <unistd.h>
#include <sys/syscall.h>
#if defined(SYS_getcpu) && defined(SYS_gettid) && defined(SYS_sched_getaffinity) && defined(SYS_sched_setaffinity)
#define NR_CPU_AFFINITY 1
#endif
#endif

struct NR_WORKER {
    pthread_t thread;
    pthread_mutex_t lock;
    pthread_cond_t changed;
    int stop;
    NR_ROWS rows;
    const void *frame;
    uint32_t height, split, finished_us;
#ifdef NR_CPU_AFFINITY
    unsigned long allowed, assigned;
    long tid;
#endif
};

static uint32_t nr_time_us(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t)) return 0;
    return (uint32_t)t.tv_sec * 1000000U + (uint32_t)t.tv_nsec / 1000U;
}

#ifdef NR_CPU_AFFINITY
/* NT533 has two cores. Follow the RAW producer if it moves, without changing
 * its scheduling policy or expanding the cpuset inherited by this worker. */
static void nr_select_peer(NR_WORKER *worker)
{
    unsigned cpu;
    if (!worker->allowed || worker->tid <= 0 || syscall(SYS_getcpu, &cpu, NULL, NULL) ||
        cpu >= sizeof(unsigned long) * 8U) return;
    unsigned long mask = worker->allowed & ~(1UL << cpu);
    if (mask && mask != worker->assigned) {
        if (!syscall(SYS_sched_setaffinity, worker->tid, sizeof(mask), &mask))
            worker->assigned = mask;
        else
            worker->allowed = 0; /* Keep normal scheduling if affinity is unavailable. */
    }
}
#endif

static void *nr_thread(void *arg)
{
    NR_WORKER *worker = arg;
    pthread_mutex_lock(&worker->lock);
#ifdef NR_CPU_AFFINITY
    worker->tid = syscall(SYS_gettid);
#endif
    for (;;) {
        while (!worker->rows && !worker->stop)
            pthread_cond_wait(&worker->changed, &worker->lock);
        if (worker->stop) break;
        pthread_mutex_unlock(&worker->lock);
        worker->rows(worker->frame, worker->split, worker->height);
        uint32_t finished = nr_time_us();
        pthread_mutex_lock(&worker->lock);
        worker->finished_us = finished;
        worker->frame = NULL;
        worker->rows = NULL;
        pthread_cond_signal(&worker->changed);
    }
    pthread_mutex_unlock(&worker->lock);
    return NULL;
}

NR_WORKER *nr_worker_start(uint32_t height)
{
    if (height < 160U || height > UINT16_MAX) return NULL;
    NR_WORKER *worker = calloc(1, sizeof(*worker));
    if (!worker) return NULL;
    worker->height = height;
    worker->split = (height / 2U) & ~1U;
#ifdef NR_CPU_AFFINITY
    unsigned long mask = 0;
    if (syscall(SYS_sched_getaffinity, 0, sizeof(mask), &mask) > 0) {
        if (!(mask & (mask - 1UL))) goto fail;
        worker->allowed = mask;
    }
#endif
    if (pthread_mutex_init(&worker->lock, NULL)) goto fail;
    if (pthread_cond_init(&worker->changed, NULL)) goto destroy_lock;
    if (!pthread_create(&worker->thread, NULL, nr_thread, worker)) return worker;
    pthread_cond_destroy(&worker->changed);
destroy_lock:
    pthread_mutex_destroy(&worker->lock);
fail:
    free(worker);
    return NULL;
}

void nr_worker_stop(NR_WORKER *worker)
{
    if (!worker) return;
    pthread_mutex_lock(&worker->lock);
    worker->stop = 1;
    pthread_cond_signal(&worker->changed);
    pthread_mutex_unlock(&worker->lock);
    pthread_join(worker->thread, NULL);
    pthread_cond_destroy(&worker->changed);
    pthread_mutex_destroy(&worker->lock);
    free(worker);
}

uint32_t nr_worker_split(const NR_WORKER *worker, uint32_t height)
{
    return worker && worker->height == height ? worker->split : 0;
}

/* Move a quarter of the way toward equal finish times. Both durations
 * include dispatch so a late wake-up reduces the helper's next share. */
static void nr_balance(NR_WORKER *worker, uint32_t top_us, uint32_t bottom_us)
{
    if (!top_us || !bottom_us || top_us >= 1000000U || bottom_us >= 1000000U) return;
    const uint32_t h = worker->height, s = worker->split;
    const uint64_t top = (uint64_t)s * bottom_us;
    const uint64_t bottom = (uint64_t)(h - s) * top_us;
    int target = (int)(h * top / (top + bottom));
    int next = (int)s + (target - (int)s) / 4;
    /* Round the lower bound up to an even row before aligning the split. */
    const int minimum = ((int)h + 7) / 8 * 2;
    if (next < minimum) next = minimum;
    if (next > (int)h * 3 / 4) next = (int)h * 3 / 4;
    worker->split = (uint32_t)next & ~1U;
}

void nr_worker_run(NR_WORKER *worker, NR_ROWS rows, const void *frame)
{
    pthread_mutex_lock(&worker->lock);
#ifdef NR_CPU_AFFINITY
    nr_select_peer(worker);
#endif
    worker->rows = rows;
    worker->frame = frame;
    const uint32_t start = nr_time_us();
    pthread_cond_signal(&worker->changed);
    pthread_mutex_unlock(&worker->lock);

    rows(frame, 0, worker->split);
    const uint32_t top_us = nr_time_us() - start;
    pthread_mutex_lock(&worker->lock);
    while (worker->rows)
        pthread_cond_wait(&worker->changed, &worker->lock);
    nr_balance(worker, top_us, worker->finished_us - start);
    pthread_mutex_unlock(&worker->lock);
}
