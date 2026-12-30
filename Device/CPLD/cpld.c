#include "cpld.h"
#include "../../Driver/GPIO/gpio_control.h"
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define CPLD_RESET_LINE L_GPIO(3)
#define CPLD_RELEASE_MS 100

enum reset_phase { HELD, PENDING, RELEASED, FAILED, QUIT };
enum reset_mode { AUTO, FORCE_LOW, FORCE_HIGH };
static const char *const names[] = {"AUTO", "LOW", "HIGH"};
static enum reset_mode mode = AUTO;
static _Atomic enum reset_phase phase = HELD;
/* Track the first submission even in manual mode. Switching back to AUTO
 * must use the current DSI session's deadline, not start a new pulse. */
static _Atomic int first_submitted;
static int reset_fd = -1;
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t changed;
static pthread_t worker;
static int running;
static clockid_t timer_clock;
static struct timespec deadline;

/* HELD and PENDING both drive Low. Commit the timer change only after the
 * GPIO write succeeds. The worker and both command interfaces share lock. */
static int apply_locked(enum reset_phase next)
{
    int high = next == RELEASED;
    if (reset_fd < 0) {
        reset_fd = gpio_open_output(CPLD_RESET_LINE, high);
        if (reset_fd < 0) return -1;
    } else if ((phase == FAILED || (phase == RELEASED) != high) &&
               gpio_set_value(reset_fd, high) != 0) {
        return -1;
    }
    if (phase == PENDING || next == PENDING) pthread_cond_signal(&changed);
    phase = next;
    return 0;
}

static const char *set_mode_locked(const char *request)
{
    enum reset_mode selected;
    if (!strcmp(request, "AUTO")) selected = AUTO;
    else if (!strcmp(request, "LOW")) selected = FORCE_LOW;
    else if (!strcmp(request, "HIGH")) selected = FORCE_HIGH;
    else return "INVALID_CPLD_MODE";

    enum reset_phase next = selected == FORCE_HIGH ? RELEASED : HELD;
    if (selected == AUTO && first_submitted) {
        struct timespec now;
        if (clock_gettime(timer_clock, &now)) return "CPLD_TIMER_FAILED";
        int due = now.tv_sec > deadline.tv_sec ||
                  (now.tv_sec == deadline.tv_sec && now.tv_nsec >= deadline.tv_nsec);
        next = due ? RELEASED : PENDING;
    }
    if (apply_locked(next)) return "CPLD_GPIO_FAILED";
    mode = selected;
    return NULL;
}

const char *cpld_control(const char *request, CPLD_STATUS *status)
{
    pthread_mutex_lock(&lock);
    const char *error = request ? set_mode_locked(request) : NULL;
    *status = (CPLD_STATUS){
        names[mode], reset_fd < 0 || phase == FAILED ? "UNKNOWN" :
                     phase == RELEASED ? "HIGH" : "LOW",
        CPLD_RELEASE_MS, phase == PENDING
    };
    pthread_mutex_unlock(&lock);
    return error;
}

/* This thread never takes the output-route lock and owns no frame references. */
static void *release_loop(void *unused)
{
    (void)unused;
    pthread_mutex_lock(&lock);
    while (phase != QUIT) {
        if (phase != PENDING) {
            pthread_cond_wait(&changed, &lock);
            continue;
        }
        const struct timespec due = deadline;
        int ret = pthread_cond_timedwait(&changed, &lock, &due);
        /* Stop and a new first frame may both precede reacquiring the mutex. */
        if (!ret || phase != PENDING || due.tv_sec != deadline.tv_sec ||
            due.tv_nsec != deadline.tv_nsec)
            continue;
        if (ret == ETIMEDOUT && gpio_set_value(reset_fd, 1) == 0) {
            phase = RELEASED;
            printf("CPLD reset L_GPIO(3) high, first DSI frame + %d ms\n", CPLD_RELEASE_MS);
        } else {
            phase = FAILED;
            printf("CPLD reset L_GPIO(3) release failed\n");
        }
    }
    pthread_mutex_unlock(&lock);
    return NULL;
}

int cpld_init(void)
{
    pthread_mutex_lock(&lock);
    int ret = 0;
    if (reset_fd < 0) {
        ret = apply_locked(HELD);
        printf("CPLD reset L_GPIO(3) %s\n", ret ? "unavailable" : "low");
    }
    pthread_mutex_unlock(&lock);
    return ret;
}

int cpld_dsi_start(void)
{
    if (cpld_init() != 0) return -1;
    if (running) return first_submitted || phase == FAILED ? -1 : 0;

    pthread_condattr_t attr;
    if (pthread_condattr_init(&attr)) return -1;
    timer_clock = pthread_condattr_setclock(&attr, CLOCK_MONOTONIC) == 0
                ? CLOCK_MONOTONIC : CLOCK_REALTIME;
    int ret = pthread_cond_init(&changed, &attr);
    pthread_condattr_destroy(&attr);
    if (ret) return -1;
    if (pthread_create(&worker, NULL, release_loop, NULL)) {
        pthread_cond_destroy(&changed);
        return -1;
    }
    running = 1;
    return 0;
}

void cpld_frame_submitted(void)
{
    if (first_submitted) return;
    pthread_mutex_lock(&lock);
    if (clock_gettime(timer_clock, &deadline)) {
        if (mode == AUTO) phase = FAILED;
        printf("CPLD reset timer failed\n");
    } else {
        deadline.tv_nsec += CPLD_RELEASE_MS * 1000000L;
        if (deadline.tv_nsec >= 1000000000L) {
            deadline.tv_nsec -= 1000000000L;
            ++deadline.tv_sec;
        }
        first_submitted = 1;
        if (mode == AUTO) {
            phase = PENDING;
            pthread_cond_signal(&changed);
        }
    }
    pthread_mutex_unlock(&lock);
}

int cpld_reset_failed(void)
{
    return phase == FAILED;
}

int cpld_dsi_stop(void)
{
    pthread_mutex_lock(&lock);
    first_submitted = 0;
    if (mode == AUTO && reset_fd >= 0 && apply_locked(HELD)) {
        phase = FAILED;
        pthread_mutex_unlock(&lock);
        printf("CPLD reset L_GPIO(3) low failed\n");
        return -1;
    }
    pthread_mutex_unlock(&lock);
    return 0;
}

void cpld_deinit(void)
{
    /* Called after both control interfaces and Liveview have stopped. */
    mode = AUTO;
    cpld_dsi_stop();
    if (running) {
        pthread_mutex_lock(&lock);
        phase = QUIT;
        pthread_cond_signal(&changed);
        pthread_mutex_unlock(&lock);
        pthread_join(worker, NULL);
        pthread_cond_destroy(&changed);
        running = 0;
    }
    if (reset_fd >= 0) gpio_close(reset_fd);
    reset_fd = -1;
    phase = HELD;
}
