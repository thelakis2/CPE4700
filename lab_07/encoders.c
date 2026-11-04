#define _POSIX_C_SOURCE 200809L

#include <gpiod.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <time.h>

#include "encoders.h"

static struct gpiod_chip *chip;
static struct gpiod_line *phase_a[2];
static struct gpiod_line *phase_b[2];

static pthread_t threads[2];

static bool thread_started[2];
static bool phase_a_requested[2];
static bool phase_b_requested[2];

static atomic_bool active;
static atomic_bool healthy;
static atomic_long counts[2];

static void *encoder_worker(void *arg)
{
    int id = (int)(intptr_t)arg;

    struct timespec timeout = {
        .tv_sec = 0,
        .tv_nsec = 20000000
    };

    while (atomic_load(&active)) {
        int result = gpiod_line_event_wait(phase_a[id], &timeout);

        if (result < 0) {
            atomic_store(&healthy, false);
            break;
        }

        if (result == 0) {
            continue;
        }

        struct gpiod_line_event event;

        if (gpiod_line_event_read(phase_a[id], &event) < 0) {
            atomic_store(&healthy, false);
            break;
        }

        int state_a =
            event.event_type == GPIOD_LINE_EVENT_RISING_EDGE;

        int state_b = gpiod_line_get_value(phase_b[id]);

        if (state_b < 0) {
            atomic_store(&healthy, false);
            break;
        }

        int direction = (state_a == state_b) ? 1 : -1;

        atomic_fetch_add(&counts[id], direction);
    }

    return NULL;
}

int encoders_init(void)
{
    const unsigned pins_a[2] = {124, 52};
    const unsigned pins_b[2] = {53, 51};

    chip = gpiod_chip_open_by_name("gpiochip0");

    if (!chip) {
        return -1;
    }

    atomic_store(&active, true);
    atomic_store(&healthy, true);

    for (int id = 0; id < 2; ++id) {
        atomic_store(&counts[id], 0);

        phase_a[id] = gpiod_chip_get_line(chip, pins_a[id]);
        phase_b[id] = gpiod_chip_get_line(chip, pins_b[id]);

        if (!phase_a[id] || !phase_b[id]) {
            goto fail;
        }

        if (gpiod_line_request_both_edges_events(
                phase_a[id],
                "lab07-encoder"
            ) < 0) {
            goto fail;
        }

        phase_a_requested[id] = true;

        if (gpiod_line_request_input(
                phase_b[id],
                "lab07-phase-b"
            ) < 0) {
            goto fail;
        }

        phase_b_requested[id] = true;

        if (pthread_create(
                &threads[id],
                NULL,
                encoder_worker,
                (void *)(intptr_t)id
            ) != 0) {
            goto fail;
        }

        thread_started[id] = true;
    }

    return 0;

fail:
    encoders_close();
    return -1;
}

long encoder_count(int id)
{
    return atomic_load(&counts[id]);
}

int encoders_healthy(void)
{
    return atomic_load(&healthy);
}

void encoders_close(void)
{
    atomic_store(&active, false);

    for (int id = 0; id < 2; ++id) {
        if (thread_started[id]) {
            pthread_join(threads[id], NULL);
        }

        if (phase_a_requested[id]) {
            gpiod_line_release(phase_a[id]);
        }

        if (phase_b_requested[id]) {
            gpiod_line_release(phase_b[id]);
        }

        thread_started[id] = false;
        phase_a_requested[id] = false;
        phase_b_requested[id] = false;
    }

    if (chip) {
        gpiod_chip_close(chip);
    }

    chip = NULL;
}