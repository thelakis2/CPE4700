#include <stdlib.h>
#include <sched.h>
#include <signal.h>
#include <sys/mman.h>
#include <stdio.h>
#include <time.h>

#include "balance_loop.h"
#include "encoder.h"
#include "imu.h"
#include "pwm.h"
#include "vehicle_speed.h"
#include "robot_core.h"
#include "target_gen.h"

atomic_bool running = true;

static void on_signal(int sig)
{
    (void)sig;
    atomic_store(&running, false);
}

int robot_init(void)
{
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (imu_init()) {
        fprintf(stderr, "IMU init failed\n");
        return -1;
    }
    if (encoder_init()) {
        fprintf(stderr, "Encoder init failed\n");
        return -1;
    }
    if (pwm_init()) {
        fprintf(stderr, "PWM init failed\n");
        return -1;
    }
    balance_loop_init();
    {
        double kp, ki, kd;
        balance_loop_get_gains(&kp, &ki, &kd);
        const char *e;
        if ((e = getenv("BAL_KP")) != NULL) kp = atof(e);
        if ((e = getenv("BAL_KI")) != NULL) ki = atof(e);
        if ((e = getenv("BAL_KD")) != NULL) kd = atof(e);
        balance_loop_set_gains(kp, ki, kd);
        printf("Gains in use: Kp %.4f  Ki %.4f  Kd %.4f\n", kp, ki, kd);
    }
    speed_control_vehicle_reset();
    target_gen_init();
    balance_loop_enable(true);
    return 0;
}

static void add_ns(struct timespec *ts, long ns)
{
    ts->tv_nsec += ns;
    while (ts->tv_nsec >= 1000000000L) {
        ts->tv_nsec -= 1000000000L;
        ts->tv_sec++;
    }
}

void robot_loop(void (*per_tick)(void *ctx), void *ctx)
{
    struct timespec next;
    unsigned int count = 0;

    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1)
        perror("mlockall failed");
    struct sched_param param = { .sched_priority = LOOP_PRIORITY };
    if (sched_setscheduler(0, SCHED_FIFO, &param) == -1)
        perror("sched_setscheduler failed");

    clock_gettime(CLOCK_MONOTONIC, &next);
    while (atomic_load(&running)) {
        target_gen_step();
        balance_loop_step(count++);
        balance_status_t st;
        balance_loop_get_status(&st);
        target_gen_note_fallen(st.fallen);
        if (per_tick != NULL)
            per_tick(ctx);
        add_ns(&next, LOOP_PERIOD_NS);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    }
}

void robot_shutdown(void)
{
    atomic_store(&running, false);
    pwm_set_duty(0, 0.0f);
    pwm_set_duty(1, 0.0f);
    encoder_cleanup();
    balance_loop_cleanup();
    imu_cleanup();
    pwm_cleanup();
    munlockall();
}