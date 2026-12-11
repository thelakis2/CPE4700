#include <time.h>

#include "encoder.h"
#include "vehicle_speed.h"

#define ENCODER0_SIGN (-1.0)
#define ENCODER1_SIGN (1.0)
#define SPEED_TAU 0.05
#define STALE_S 0.05

static double filtered;
static long last_count[2];
static double last_change[2];

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static double live_speed(int id, double now)
{
    long count = encoder_get_count(id);
    if (count != last_count[id]) {
        last_count[id] = count;
        last_change[id] = now;
    }
    if (now - last_change[id] > STALE_S)
        return 0.0;
    return encoder_get_speed(id);
}

__attribute__((weak)) void speed_control_vehicle_reset(void)
{
    double now = now_s();
    filtered = 0.0;
    for (int i = 0; i < 2; i++) {
        last_count[i] = encoder_get_count(i);
        last_change[i] = now;
    }
}

__attribute__((weak)) double speed_control_vehicle(double dt)
{
    double now = now_s();
    double raw = 0.5 * (ENCODER0_SIGN * live_speed(0, now) +
                        ENCODER1_SIGN * live_speed(1, now));
    if (dt <= 0.0)
        return filtered;
    filtered += dt / (SPEED_TAU + dt) * (raw - filtered);
    return filtered;
}