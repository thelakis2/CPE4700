#include "encoder.h"
#include "vehicle_speed.h"

#define ENCODER0_SIGN (-1.0)
#define ENCODER1_SIGN (1.0)
#define SPEED_TAU 0.05

static double filtered;

__attribute__((weak)) void speed_control_vehicle_reset(void)
{
    filtered = 0.0;
}

__attribute__((weak)) double speed_control_vehicle(double dt)
{
    double raw = 0.5 * (ENCODER0_SIGN * encoder_get_speed(0) +
                        ENCODER1_SIGN * encoder_get_speed(1));
    if (dt <= 0.0)
        return filtered;
    filtered += dt / (SPEED_TAU + dt) * (raw - filtered);
    return filtered;
}
