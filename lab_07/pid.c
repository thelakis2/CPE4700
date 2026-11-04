#include <math.h>

#include "pid.h"

#define DERIVATIVE_FILTER_TAU 0.020

void pid_reset(pid_state *state)
{
    *state = (pid_state){0};
}

double pid_step(
    pid_state *state,
    double error,
    double dt,
    double kp,
    double ki,
    double kd,
    double limit,
    double *raw
)
{
    double slope = 0.0;

    if (state->valid) {
        slope = remainder(error - state->previous_error, 360.0) / dt;
    }

    double alpha = dt / (DERIVATIVE_FILTER_TAU + dt);

    state->derivative += alpha * (slope - state->derivative);
    state->previous_error = error;
    state->valid = true;

    double proportional = kp * error;
    double derivative = kd * state->derivative;
    double increment = ki * error * dt;

    double candidate_integral = fmax(
        -limit,
        fmin(limit, state->integral + increment)
    );

    double proposed_output =
        proportional + candidate_integral + derivative;

    /* Integrate when within limits or reducing saturation. */
    bool within_limits = fabs(proposed_output) <= limit;

    bool reducing_high_saturation =
        proposed_output > limit && increment < 0.0;

    bool reducing_low_saturation =
        proposed_output < -limit && increment > 0.0;

    if (within_limits ||
        reducing_high_saturation ||
        reducing_low_saturation) {
        state->integral = candidate_integral;
    }

    if (ki == 0.0) {
        state->integral = 0.0;
    }

    *raw = proportional + state->integral + derivative;

    return fmax(-limit, fmin(limit, *raw));
}