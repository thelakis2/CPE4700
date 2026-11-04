#ifndef LAB07_PID_H
#define LAB07_PID_H

#include <stdbool.h>

typedef struct {
    double integral;
    double derivative;
    double previous_error;

    bool valid;
} pid_state;

void pid_reset(pid_state *state);

double pid_step(
    pid_state *state,
    double error,
    double dt,
    double kp,
    double ki,
    double kd,
    double limit,
    double *raw
);

#endif