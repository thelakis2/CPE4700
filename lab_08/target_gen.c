#include <math.h>
#include <pthread.h>
#include <time.h>

#include "balance_loop.h"
#include "vehicle_speed.h"
#include "target_gen.h"

#define RAMP_RATE 50.0
#define STEER_DUTY 0.08
#define THETA0 0.19
#define KV 0.07
#define MAX_LEAN 3.0
#define KV_TI 3.0
#define TARGET_SLEW 5.0
#define LEAN_FWD_SIGN (-1.0)
#define FALLEN_STEPS 200

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static robot_state_t goal;
static double ramp_speed;
static double speed_integ;
static double pitch_target;
static double measured_speed;
static int fallen_count;
static struct timespec prev;

void target_gen_init(void)
{
    goal.target_speed = 0.0;
    goal.target_turn = 0.0;
    ramp_speed = 0.0;
    speed_integ = 0.0;
    pitch_target = THETA0;
    measured_speed = 0.0;
    fallen_count = 0;
    clock_gettime(CLOCK_MONOTONIC, &prev);
}

void target_gen_set(const robot_state_t *state)
{
    pthread_mutex_lock(&lock);
    goal = *state;
    pthread_mutex_unlock(&lock);
}

void target_gen_get(robot_state_t *state)
{
    pthread_mutex_lock(&lock);
    *state = goal;
    pthread_mutex_unlock(&lock);
}

double target_gen_measured_speed(void)
{
    return measured_speed;
}

void target_gen_note_fallen(int fallen)
{
    fallen_count = fallen ? fallen_count + 1 : 0;
    if (fallen_count > FALLEN_STEPS) {
        ramp_speed = 0.0;
        speed_integ = 0.0;
        pitch_target = THETA0;
    }
}

void target_gen_step(void)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    double dt = (now.tv_sec - prev.tv_sec) + (now.tv_nsec - prev.tv_nsec) * 1e-9;
    prev = now;

    robot_state_t want;
    target_gen_get(&want);

    double speed_cmd = want.target_speed * SPEED_SCALE;
    double u_steer = -(want.target_turn / TURN_CMD) * STEER_DUTY;

    double ramp = RAMP_RATE * dt;
    if (ramp_speed < speed_cmd - ramp)
        ramp_speed += ramp;
    else if (ramp_speed > speed_cmd + ramp)
        ramp_speed -= ramp;
    else
        ramp_speed = speed_cmd;

    measured_speed = speed_control_vehicle(dt);

    double v_err = ramp_speed - measured_speed;
    speed_integ += v_err * dt / KV_TI;
    double lim = MAX_LEAN / KV;
    if (speed_integ > lim)
        speed_integ = lim;
    else if (speed_integ < -lim)
        speed_integ = -lim;

    double lean = KV * (v_err + speed_integ);
    if (lean > MAX_LEAN)
        lean = MAX_LEAN;
    else if (lean < -MAX_LEAN)
        lean = -MAX_LEAN;
    double tgt = THETA0 + LEAN_FWD_SIGN * lean;

    double slew = TARGET_SLEW * dt;
    if (pitch_target < tgt - slew)
        pitch_target += slew;
    else if (pitch_target > tgt + slew)
        pitch_target -= slew;
    else
        pitch_target = tgt;

    balance_loop_set_command(pitch_target, u_steer, ramp_speed, measured_speed);
}
