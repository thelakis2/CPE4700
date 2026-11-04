#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "config.h"
#include "encoders.h"
#include "imu.h"
#include "motors.h"
#include "pid.h"

#define MAX_ROWS 30000

typedef struct {
    double time_ms;
    double target_speed;
    double measured_speed;
    double pitch;
    double target_pitch;
    double error;
    double pid_output;
    double left_pwm;
    double right_pwm;

    int armed;
} sample;

static sample samples[MAX_ROWS];
static size_t sample_count;

static volatile sig_atomic_t quitting;

static void signal_exit(int number)
{
    (void)number;
    quitting = 1;
}

static long long now_ns(void)
{
    struct timespec time;

    if (clock_gettime(CLOCK_MONOTONIC, &time)) {
        return -1;
    }

    return (long long)time.tv_sec * 1000000000LL + time.tv_nsec;
}

static double bound(double value, double limit)
{
    return fmax(-limit, fmin(limit, value));
}

static int stop_motors(void)
{
    int first_result = motor_write(0, 0.0);
    int second_result = motor_write(1, 0.0);

    return first_result || second_result;
}

static int write_log(FILE *log)
{
    const char *header =
        "time_ms,target_speed,measured_speed,"
        "pitch_deg,pitch_target_deg,error_deg,"
        "pid_output,left_pwm,right_pwm,armed\n";

    if (fputs(header, log) == EOF) {
        return -1;
    }

    for (size_t i = 0; i < sample_count; ++i) {
        const sample *row = &samples[i];

        int written = fprintf(
            log,
            "%.3f,%.6f,%.6f,%.6f,%.6f,"
            "%.6f,%.6f,%.6f,%.6f,%d\n",
            row->time_ms,
            row->target_speed,
            row->measured_speed,
            row->pitch,
            row->target_pitch,
            row->error,
            row->pid_output,
            row->left_pwm,
            row->right_pwm,
            row->armed
        );

        if (written < 0) {
            return -1;
        }
    }

    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 4 ||
        (strcmp(argv[3], "--observe") &&
         strcmp(argv[3], "--control"))) {
        fprintf(
            stderr,
            "Usage: %s /dev/input/eventX new.csv "
            "--observe|--control\n",
            argv[0]
        );

        return 1;
    }

    bool control_mode = strcmp(argv[3], "--control") == 0;

    bool armed = false;
    bool calibrated = false;

    bool up = false;
    bool down = false;
    bool left = false;
    bool right = false;
    bool stop_held = false;

    bool imu_ready = false;
    bool motors_ready = false;
    bool encoders_ready = false;

    double upright_pitch = 0.0;
    double pitch_target = 0.0;
    double measured_speed = 0.0;

    double kp = PID_KP;
    double ki = PID_KI;
    double kd = PID_KD;

    int result = 1;
    int input_fd = -1;

    FILE *log = NULL;

    pid_state pid = {0};

    /* Optional gain overrides for P, PD, and PID testing. */
    const char *gain_names[3] = {
        "LAB07_KP",
        "LAB07_KI",
        "LAB07_KD"
    };

    double *gain_values[3] = {
        &kp,
        &ki,
        &kd
    };

    for (int i = 0; i < 3; ++i) {
        const char *value = getenv(gain_names[i]);

        if (value) {
            char *end;

            *gain_values[i] = strtod(value, &end);

            if (end == value ||
                *end != '\0' ||
                !isfinite(*gain_values[i]) ||
                *gain_values[i] < 0.0) {
                fprintf(stderr, "Invalid %s\n", gain_names[i]);
                return 1;
            }
        }
    }

    struct sigaction action = {0};

    action.sa_handler = signal_exit;
    sigemptyset(&action.sa_mask);

    if (sigaction(SIGINT, &action, NULL) ||
        sigaction(SIGTERM, &action, NULL)) {
        return 1;
    }

    input_fd = open(
        argv[1],
        O_RDONLY | O_NONBLOCK | O_CLOEXEC
    );

    if (input_fd < 0) {
        perror("Gamepad");
        goto cleanup;
    }

    log = fopen(argv[2], "wx");

    if (!log) {
        perror("New CSV filename required");
        goto cleanup;
    }

    if (imu_open_device()) {
        fprintf(stderr, "IMU initialization failed\n");
        goto cleanup;
    }

    imu_ready = true;

    if (encoders_init()) {
        fprintf(stderr, "Encoder initialization failed\n");
        goto cleanup;
    }

    encoders_ready = true;

    /* Observe mode never initializes or writes PWM. */
    if (control_mode) {
        if (motors_init()) {
            fprintf(stderr, "Motor initialization failed\n");
            goto cleanup;
        }

        motors_ready = true;
    }

    printf(
        "Mode: %s\n"
        "Gains: Kp=%.6g Ki=%.6g Kd=%.6g\n"
        "Hardware configuration is UNVERIFIED.\n",
        control_mode ? "CONTROL (disarmed)" : "OBSERVE",
        kp,
        ki,
        kd
    );

    puts(
        "X=capture upright; A=arm after verification; "
        "B=disarm; START=exit."
    );

    puts(
        "D-pad=held speed/steering. Releasing the D-pad "
        "requests zero speed, not disabled balance."
    );

    long long start = now_ns();

    if (start < 0) {
        goto cleanup;
    }

    long long previous = start;
    long long deadline = start;
    long long next_log = start + LOG_NS;
    long long speed_time = start;
    long long display_time = start;

    long previous_counts[2] = {
        encoder_count(0),
        encoder_count(1)
    };

    while (!quitting) {
        bool capture_requested = false;
        bool arm_requested = false;
        bool disarm_requested = false;

        struct pollfd input_poll = {
            .fd = input_fd,
            .events = POLLIN
        };

        int poll_result = poll(&input_poll, 1, 0);

        if (poll_result < 0 && errno == EINTR) {
            continue;
        }

        if (poll_result < 0 ||
            (input_poll.revents &
             (POLLERR | POLLHUP | POLLNVAL))) {
            fprintf(stderr, "Gamepad lost\n");
            goto cleanup;
        }

        int event_count;

        for (event_count = 0; event_count < 128; ++event_count) {
            struct input_event event;

            ssize_t bytes = read(
                input_fd,
                &event,
                sizeof(event)
            );

            if (bytes < 0 &&
                (errno == EAGAIN || errno == EWOULDBLOCK)) {
                break;
            }

            if (bytes < 0 && errno == EINTR) {
                if (quitting) {
                    break;
                }

                continue;
            }

            if (bytes != (ssize_t)sizeof(event) ||
                (event.type == EV_SYN &&
                 event.code == SYN_DROPPED)) {
                fprintf(stderr, "Input read/event loss\n");
                goto cleanup;
            }

            if (event.type == EV_KEY) {
                bool held = event.value != 0;

                switch (event.code) {
                case BTN_DPAD_UP:
                    up = held;
                    break;

                case BTN_DPAD_DOWN:
                    down = held;
                    break;

                case BTN_DPAD_LEFT:
                    left = held;
                    break;

                case BTN_DPAD_RIGHT:
                    right = held;
                    break;

                case BTN_X:
                    if (event.value == 1) {
                        capture_requested = true;
                    }
                    break;

                case BTN_A:
                    if (event.value == 1) {
                        arm_requested = true;
                    }
                    break;

                case BTN_B:
                    stop_held = held;

                    if (held) {
                        disarm_requested = true;
                    }
                    break;

                case BTN_START:
                    if (held) {
                        quitting = 1;
                    }
                    break;

                default:
                    break;
                }
            } else if (event.type == EV_ABS) {
                if (event.code == ABS_HAT0Y) {
                    up = event.value < 0;
                    down = event.value > 0;
                }

                if (event.code == ABS_HAT0X) {
                    left = event.value < 0;
                    right = event.value > 0;
                }
            }
        }

        if (event_count == 128) {
            fprintf(stderr, "Input flood\n");
            goto cleanup;
        }

        if (quitting) {
            break;
        }

        if (disarm_requested || stop_held) {
            armed = false;
            pid_reset(&pid);

            if (motors_ready && stop_motors()) {
                goto cleanup;
            }
        }

        double pitch;

        if (imu_pitch(&pitch) ||
            !isfinite(pitch) ||
            !encoders_healthy()) {
            fprintf(stderr, "Sensor failure\n");
            goto cleanup;
        }

        long long now = now_ns();

        if (now < 0 ||
            now <= previous ||
            now - previous > MAX_LOOP_GAP_NS) {
            fprintf(stderr, "Timing fault\n");
            goto cleanup;
        }

        double dt = (now - previous) / 1e9;

        previous = now;

        if (now - speed_time >= SPEED_WINDOW_NS) {
            long counts[2] = {
                encoder_count(0),
                encoder_count(1)
            };

            double duration = (now - speed_time) / 1e9;

            double left_change = ENCODER_LEFT_SIGN *
                (counts[ENCODER_LEFT] -
                 previous_counts[ENCODER_LEFT]);

            double right_change = ENCODER_RIGHT_SIGN *
                (counts[ENCODER_RIGHT] -
                 previous_counts[ENCODER_RIGHT]);

            measured_speed =
                (left_change + right_change) * 0.5 * 60.0 /
                (COUNTS_PER_REV * duration);

            previous_counts[0] = counts[0];
            previous_counts[1] = counts[1];

            speed_time = now;
        }

        if (capture_requested &&
            !armed &&
            !disarm_requested &&
            !stop_held) {
            upright_pitch = pitch;
            pitch_target = pitch;
            calibrated = true;

            printf(
                "Upright reference: %.3f degrees. "
                "Verify this physically.\n",
                upright_pitch
            );
        }

        double relative_pitch = remainder(
            pitch - upright_pitch,
            360.0
        );

        bool neutral_input = !up && !down && !left && !right;

        if (arm_requested &&
            !disarm_requested &&
            !stop_held &&
            control_mode &&
            calibrated &&
            neutral_input &&
            fabs(relative_pitch) < ARM_WINDOW_DEG &&
            fabs(measured_speed) < 5.0) {
            armed = true;
            pitch_target = upright_pitch;

            pid_reset(&pid);

            puts("ARMED");
        }

        if (armed && fabs(relative_pitch) > FALL_LIMIT_DEG) {
            fprintf(stderr, "Fall limit exceeded\n");
            goto cleanup;
        }

        double target_speed = armed
            ? ((int)up - (int)down) * TARGET_RPM
            : 0.0;

        double desired_pitch = upright_pitch + bound(
            SPEED_TO_ANGLE * (target_speed - measured_speed),
            MAX_LEAN_DEG
        );

        if (armed) {
            pitch_target += bound(
                desired_pitch - pitch_target,
                PITCH_RATE_LIMIT * dt
            );
        } else {
            pitch_target = calibrated ? upright_pitch : pitch;
            pid_reset(&pid);
        }

        double error = remainder(pitch_target - pitch, 360.0);

        double raw_output = 0.0;
        double base_command = 0.0;

        double steering = armed
            ? ((int)right - (int)left) * STEER_DUTY
            : 0.0;

        if (armed) {
            base_command = BALANCE_SIGN * pid_step(
                &pid,
                error,
                dt,
                kp,
                ki,
                kd,
                PWM_LIMIT - fabs(steering),
                &raw_output
            );
        }

        double left_pwm = LEFT_SIGN * bound(
            base_command - steering,
            PWM_LIMIT
        );

        double right_pwm = RIGHT_SIGN * bound(
            base_command + steering,
            PWM_LIMIT
        );

        if (quitting) {
            break;
        }

        if (motors_ready) {
            if (motor_write(LEFT_CHANNEL, left_pwm) ||
                motor_write(1 - LEFT_CHANNEL, right_pwm)) {
                fprintf(stderr, "PWM failure\n");
                goto cleanup;
            }
        }

        /* Buffer samples; write the file after stopping the motors. */
        if (now >= next_log) {
            if (now - next_log >= LOG_NS ||
                sample_count >= MAX_ROWS) {
                fprintf(stderr, "Log deadline/buffer fault\n");
                goto cleanup;
            }

            samples[sample_count++] = (sample) {
                .time_ms = (now - start) / 1e6,
                .target_speed = target_speed,
                .measured_speed = measured_speed,
                .pitch = pitch,
                .target_pitch = pitch_target,
                .error = error,
                .pid_output = BALANCE_SIGN * raw_output,
                .left_pwm = left_pwm,
                .right_pwm = right_pwm,
                .armed = armed
            };

            next_log += LOG_NS;
        }

        if (now >= display_time) {
            printf(
                "pitch=%7.2f target=%7.2f speed=%7.2f RPM "
                "counts=%ld,%ld armed=%d\n",
                pitch,
                pitch_target,
                measured_speed,
                encoder_count(0),
                encoder_count(1),
                armed
            );

            display_time = now + 500000000LL;
        }

        deadline += CONTROL_NS;

        long long finish = now_ns();

        if (finish < 0) {
            goto cleanup;
        }

        while (deadline <= finish) {
            deadline += CONTROL_NS;
        }

        struct timespec wake = {
            .tv_sec = deadline / 1000000000LL,
            .tv_nsec = deadline % 1000000000LL
        };

        int sleep_result;

        do {
            sleep_result = clock_nanosleep(
                CLOCK_MONOTONIC,
                TIMER_ABSTIME,
                &wake,
                NULL
            );
        } while (sleep_result == EINTR && !quitting);

        if (sleep_result && sleep_result != EINTR) {
            goto cleanup;
        }
    }

    result = 0;

cleanup:
    if (motors_ready) {
        stop_motors();
        motors_close();
    }

    if (encoders_ready) {
        encoders_close();
    }

    if (imu_ready) {
        imu_close_device();
    }

    if (input_fd >= 0) {
        close(input_fd);
    }

    if (log) {
        if (write_log(log)) {
            result = 1;
        }

        if (fclose(log)) {
            result = 1;
        }
    }

    return result;
}