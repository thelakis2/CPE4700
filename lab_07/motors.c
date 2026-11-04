#define _DEFAULT_SOURCE

#include <fcntl.h>
#include <gpiod.h>
#include <math.h>
#include <stdio.h>
#include <unistd.h>

#include "config.h"
#include "motors.h"

#define PWM_PERIOD_NS 200000L

static const int pwm_chips[2] = {2, 3};
static const unsigned direction_offsets[2] = {106, 113};

static struct gpiod_chip *chip;
static struct gpiod_line *direction[2];

static int ready[2];

static int write_pwm_file(int channel, const char *field, long value)
{
    char path[128];
    char text[40];

    snprintf(
        path,
        sizeof(path),
        "/sys/class/pwm/pwmchip%d/pwm0/%s",
        pwm_chips[channel],
        field
    );

    int fd = open(path, O_WRONLY | O_CLOEXEC);

    if (fd < 0) {
        return -1;
    }

    int length = snprintf(text, sizeof(text), "%ld", value);

    int result =
        write(fd, text, (size_t)length) == length ? 0 : -1;

    close(fd);

    return result;
}

int motor_write(int channel, double duty)
{
    if (channel < 0 || channel > 1 ||
        !ready[channel] || !isfinite(duty)) {
        return -1;
    }

    duty = fmax(-PWM_LIMIT, fmin(PWM_LIMIT, duty));

    /* Remove PWM before setting direction. */
    if (write_pwm_file(channel, "duty_cycle", 0)) {
        return -1;
    }

    if (gpiod_line_set_value(direction[channel], duty >= 0) < 0) {
        return -1;
    }

    long duty_ns = (long)(fabs(duty) * PWM_PERIOD_NS);

    return write_pwm_file(channel, "duty_cycle", duty_ns);
}

int motors_init(void)
{
    chip = gpiod_chip_open_by_name("gpiochip0");

    if (!chip) {
        return -1;
    }

    for (int channel = 0; channel < 2; ++channel) {
        char path[128];

        snprintf(
            path,
            sizeof(path),
            "/sys/class/pwm/pwmchip%d/pwm0",
            pwm_chips[channel]
        );

        if (access(path, F_OK)) {
            snprintf(
                path,
                sizeof(path),
                "/sys/class/pwm/pwmchip%d/export",
                pwm_chips[channel]
            );

            int fd = open(path, O_WRONLY | O_CLOEXEC);

            if (fd < 0) {
                goto fail;
            }

            int exported = write(fd, "0", 1) == 1;

            close(fd);

            if (!exported) {
                goto fail;
            }

            usleep(100000);
        }

        /* Stop output before configuring the channel. */
        if (write_pwm_file(channel, "duty_cycle", 0) ||
            write_pwm_file(channel, "enable", 0) ||
            write_pwm_file(channel, "period", PWM_PERIOD_NS)) {
            goto fail;
        }

        direction[channel] = gpiod_chip_get_line(
            chip,
            direction_offsets[channel]
        );

        if (!direction[channel]) {
            goto fail;
        }

        if (gpiod_line_request_output(
                direction[channel],
                "lab07-direction",
                0
            ) < 0) {
            direction[channel] = NULL;
            goto fail;
        }

        ready[channel] = 1;

        if (write_pwm_file(channel, "enable", 1)) {
            goto fail;
        }
    }

    return 0;

fail:
    motors_close();
    return -1;
}

void motors_close(void)
{
    /* Attempt both outputs even if one write fails. */
    for (int channel = 0; channel < 2; ++channel) {
        write_pwm_file(channel, "duty_cycle", 0);
        write_pwm_file(channel, "enable", 0);

        if (direction[channel]) {
            gpiod_line_release(direction[channel]);
        }

        direction[channel] = NULL;
        ready[channel] = 0;
    }

    if (chip) {
        gpiod_chip_close(chip);
    }

    chip = NULL;
}