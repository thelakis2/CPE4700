#define _DEFAULT_SOURCE

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <stdint.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "config.h"
#include "imu.h"

static int fd = -1;

static int write_register(uint8_t reg, uint8_t value)
{
    uint8_t bytes[2] = {reg, value};

    return write(fd, bytes, 2) == 2 ? 0 : -1;
}

static int read_register(uint8_t reg, uint8_t *bytes, unsigned length)
{
    if (write(fd, &reg, 1) != 1) {
        return -1;
    }

    return read(fd, bytes, length) == (ssize_t)length ? 0 : -1;
}

int imu_open_device(void)
{
    uint8_t chip_id;

    fd = open(IMU_DEVICE, O_RDWR | O_CLOEXEC);

    if (fd < 0) {
        return -1;
    }

    if (ioctl(fd, I2C_SLAVE, 0x28) < 0) {
        goto fail;
    }

    if (write_register(0x07, 0x00) ||
        read_register(0x00, &chip_id, 1) ||
        chip_id != 0xA0) {
        goto fail;
    }

    /* Configuration mode */
    if (write_register(0x3D, 0x00)) {
        goto fail;
    }

    usleep(30000);

    /* Normal power; angles in degrees */
    if (write_register(0x3E, 0x00) ||
        write_register(0x3B, 0x00)) {
        goto fail;
    }

    usleep(10000);

    /* NDOF fusion mode */
    if (write_register(0x3D, 0x0C)) {
        goto fail;
    }

    usleep(50000);

    return 0;

fail:
    imu_close_device();
    return -1;
}

int imu_pitch(double *degrees)
{
    uint8_t data[6];

    if (fd < 0 || read_register(0x1A, data, sizeof(data))) {
        return -1;
    }

    int16_t raw = (int16_t)(
        (uint16_t)data[4] |
        ((uint16_t)data[5] << 8)
    );

    *degrees = raw / 16.0;

    return 0;
}

void imu_close_device(void)
{
    if (fd >= 0) {
        close(fd);
    }

    fd = -1;
}