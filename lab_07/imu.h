#ifndef LAB07_IMU_H
#define LAB07_IMU_H

int imu_open_device(void);
int imu_pitch(double *degrees);
void imu_close_device(void);

#endif