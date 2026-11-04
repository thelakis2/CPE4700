#ifndef LAB07_HARDWARE_H
#define LAB07_HARDWARE_H

/* IMU */
int imu_open_device(void);
int imu_pitch(double *degrees);
void imu_close_device(void);

/* Motors */
int motors_init(void);
int motor_write(int channel, double duty);
void motors_close(void);

/* Encoders */
int encoders_init(void);
long encoder_count(int id);
int encoders_healthy(void);
void encoders_close(void);

#endif
