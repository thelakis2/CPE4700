#ifndef LAB07_CONFIG_H
#define LAB07_CONFIG_H

/* IMU */
#define IMU_DEVICE              "/dev/i2c-7"

/* Motor mapping */
#define LEFT_CHANNEL            0
#define LEFT_SIGN               1
#define RIGHT_SIGN              1

/* Encoders */
#define ENCODER_LEFT            0
#define ENCODER_RIGHT           1
#define ENCODER_LEFT_SIGN       1
#define ENCODER_RIGHT_SIGN      1
#define COUNTS_PER_REV          700.0

/* Timing, in nanoseconds */
#define CONTROL_NS              5000000LL
#define LOG_NS                  20000000LL
#define SPEED_WINDOW_NS         50000000LL
#define MAX_LOOP_GAP_NS         20000000LL

/* Motion limits */
#define PWM_LIMIT               0.60
#define STEER_DUTY              0.08
#define TARGET_RPM              15.0

/* Pitch limits, in degrees; slew rate in degrees/second */
#define MAX_LEAN_DEG            3.0
#define FALL_LIMIT_DEG          20.0
#define ARM_WINDOW_DEG          3.0
#define PITCH_RATE_LIMIT        5.0

/* Untuned gains and unverified polarity */
#define PID_KP                  0.010
#define PID_KI                  0.0001
#define PID_KD                  0.0005
#define SPEED_TO_ANGLE          0.02
#define BALANCE_SIGN            1.0

#endif