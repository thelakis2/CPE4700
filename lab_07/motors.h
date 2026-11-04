#ifndef LAB07_MOTORS_H
#define LAB07_MOTORS_H

int motors_init(void);
int motor_write(int channel, double duty);
void motors_close(void);

#endif