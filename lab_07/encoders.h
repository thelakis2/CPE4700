#ifndef LAB07_ENCODERS_H
#define LAB07_ENCODERS_H

int encoders_init(void);

long encoder_count(int id);
int encoders_healthy(void);

void encoders_close(void);

#endif