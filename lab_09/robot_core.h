#ifndef ROBOT_CORE_H
#define ROBOT_CORE_H

#include <stdatomic.h>

#define LOOP_PERIOD_NS 1000000L
#define LOOP_PRIORITY 80

extern atomic_bool running;

int robot_init(void);
void robot_loop(void (*per_tick)(void *ctx), void *ctx);
void robot_shutdown(void);

#endif
