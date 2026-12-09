#ifndef VISION_H
#define VISION_H

#include "color_cmd.h"

typedef struct {
    double red_percent;
    double green_percent;
    color_t detected;
} vision_result_t;

int vision_start(void);
void vision_stop(void);
void vision_get(vision_result_t *out);

#endif
