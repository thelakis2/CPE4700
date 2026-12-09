#ifndef COLOR_CMD_H
#define COLOR_CMD_H

#include "target_gen.h"

typedef enum {
    COLOR_NONE = 0,
    COLOR_GREEN,
    COLOR_RED
} color_t;

const char *color_name(color_t color);
color_t classify_frame(double red_percent, double green_percent);
color_t confirm_color(color_t frame_color);
void process_color(color_t color, robot_state_t *state);

#endif
