#include "color_cmd.h"

#define PERCENT_THRESHOLD 8.0
#define CONFIRM_FRAMES 3
#define FORWARD_SPEED 0.25

const char *color_name(color_t color)
{
    switch (color) {
    case COLOR_GREEN: return "green";
    case COLOR_RED:   return "red";
    default:          return "none";
    }
}

color_t classify_frame(double red_percent, double green_percent)
{
    int red = red_percent > PERCENT_THRESHOLD;
    int green = green_percent > PERCENT_THRESHOLD;

    if (red && green)
        return COLOR_NONE;
    if (green)
        return COLOR_GREEN;
    if (red)
        return COLOR_RED;
    return COLOR_NONE;
}

color_t confirm_color(color_t frame_color)
{
    static color_t candidate = COLOR_NONE;
    static int streak;

    if (frame_color != candidate) {
        candidate = frame_color;
        streak = 0;
    }
    if (candidate == COLOR_NONE)
        return COLOR_NONE;
    if (streak < CONFIRM_FRAMES)
        streak++;
    return streak >= CONFIRM_FRAMES ? candidate : COLOR_NONE;
}

void process_color(color_t color, robot_state_t *state)
{
    if (color == COLOR_GREEN) {
        state->target_speed = FORWARD_SPEED;
    } else if (color == COLOR_RED) {
        state->target_speed = 0.0;
        state->target_turn = 0.0;
    }
}
