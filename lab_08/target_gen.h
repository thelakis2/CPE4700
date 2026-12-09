#ifndef TARGET_GEN_H
#define TARGET_GEN_H

#define SPEED_SCALE 100.0
#define TURN_CMD 0.20

typedef struct {
    double target_speed;
    double target_turn;
} robot_state_t;

void target_gen_init(void);
void target_gen_set(const robot_state_t *state);
void target_gen_get(robot_state_t *state);
double target_gen_measured_speed(void);
void target_gen_step(void);
void target_gen_note_fallen(int fallen);

#endif
