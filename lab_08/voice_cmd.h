#ifndef VOICE_CMD_H
#define VOICE_CMD_H

#include <stddef.h>

#include "target_gen.h"

int is_valid_command(const char *word);
void process_command(const char *command, robot_state_t *state);
void announce_command(const char *cmd);

int voice_cmd_start(const char *model_path, const char *audio_device);
void voice_cmd_stop(void);
int voice_cmd_take_event(char *out, size_t out_size);

#endif
