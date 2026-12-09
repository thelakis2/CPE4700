#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include "balance_loop.h"
#include "robot_core.h"
#include "target_gen.h"
#include "voice_cmd.h"

#define LOG_PERIOD_MS 20

typedef struct {
    FILE *file;
    double t0;
    long next_ms;
} logger_t;

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static void log_tick(void *ctx)
{
    logger_t *lg = ctx;
    long ms = (long)((now_s() - lg->t0) * 1000.0);
    if (lg->file == NULL || ms < lg->next_ms)
        return;

    char cmd[16] = "";
    int heard = voice_cmd_take_event(cmd, sizeof(cmd));

    robot_state_t goal;
    balance_status_t st;
    target_gen_get(&goal);
    balance_loop_get_status(&st);

    fprintf(lg->file, "%ld,%s,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
            ms, cmd, heard, goal.target_speed, goal.target_turn,
            st.pitch_deg, st.pitch_target_deg, st.left_pwm, st.right_pwm,
            target_gen_measured_speed());

    lg->next_ms += LOG_PERIOD_MS;
    if (lg->next_ms % 1000 == 0)
        fflush(lg->file);
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "usage: %s <vosk_model_dir> [alsa_device]\n", argv[0]);
        return 1;
    }
    const char *device = argc > 2 ? argv[2] : "plughw:3,0";

    if (robot_init() < 0)
        return 1;

    char name[64];
    time_t t = time(NULL);
    strftime(name, sizeof(name), "voice_log_%Y%m%d_%H%M%S.csv", localtime(&t));

    logger_t lg = { fopen(name, "w"), 0.0, LOG_PERIOD_MS };
    if (lg.file != NULL) {
        fprintf(lg.file, "time_ms,recognized_command,audio_feedback,target_speed,target_turn,"
                         "pitch_deg,pitch_target_deg,left_pwm,right_pwm,measured_speed\n");
        printf("Voice log: %s\n", name);
    }

    if (voice_cmd_start(argv[1], device) < 0) {
        robot_shutdown();
        return 1;
    }

    lg.t0 = now_s();
    robot_loop(log_tick, &lg);

    voice_cmd_stop();
    if (lg.file != NULL)
        fclose(lg.file);
    robot_shutdown();
    return 0;
}
