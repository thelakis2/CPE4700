#include <stdbool.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "audio_capture.h"
#include "vosk_api.h"
#include "voice_cmd.h"

#define CHUNK_FRAMES 2000
#define SPEED_STEP 0.10
#define SPEED_LIMIT 0.50
#define TURN_STEP TURN_CMD
#define SPEAKER_DEFAULT "plughw:2,0"

static const char grammar[] =
    "[\"forward\", \"reverse\", \"left\", \"right\", "
    "\"fast\", \"slow\", \"stop\"]";

static const char *const commands[] = {
    "forward", "reverse", "left", "right", "fast", "slow", "stop"
};

static pthread_t worker;
static atomic_bool worker_run;
static VoskModel *model;
static VoskRecognizer *recognizer;
static snd_pcm_t *pcm;

static pthread_mutex_t event_lock = PTHREAD_MUTEX_INITIALIZER;
static char event_cmd[16];
static int event_pending;

int is_valid_command(const char *word)
{
    for (size_t i = 0; i < sizeof(commands) / sizeof(commands[0]); i++) {
        if (strcmp(word, commands[i]) == 0)
            return 1;
    }
    return 0;
}

void process_command(const char *command, robot_state_t *state)
{
    if (strcmp(command, "forward") == 0) {
        state->target_speed = 0.25;
    } else if (strcmp(command, "reverse") == 0) {
        state->target_speed = -0.25;
    } else if (strcmp(command, "left") == 0) {
        state->target_turn = -TURN_STEP;
    } else if (strcmp(command, "right") == 0) {
        state->target_turn = TURN_STEP;
    } else if (strcmp(command, "fast") == 0) {
        double sign = state->target_speed < 0.0 ? -1.0 : 1.0;
        double speed = fabs(state->target_speed) + SPEED_STEP;
        state->target_speed = sign * fmin(speed, SPEED_LIMIT);
    } else if (strcmp(command, "slow") == 0) {
        state->target_speed *= 0.50;
    } else if (strcmp(command, "stop") == 0) {
        state->target_speed = 0.0;
        state->target_turn = 0.0;
    }
}

void announce_command(const char *cmd)
{
    if (!is_valid_command(cmd))
        return;
    pid_t pid = fork();
    if (pid == 0) {
        const char *dev = getenv("SPEAKER_DEV");
        execlp("sh", "sh", "-c", "espeak --stdout \"$1\" | aplay -q -D \"$2\"",
               "sh", cmd, dev != NULL ? dev : SPEAKER_DEFAULT, (char *)NULL);
        _exit(127);
    }
}

static int extract_text(const char *json, char *out, size_t out_size)
{
    const char *key = strstr(json, "\"text\"");
    if (key == NULL)
        return -1;
    const char *colon = strchr(key + 6, ':');
    if (colon == NULL)
        return -1;
    const char *open = strchr(colon, '"');
    if (open == NULL)
        return -1;
    const char *close = strchr(open + 1, '"');
    if (close == NULL)
        return -1;

    size_t len = (size_t)(close - open - 1);
    if (len >= out_size)
        return -1;
    memcpy(out, open + 1, len);
    out[len] = '\0';
    return 0;
}

static void handle_result(const char *json)
{
    char text[128];
    if (extract_text(json, text, sizeof(text)) < 0)
        return;
    if (text[0] == '\0' || !is_valid_command(text))
        return;

    robot_state_t state;
    target_gen_get(&state);
    process_command(text, &state);
    target_gen_set(&state);

    announce_command(text);

    pthread_mutex_lock(&event_lock);
    snprintf(event_cmd, sizeof(event_cmd), "%s", text);
    event_pending = 1;
    pthread_mutex_unlock(&event_lock);

    printf("Recognized: %s\n", text);
    fflush(stdout);
}

static void *audio_worker(void *arg)
{
    (void)arg;
    int16_t audio[CHUNK_FRAMES];

    while (atomic_load(&worker_run)) {
        int frames = audio_read(pcm, audio, CHUNK_FRAMES);
        if (frames < 0)
            break;
        if (frames == 0)
            continue;

        int status = vosk_recognizer_accept_waveform(recognizer, (const char *)audio,
                                                     frames * (int)sizeof(int16_t));
        if (status == 1)
            handle_result(vosk_recognizer_result(recognizer));
        else if (status < 0)
            fprintf(stderr, "Speech recognition failed\n");

        while (waitpid(-1, NULL, WNOHANG) > 0)
            ;
    }
    return NULL;
}

int voice_cmd_start(const char *model_path, const char *audio_device)
{
    vosk_set_log_level(-1);

    model = vosk_model_new(model_path);
    if (model == NULL) {
        fprintf(stderr, "Cannot load model %s\n", model_path);
        return -1;
    }
    recognizer = vosk_recognizer_new_grm(model, (float)AUDIO_RATE, grammar);
    if (recognizer == NULL) {
        fprintf(stderr, "Cannot create recognizer\n");
        vosk_model_free(model);
        return -1;
    }
    pcm = audio_open(audio_device);
    if (pcm == NULL) {
        vosk_recognizer_free(recognizer);
        vosk_model_free(model);
        return -1;
    }

    atomic_store(&worker_run, true);
    if (pthread_create(&worker, NULL, audio_worker, NULL) != 0) {
        fprintf(stderr, "Cannot start audio thread\n");
        audio_close(pcm);
        vosk_recognizer_free(recognizer);
        vosk_model_free(model);
        return -1;
    }
    return 0;
}

void voice_cmd_stop(void)
{
    atomic_store(&worker_run, false);
    pthread_join(worker, NULL);
    audio_close(pcm);
    vosk_recognizer_free(recognizer);
    vosk_model_free(model);
}

int voice_cmd_take_event(char *out, size_t out_size)
{
    int had = 0;
    pthread_mutex_lock(&event_lock);
    if (event_pending) {
        snprintf(out, out_size, "%s", event_cmd);
        event_pending = 0;
        had = 1;
    }
    pthread_mutex_unlock(&event_lock);
    return had;
}
