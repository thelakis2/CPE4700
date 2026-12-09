#include <signal.h>
#include <stdio.h>
#include <stdlib.h>

#include "audio_capture.h"
#include "vosk_api.h"

#define CHUNK_FRAMES 2000

static const char grammar[] =
    "[\"forward\", \"reverse\", \"left\", \"right\", "
    "\"fast\", \"slow\", \"stop\"]";

static volatile sig_atomic_t stop_flag;

static void on_signal(int sig)
{
    (void)sig;
    stop_flag = 1;
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "usage: %s <model_dir> [alsa_device]\n", argv[0]);
        return 1;
    }
    const char *device = argc > 2 ? argv[2] : "plughw:3,0";

    signal(SIGINT, on_signal);
    vosk_set_log_level(-1);

    VoskModel *model = vosk_model_new(argv[1]);
    if (model == NULL) {
        fprintf(stderr, "Cannot load model %s\n", argv[1]);
        return 1;
    }

    VoskRecognizer *recognizer = vosk_recognizer_new_grm(model, (float)AUDIO_RATE, grammar);
    if (recognizer == NULL) {
        fprintf(stderr, "Cannot create recognizer\n");
        vosk_model_free(model);
        return 1;
    }

    snd_pcm_t *pcm = audio_open(device);
    if (pcm == NULL) {
        vosk_recognizer_free(recognizer);
        vosk_model_free(model);
        return 1;
    }

    int16_t audio[CHUNK_FRAMES];
    int rc = 0;

    printf("Listening on %s. Press Ctrl+C to quit.\n", device);
    while (!stop_flag) {
        int frames = audio_read(pcm, audio, CHUNK_FRAMES);
        if (frames < 0) {
            rc = 1;
            break;
        }
        if (frames == 0)
            continue;

        int status = vosk_recognizer_accept_waveform(recognizer, (const char *)audio,
                                                     frames * (int)sizeof(int16_t));
        if (status == 1) {
            printf("%s\n", vosk_recognizer_result(recognizer));
            fflush(stdout);
        } else if (status < 0) {
            fprintf(stderr, "Speech recognition failed\n");
            rc = 1;
            break;
        }
    }

    audio_close(pcm);
    vosk_recognizer_free(recognizer);
    vosk_model_free(model);
    return rc;
}
