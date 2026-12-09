#include <stdio.h>

#include "audio_capture.h"

snd_pcm_t *audio_open(const char *device)
{
    snd_pcm_t *pcm = NULL;
    int err = snd_pcm_open(&pcm, device, SND_PCM_STREAM_CAPTURE, 0);
    if (err < 0) {
        fprintf(stderr, "Cannot open audio device %s: %s\n", device, snd_strerror(err));
        return NULL;
    }

    err = snd_pcm_set_params(pcm, SND_PCM_FORMAT_S16_LE, SND_PCM_ACCESS_RW_INTERLEAVED,
                             1, AUDIO_RATE, 1, 200000);
    if (err < 0) {
        fprintf(stderr, "Cannot configure audio device: %s\n", snd_strerror(err));
        snd_pcm_close(pcm);
        return NULL;
    }
    return pcm;
}

int audio_read(snd_pcm_t *pcm, int16_t *buf, snd_pcm_uframes_t frames)
{
    snd_pcm_sframes_t got = snd_pcm_readi(pcm, buf, frames);
    if (got == -EPIPE || got == -ESTRPIPE || got == -EINTR)
        got = snd_pcm_recover(pcm, (int)got, 1) < 0 ? -1 : 0;
    if (got < 0) {
        fprintf(stderr, "Audio read failed: %s\n", snd_strerror((int)got));
        return -1;
    }
    return (int)got;
}

void audio_close(snd_pcm_t *pcm)
{
    if (pcm != NULL) {
        snd_pcm_drop(pcm);
        snd_pcm_close(pcm);
    }
}
