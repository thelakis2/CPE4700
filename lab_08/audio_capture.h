#ifndef AUDIO_CAPTURE_H
#define AUDIO_CAPTURE_H

#include <alsa/asoundlib.h>
#include <stdint.h>

#define AUDIO_RATE 16000

snd_pcm_t *audio_open(const char *device);
int audio_read(snd_pcm_t *pcm, int16_t *buf, snd_pcm_uframes_t frames);
void audio_close(snd_pcm_t *pcm);

#endif
