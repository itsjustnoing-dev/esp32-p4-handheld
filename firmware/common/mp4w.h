// Writes .mp4 files: an H.264 picture track (+ an AAC sound track if wanted). Used by the camera's video recorder
// and by the inbox (turning videos into the device's own format). The result plays on the device, on Windows,
// on phones and in VLC.
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct mp4w mp4w_t;

// audio_rate 0 = no sound track. audio_rate in Hz (22050, 44100, ...), channels 1 or 2.
mp4w_t *mp4w_open(const char *path, int width, int height, int audio_rate, int channels);
// one picture as the H.264 encoder gives it (start codes 00 00 01 / 00 00 00 01), shown at time_ms
bool mp4w_video(mp4w_t *m, const uint8_t *annexb, int len, uint32_t time_ms);
// one raw AAC frame (1024 samples per channel, no ADTS header)
bool mp4w_audio(mp4w_t *m, const uint8_t *aac, int len);
uint32_t mp4w_bytes(mp4w_t *m);
uint32_t mp4w_frames(mp4w_t *m);
// finishes the file (writes the table of contents). false = something went wrong (card full?)
bool mp4w_close(mp4w_t *m);
