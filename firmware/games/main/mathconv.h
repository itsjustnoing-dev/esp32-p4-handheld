#pragma once
// Math Music: make a math song from a MIDI, MP3 or WAV file, the same way Bytebeat Studio v7 does it.
//   MIDI -> funcbeat code (var trM = [...] ... return function(time) {...})   saved as  <name>.js
//   MP3 / WAV -> "<the sound as letters>".charCodeAt(t % N)  at 8000 t's per second   saved as  <name>.txt
// The new file goes into /sd/mathmusic (an existing file is never replaced: then "<name> 2").
#include <stdbool.h>

#define MC_MAX_FILES 200
typedef struct { char path[112]; char name[56]; } mc_file_t;

int mc_find(mc_file_t *list, int max);                 // the .mid .midi .mp3 .wav files on the SD card, sorted by name
// does it; progress (0..100) goes to *progress while it works. false: err says why. out = the new file's path
bool mc_convert(const char *path, volatile int *progress, char *out, int outlen, char *err, int errlen);
#define MC_MAX_SECONDS 300                             // sound: at most 5 minutes (8000 letters per second)
