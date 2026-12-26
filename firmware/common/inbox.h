// The "inputs" folder on the SD card: drop files in, the device sorts them.
//   mp3 wav mid midi flac m4a ogg aac  -> /sd/music
//   png jpg jpeg bmp gif webp          -> /sd/pictures
//   mp4 m4v mov (and mjpeg)            -> /sd/videos, as an H.264 .mp4 or as MJPEG (the user chooses;
//                                         the Media Player converts them: player/main/inbox_conv.c)
//   anything else stays in inputs. Nothing is ever deleted: converted originals go to inputs/originals,
//   videos this board can't read go to inputs/need-pc (pc\tools\convert-videos.ps1 fixes them).
#pragma once
#include <stdbool.h>

#define INBOX_DIR "/sd/inputs"
enum { INBOX_OTHER, INBOX_MUSIC, INBOX_PICTURE, INBOX_VIDEO, INBOX_MJPEG };
enum { INBOX_H264 = 1, INBOX_MJPEG_FMT = 2 };

typedef struct { int music, pictures, videos, other; } inbox_count_t;

int inbox_kind(const char *name);
void inbox_count(inbox_count_t *c);                 // what is waiting in /sd/inputs
int inbox_sort_easy(void);                          // moves music + pictures (+ .mjpeg videos); how many moved
// moves dir/name into to_dir (" (2)" added when the name is taken). out = the new path
bool inbox_move(const char *dir, const char *name, const char *to_dir, char *out, int out_size);
// the format for videos: INBOX_H264 or INBOX_MJPEG_FMT (saved in the settings)
int inbox_format(void);
void inbox_set_format(int f);
