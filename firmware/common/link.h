// The camera functions of the apps. Since wiring v6 they go over the hub link (hub.c); the SD card is the P4's own.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "link_proto.h"

bool link_start(int wait_ms);       // = hub_start(): the link to the S3 hub (screen, touch, joystick, camera)
void link_stop(void);              // (does nothing now)
bool link_ping(lk_info_t *info);   // is the hub there? (+ its info, the P4's SD card numbers). false = no answer
bool link_alive(void);
bool link_set_hz(int hz);          // (does nothing now)
int link_get_hz(void);             // the speed of the hub link (baud)
bool link_mount_sd(const char *mount_point);   // the SD card of the P4 board
bool link_sd(const char *mount_point, int wait_ms);
bool link_photo(char *path_out, int path_size);   // a big photo -> "/sd/pictures/camera/IMG_0003.jpg"

// Camera (see link_proto.h for the LKC_ settings, LKP_ photo sizes and LKR_ recording modes)
int link_cam_frame(uint8_t *jpg, int max, uint32_t *number, lk_frame_t *info); // newest live picture (JPEG)
bool link_cam_live(void);                // keep the live pictures coming (the camera stream)
int link_next_number(const char *dir, const char *prefix);   // IMG_0007.jpg in dir -> 8
bool link_cam_set(int what, int value);
bool link_photo_size(int size, char *path_out, int path_size);                 // LKP_HD ... (-1 = the set size)
bool link_rec_start(int mode, int interval_ms, char *path_out, int path_size);  // start a video
bool link_rec_stop(lk_rec_t *out);
bool link_rec_status(lk_rec_t *out);
bool link_ai_set(int mode);              // LKA_OFF / LKA_FACE / LKA_HAND
bool link_ai_result(lk_ai_t *out);

// Low level calls of the old camera board: always -1 (no answer) now.
int link_call(uint8_t cmd, int32_t arg, const void *data, int len, void *out, int out_max,
              int *out_len, int32_t *out_arg, int timeout_ms);
