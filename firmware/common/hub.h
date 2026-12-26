// The P4's side of the link to the S3 hub (screen, touch, joystick cursor, motion sensor, camera).
// Wires and message format: hub_proto.h.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "hub_proto.h"

bool hub_start(int wait_ms);            // starts the link (safe to call more than once); true = the hub answered
bool hub_ok(void);                      // the hub is there right now
const hub_info_t *hub_info(void);       // what it said about itself (NULL = never answered)
uint32_t hub_baud(void);
int hub_rx_pin(void);                   // which P4 pin hears the hub: 32 (right) or 38 (wiring v6: the USB chip's pin)
uint32_t hub_bad_frames(void);

// ---- screen (used by common/lcd.c: apps call lcd_flush() as always)
void hub_screen(const uint16_t *fb, int w, int h, int y0, int y1);   // sends the rows that changed
void hub_screen_all(void);              // next time, send everything again (new rotation, a lost piece...)
void hub_photo(bool on);                // photos / video / camera / DOOM: send with JPEG (much faster, tiny loss)
void hub_rotation(int rot, uint8_t madctl, int w, int h);
void hub_backlight(int percent);
void hub_text(const char *msg);         // the hub shows this by itself (e.g. "Starting...")

// ---- the cursor (the joystick as a mouse)
enum { HUB_MODE_CURSOR = 0, HUB_MODE_STICK };
void hub_pointer_mode(int mode);        // games: HUB_MODE_STICK (the joystick is a joystick); menus: HUB_MODE_CURSOR
int hub_pointer_get(void);
void hub_cursor_style(int speed, int style);
void hub_cursor_move(int x, int y);     // put the cursor somewhere
bool hub_cursor(int *x, int *y, bool *down);   // true = the cursor is on the screen; *down = its button is pressed

// ---- what the hub measures
bool hub_input(hub_input_t *out);       // the newest numbers. false = nothing from the hub for a while
bool hub_touch_raw(int *rx, int *ry);   // a finger on the screen: raw 0..4095 (common touch.c works out the pixels)
int hub_joy_raw(int axis);              // 0 = x, 1 = y: 0..4095 around 2048 (2048 while the cursor uses the stick)
bool hub_joy_click(void);               // the joystick's click (false while it is the cursor's button)
bool hub_mpu(int16_t acc[3], int16_t gyro[3]);
void hub_joy_flip(int joydir);          // SYS_JOYDIR, so the cursor goes the right way too

// ---- camera
int hub_cam_frame(uint8_t *jpg, int max, uint16_t *w, uint16_t *h, int timeout_ms);       // one live picture
bool hub_cam_stream(int size);          // keep sending pictures (0 = 320x240, 1 = 640x480, 2 = 800x600); -1 = stop
int hub_cam_next(uint8_t *jpg, int max, uint16_t *w, uint16_t *h, uint32_t *number, int timeout_ms);   // newest streamed one
int hub_cam_photo(int size, uint8_t **jpg_out, uint16_t *w, uint16_t *h, int timeout_ms); // big photo (malloc'd, free it)
bool hub_cam_set(int what, int value);  // LKC_... (link_proto.h)
bool hub_cam_ok(void);
