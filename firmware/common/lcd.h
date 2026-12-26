// The screen, the same for every program. The pictures go over the link to the S3 hub (hub.c), which has the
// real screen. Draw into lcd_framebuffer(), then lcd_flush(): only what changed travels.
#pragma once
#include <stdint.h>
#include <stdbool.h>

// colors: RGB565 with the high byte first (the order the screen chip wants)
#define RGB(r, g, b) ((uint16_t)(((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)) >> 8 | \
                                 ((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)) << 8))
#define HEX(c) RGB(((c) >> 16) & 0xFF, ((c) >> 8) & 0xFF, (c) & 0xFF)

void lcd_init(void);
uint16_t *lcd_framebuffer(void);          // 320x240 pixels (240x320 standing), draw here
void lcd_flush(void);                     // show it
void lcd_flush_rows(int y0, int y1);      // show only rows y0..y1-1
void lcd_set_target(uint16_t *buf);       // draw into another 320x240 buffer (NULL = back to the UI one)
void lcd_push(const uint16_t *buf);       // show any 320x240 buffer (used by the video player)
void lcd_set_photo(bool on);              // videos, camera, photos, games: faster (JPEG), a tiny bit less sharp

void lcd_set_rotation(int r);             // 0 wide, 1 tall, 2 tall the other way
int lcd_rotation(void);
int lcd_width(void);
int lcd_height(void);
