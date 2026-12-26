// The screen: see lcd.h. The real screen is on the S3 hub; hub.c sends what changed.
#include "lcd.h"
#include "hub.h"
#include "topbar.h"
#include "devtest.h"
#include "syscfg.h"
#include <string.h>
#include "esp_heap_caps.h"

static uint16_t *fb;        // main UI framebuffer
static uint16_t *target;    // where gfx draws / lcd_flush sends (normally fb)
static int rotation, lcd_w = 320, lcd_h = 240;

void lcd_init(void)
{
    if (fb) return;
    fb = heap_caps_aligned_calloc(16, 320 * 240, 2, MALLOC_CAP_SPIRAM);
    target = fb;
    hub_start(1200);                      // (the apps go on without it: the hub is looked for again in the background)
    hub_rotation(0, sys_madctl(0), lcd_w, lcd_h);
    hub_joy_flip(sys_get(SYS_JOYDIR));
    sys_backlight();
}

uint16_t *lcd_framebuffer(void) { return target; }
void lcd_set_target(uint16_t *buf) { target = buf ? buf : fb; }
void lcd_flush_rows(int y0, int y1) { hub_screen(target, lcd_w, lcd_h, y0, y1); }
void lcd_push(const uint16_t *buf) { hub_screen(buf, lcd_w, lcd_h, 0, lcd_h); }
void lcd_set_photo(bool on) { hub_photo(on); }

int lcd_width(void) { return lcd_w; }
int lcd_height(void) { return lcd_h; }
int lcd_rotation(void) { return rotation; }

void lcd_set_rotation(int r)
{
    if (r < 0 || r > 2) r = 0;
    rotation = r;
    lcd_w = r ? 240 : 320;
    lcd_h = r ? 320 : 240;
    hub_rotation(r, sys_madctl(r), lcd_w, lcd_h);
    devtest_set_screen(fb, lcd_w, lcd_h, true);
}

extern void webui_frame(const uint16_t *fb, int w, int h) __attribute__((weak));   // common/webui.c
void lcd_flush(void)
{
    bool bar = topbar_overlay_begin();   // the top bar (timer / clock / music) goes on top for this picture
    if (webui_frame) webui_frame(fb, lcd_w, lcd_h);
    lcd_flush_rows(0, lcd_h);
    if (bar) topbar_overlay_end();
}
