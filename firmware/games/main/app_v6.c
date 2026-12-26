// New apps for the wiring v6 handheld (2026-12-26):
//   Echo Pads    - the 16 keypad keys light up and sing a tune; play it back, one note longer every round
//   Steady Hand  - guide the ring through the wiggly tunnel with the analog stick, don't touch the walls
//   Air Draw     - tilt the device to paint (motion sensor), shake to clear, save as PNG
//   Sensor Lab   - everything the S3 hub measures, live: stick, touch, motion, keypad, link speed
#include "games.h"
#include "touch.h"
#include "mpu.h"
#include "pad.h"
#include "hub.h"
#include "lcd.h"
#include "png_out.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

static uint32_t keys_new(uint32_t *last)   // the keypad keys that went down since the last call
{
    uint32_t k = pad_keys(), n = k & ~*last;
    *last = k;
    return n;
}

// ================================================================== Echo Pads
#define EP_X 51
#define EP_Y 34
#define EP_C 50
#define EP_G 6
static const unsigned EP_COL[16] = {0xFF5D73, 0xFF9F43, 0xFFD84D, 0x4ADE80, 0x2EE6C5, 0x4DA3FF, 0xA78BFA, 0xFF6FB5,
                                    0xE8505A, 0xF0A030, 0xC8D040, 0x40C080, 0x30B0D0, 0x5070F0, 0x9060E0, 0xE060B0};
static int ep_freq(int i)
{
    static const int scale[5] = {0, 2, 4, 7, 9};   // pentatonic: every tune sounds nice
    int oct = i / 5, n = scale[i % 5] + 12 * oct;
    return (int)(262 * powf(2.0f, n / 12.0f));
}

static void ep_draw(int lit, int round_n, int best, const char *msg, uint16_t mc)
{
    gfx_clear(C_BG);
    char t[40];
    snprintf(t, sizeof(t), "Round %d", round_n);
    gfx_text(8, 6, t, F_BOLD, C_WHITE, 0);
    snprintf(t, sizeof(t), "Best %d", best);
    gfx_text(SCREEN_W - 8 - gfx_text_width(t, F_BOLD_S), 8, t, F_BOLD_S, C_MUTED, 0);
    for (int i = 0; i < 16; i++)
    {
        int x = EP_X + (i % 4) * (EP_C + EP_G), y = EP_Y + (i / 4) * (EP_C + EP_G);
        unsigned c = EP_COL[i];
        if (i == lit)
        {
            gfx_round_rect(x - 3, y - 3, EP_C + 6, EP_C + 6, 14, C_WHITE);
            gfx_round_rect(x, y, EP_C, EP_C, 12, HEX(c));
        }
        else
        {
            unsigned d = ((c >> 16 & 255) / 3) << 16 | ((c >> 8 & 255) / 3) << 8 | (c & 255) / 3;
            gfx_round_rect(x, y, EP_C, EP_C, 12, HEX(d));
        }
        char k[2] = {PAD_CHARS[i], 0};
        gfx_text_center(x + EP_C / 2, y + 16, k, F_BOLD, i == lit ? HEX(0x101010) : HEX(c));
    }
    if (msg) gfx_text_center(SCREEN_W / 2, 222, msg, F_SMALL, mc);
    game_frame();
}

static int ep_wait_key(int timeout_ms, uint32_t *last)   // -1 = time is up, -2 = quit
{
    int64_t until = millis() + timeout_ms;
    while (millis() < until)
    {
        uint32_t n = keys_new(last);
        if (n) for (int i = 0; i < 16; i++) if (n >> i & 1) return i;
        int tx, ty;
        if (touch_tap(&tx, &ty))
        {
            int cx = (tx - EP_X) / (EP_C + EP_G), cy = (ty - EP_Y) / (EP_C + EP_G);
            if (tx >= EP_X && ty >= EP_Y && cx < 4 && cy < 4) return cy * 4 + cx;
        }
        input_event_t ev = game_input();
        if (ev == EV_SELECT_LONG || ev == EV_EXIT) return -2;
        vTaskDelay(pdMS_TO_TICKS(8));
    }
    return -1;
}

void app_echopads(void)
{
    static uint8_t seq[100];
    int best = score_load("echopads", 0);
    uint32_t last = pad_keys();
    while (1)
    {
        int n = 0;
        ep_draw(-1, 1, best, "Watch, listen... then play it back on the keys", C_MUTED);
        vTaskDelay(pdMS_TO_TICKS(1200));
        bool alive = true;
        while (alive && n < 100)
        {
            seq[n] = rnd(n < 5 ? 8 : 16);                // the first rounds use the top half only
            n++;
            int gap = n < 5 ? 520 : n < 10 ? 420 : 330;
            for (int i = 0; i < n; i++)
            {
                ep_draw(seq[i], n, best, "Watch...", C_MUTED);
                sfx_tone(ep_freq(seq[i]), gap - 120);
                vTaskDelay(pdMS_TO_TICKS(gap - 100));
                ep_draw(-1, n, best, "Watch...", C_MUTED);
                vTaskDelay(pdMS_TO_TICKS(100));
            }
            keys_new(&last);
            for (int i = 0; i < n && alive; i++)
            {
                ep_draw(-1, n, best, "Your turn!", C_ACCENT);
                int k = ep_wait_key(4000, &last);
                if (k == -2) return;
                if (k == seq[i])
                {
                    sfx_tone(ep_freq(k), 160);
                    ep_draw(k, n, best, "Your turn!", C_ACCENT);
                    vTaskDelay(pdMS_TO_TICKS(170));
                }
                else
                {
                    if (k >= 0) ep_draw(k, n, best, "Oops!", C_RED);
                    sfx_play(SFX_LOSE);
                    vTaskDelay(pdMS_TO_TICKS(600));
                    ep_draw(seq[i], n, best, k < 0 ? "Too slow! It was this one" : "It was this one", C_ORANGE);
                    vTaskDelay(pdMS_TO_TICKS(1100));
                    alive = false;
                }
            }
            if (alive) { SFX_POINT(); vTaskDelay(pdMS_TO_TICKS(450)); }
        }
        int score = alive ? n : n - 1;
        bool nb = score > best;
        if (nb) { best = score; score_save("echopads", score); }
        char l1[32], l2[32];
        snprintf(l1, sizeof(l1), "You remembered %d notes", score);
        snprintf(l2, sizeof(l2), nb ? "New best!" : "Best: %d", best);
        if (!game_over_panel("ECHO PADS", l1, l2, nb)) return;
    }
}

// ================================================================== Steady Hand
#define SH_W SCREEN_W
static float sh_mid[SH_W];

static void sh_make(int level)
{
    float a1 = 0.6f + rnd(100) / 100.0f, a2 = 1.5f + rnd(100) / 60.0f, p1 = rnd(628) / 100.0f, p2 = rnd(628) / 100.0f;
    float amp = 34 + level * 6;
    if (amp > 70) amp = 70;
    for (int x = 0; x < SH_W; x++)
    {
        float u = x / (float)SH_W * 6.2832f;
        sh_mid[x] = 132 + amp * (0.65f * sinf(u * a1 + p1) + 0.35f * sinf(u * a2 + p2));
    }
}

void app_steady(void)
{
    int best = score_load("steady", 0);
    while (1)
    {
        int level = 1, lives = 3, score = 0;
        bool over = false;
        while (!over)
        {
            sh_make(level);
            float half = 26 - level * 2.0f;
            if (half < 11) half = 11;
            const float r = 5;
            float px = 10, py = sh_mid[10];
            int64_t t0 = millis(), hit_at = -10000;
            bool done = false;
            while (!done && !over)
            {
                input_event_t ev = game_input();
                if (ev == EV_SELECT_LONG || ev == EV_STOP)
                {
                    pause_result_t pr = game_pause_menu("STEADY HAND");
                    if (pr == PAUSE_QUIT) return;
                    if (pr == PAUSE_RESTART) { over = true; lives = -1; break; }
                }
                // the analog stick: a little push = slow and careful
                float sx = input_joy_x() / 100.0f, sy = input_stick_y() / 100.0f;
                float sp = 2.6f;
                px += sx * fabsf(sx) * sp;
                py += sy * fabsf(sy) * sp;
                if (px < 4) px = 4;
                if (py < 26) py = 26;
                if (py > SCREEN_H - 4) py = SCREEN_H - 4;
                int64_t now = millis();
                int ix = (int)px < SH_W ? (int)px : SH_W - 1;
                bool touching = fabsf(py - sh_mid[ix]) > half - r;
                if (touching && now - hit_at > 900)
                {
                    hit_at = now;
                    lives--;
                    sfx_play((const int[]){140, 120, 110, 160, 0});
                    px = px > 30 ? px - 24 : 8;
                    py = sh_mid[(int)px];
                    if (lives <= 0) over = true;
                }
                if (px >= SH_W - 6) done = true;
                // draw
                bool flash = now - hit_at < 250;
                gfx_clear(flash ? HEX(0x401018) : HEX(0x0E1626));
                for (int x = 0; x < SH_W; x++)
                {
                    int top = (int)(sh_mid[x] - half), bot = (int)(sh_mid[x] + half);
                    gfx_rect(x, top, 1, bot - top, HEX(0x22324A));
                    gfx_rect(x, top - 2, 1, 2, HEX(0xFFC84A));
                    gfx_rect(x, bot, 1, 2, HEX(0xFFC84A));
                }
                gfx_rect(SH_W - 6, 24, 6, SCREEN_H - 24, C_GREEN);
                gfx_ring((int)px, (int)py, (int)r + 2, 2, C_WHITE);
                gfx_circle((int)px, (int)py, 2, C_ACCENT);
                gfx_rect(0, 0, SCREEN_W, 22, C_HEADER);
                char t[48];
                snprintf(t, sizeof(t), "Level %d", level);
                gfx_text(6, 3, t, F_BOLD_S, C_WHITE, 0);
                for (int i = 0; i < 3; i++) gfx_circle(130 + i * 14, 11, 5, i < lives ? C_RED : HEX(0x3A3A4A));
                snprintf(t, sizeof(t), "%.1f s", (now - t0) / 1000.0f);
                gfx_text(SCREEN_W - 8 - gfx_text_width(t, F_BOLD_S), 3, t, F_BOLD_S, C_YELLOW, 0);
                game_frame();
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            if (lives < 0) break;                       // restart from the menu
            if (done)
            {
                int secs = (int)((millis() - t0) / 1000);
                score += 100 * level + (secs < 30 ? (30 - secs) * 5 : 0);
                sfx_play(SFX_LEVEL);
                level++;
            }
        }
        if (lives < 0) continue;
        bool nb = score > best;
        if (nb) { best = score; score_save("steady", score); }
        char l1[32], l2[32];
        snprintf(l1, sizeof(l1), "Level %d, %d points", level, score);
        snprintf(l2, sizeof(l2), nb ? "New best!" : "Best: %d", best);
        if (!game_over_panel("BZZZT!", l1, l2, nb)) return;
    }
}

// ================================================================== Air Draw
#define AD_TOP 22
static const unsigned AD_COL[8] = {0xFFFFFF, 0xFF5D73, 0xFF9F43, 0xFFD84D, 0x4ADE80, 0x4DA3FF, 0xA78BFA, 0x101820};

static void ad_dot(uint16_t *cv, int cx, int cy, int r, uint16_t c)
{
    for (int y = cy - r; y <= cy + r; y++)
    {
        if (y < 0 || y >= SCREEN_H - AD_TOP) continue;
        for (int x = cx - r; x <= cx + r; x++)
            if (x >= 0 && x < SCREEN_W && (x - cx) * (x - cx) + (y - cy) * (y - cy) <= r * r) cv[y * SCREEN_W + x] = c;
    }
}

void app_airdraw(void)
{
    const int CH = SCREEN_H - AD_TOP;
    uint16_t *cv = heap_caps_malloc(SCREEN_W * CH * 2, MALLOC_CAP_SPIRAM);
    if (!cv) return;
    uint16_t bg = HEX(0x101820);
    for (int i = 0; i < SCREEN_W * CH; i++) cv[i] = bg;
    bool sensor = mpu_ready();
    if (sensor) mpu_on();
    int old_mode = hub_pointer_get();
    hub_pointer_mode(HUB_MODE_STICK);       // the stick moves the pen, not the mouse arrow
    float x = SCREEN_W / 2, y = CH / 2, lx = x, ly = y;
    int col = 0, size = 3;
    bool pen = true;
    char msg[48] = "";
    int64_t msg_until = millis() + 3500;
    snprintf(msg, sizeof(msg), sensor ? "Tilt to paint! Shake = clear" : "No motion sensor: use the stick");
    uint32_t last = pad_keys();
    while (1)
    {
        input_event_t ev = game_input();
        if (ev == EV_SELECT_LONG || ev == EV_EXIT || ev == EV_STOP) break;
        if (ev == EV_SELECT) pen = !pen;
        uint32_t k = keys_new(&last);
        for (int i = 0; i < 16; i++)
        {
            if (!(k >> i & 1)) continue;
            char c = PAD_CHARS[i];
            if (c >= '1' && c <= '8') { col = c - '1'; SFX_MOVE(); }
            else if (c == '0') { col = 7; SFX_MOVE(); }                         // eraser (the paper color)
            else if (c == 'A') { if (size < 12) size++; SFX_MOVE(); }
            else if (c == 'B') { if (size > 1) size--; SFX_MOVE(); }
            else if (c == '*') { pen = !pen; SFX_MOVE(); }
            else if (c == 'C') { for (int j = 0; j < SCREEN_W * CH; j++) cv[j] = bg; sfx_tone(300, 60); }
            else if (c == 'D')
            {
                char path[64];
                bool ok = sd_mount() && png_next_name("/sd/pictures/airdraw", "AIR_", path, sizeof(path)) &&
                          png_write565(path, cv, SCREEN_W, CH, SCREEN_W, 1);
                snprintf(msg, sizeof(msg), ok ? "Saved in pictures/airdraw" : "Can't save (SD card?)");
                msg_until = millis() + 2000;
                if (ok) SFX_POINT(); else SFX_HIT();
            }
        }
        float dx, dy;
        if (sensor) { mpu_tilt(&dx, &dy); dx *= 7; dy *= 7; }
        else { dx = input_joy_x() / 100.0f * 4; dy = input_stick_y() / 100.0f * 4; }
        if (fabsf(dx) < 0.25f) dx = 0;
        if (fabsf(dy) < 0.25f) dy = 0;
        x += dx; y += dy;
        if (x < 0) x = 0;
        if (x > SCREEN_W - 1) x = SCREEN_W - 1;
        if (y < 0) y = 0;
        if (y > CH - 1) y = CH - 1;
        int tx, ty;
        if (touch_read(&tx, &ty) && ty >= AD_TOP) { x = tx; y = ty - AD_TOP; lx = x; ly = y; pen = true; }   // a finger paints too
        if (sensor && mpu_shaken()) { for (int j = 0; j < SCREEN_W * CH; j++) cv[j] = bg; sfx_play((const int[]){500, 40, 300, 60, 0}); }
        if (pen)
        {
            // a line of dots from the last place: no gaps when moving fast
            float d = hypotf(x - lx, y - ly);
            int steps = (int)(d / (size > 2 ? size / 2.0f : 1)) + 1;
            for (int s = 1; s <= steps; s++) ad_dot(cv, (int)(lx + (x - lx) * s / steps), (int)(ly + (y - ly) * s / steps), size, HEX(AD_COL[col]));
        }
        lx = x; ly = y;
        // the screen
        uint16_t *fb = lcd_framebuffer();
        memcpy(fb + AD_TOP * SCREEN_W, cv, SCREEN_W * CH * 2);
        gfx_rect(0, 0, SCREEN_W, AD_TOP, C_HEADER);
        for (int i = 0; i < 8; i++)
        {
            int bx = 6 + i * 20;
            if (i == col) gfx_round_rect(bx - 2, 1, 20, 20, 6, C_WHITE);
            gfx_round_rect(bx, 3, 16, 16, 5, HEX(AD_COL[i]));
        }
        char t[40];
        snprintf(t, sizeof(t), "%s  size %d", pen ? "PEN" : "move", size);
        gfx_text(172, 4, t, F_BOLD_S, pen ? C_ACCENT : C_MUTED, 0);
        gfx_ring((int)x, (int)y + AD_TOP, size + 3, 2, pen ? C_WHITE : C_MUTED);
        if (millis() < msg_until)
        {
            int w = gfx_text_width(msg, F_SMALL) + 20;
            gfx_round_rect(SCREEN_W / 2 - w / 2, 204, w, 22, 11, HEX(0x000000));
            gfx_text_center(SCREEN_W / 2, 207, msg, F_SMALL, C_WHITE);
        }
        else gfx_text_center(SCREEN_W / 2, 226, "1-8 color  0 eraser  A/B size  C clear  D save", F_SMALL, HEX(0x5A6A80));
        game_frame();
        vTaskDelay(pdMS_TO_TICKS(12));
    }
    if (sensor) mpu_off();
    hub_pointer_mode(old_mode);
    free(cv);
}

// ================================================================== Sensor Lab
static void bar(int x, int y, int w, int v, int range, uint16_t c)   // a bar from the middle: v in -range..range
{
    gfx_round_rect(x, y, w, 8, 4, HEX(0x1E2A3C));
    int m = x + w / 2, len = v * (w / 2) / range;
    if (len > w / 2) len = w / 2;
    if (len < -w / 2) len = -w / 2;
    if (len >= 0) gfx_rect(m, y + 1, len + 1, 6, c);
    else gfx_rect(m + len, y + 1, -len, 6, c);
    gfx_rect(m, y - 1, 1, 10, C_MUTED);
}

void app_sensorlab(void)
{
    int old_mode = hub_pointer_get();
    hub_pointer_mode(HUB_MODE_STICK);       // the stick's real numbers (no mouse arrow while this is open)
    int tx0 = -1, ty0 = -1;
    while (1)
    {
        input_event_t ev = game_input();
        if (ev == EV_SELECT_LONG || ev == EV_EXIT || ev == EV_STOP) break;
        hub_input_t in;
        bool live = hub_input(&in);
        const hub_info_t *hi = hub_info();
        gfx_clear(C_BG);
        gfx_rect(0, 0, SCREEN_W, 22, C_HEADER);
        gfx_text(8, 3, "Sensor Lab", F_BOLD_S, C_WHITE, 0);
        char t[64];
        snprintf(t, sizeof(t), live ? "hub: %s" : "hub: no answer", hi ? hi->name : "-");
        gfx_text(SCREEN_W - 8 - gfx_text_width(t, F_SMALL), 5, t, F_SMALL, live ? C_GREEN : C_RED, 0);

        // joystick box
        gfx_text(8, 28, "Joystick", F_BOLD_S, C_ACCENT, 0);
        gfx_round_rect(8, 46, 84, 84, 10, HEX(0x1E2A3C));
        int jx = live ? in.joy_x : 2048, jy = live ? in.joy_y : 2048;
        gfx_circle(8 + 42 + (jx - 2048) * 38 / 2048, 46 + 42 + (jy - 2048) * 38 / 2048, 6, in.joy_sw ? C_ORANGE : C_ACCENT);
        snprintf(t, sizeof(t), "x %d  y %d", jx, jy);
        gfx_text(8, 134, t, F_SMALL, C_MUTED, 0);
        gfx_text(8, 148, in.joy_sw && live ? "click: DOWN" : "click: up", F_SMALL, in.joy_sw && live ? C_ORANGE : C_MUTED, 0);

        // keypad
        gfx_text(104, 28, "Keypad", F_BOLD_S, C_ACCENT, 0);
        uint32_t k = pad_keys();
        for (int i = 0; i < 16; i++)
        {
            int x = 104 + (i % 4) * 20, y = 46 + (i / 4) * 21;
            gfx_round_rect(x, y, 18, 19, 5, k >> i & 1 ? C_ACCENT : HEX(0x1E2A3C));
            char c[2] = {PAD_CHARS[i], 0};
            gfx_text_center(x + 9, y + 3, c, F_SMALL, k >> i & 1 ? HEX(0x101010) : C_MUTED);
        }

        // touch
        gfx_text(104, 134, "Touch", F_BOLD_S, C_ACCENT, 0);
        int px, py;
        bool down = touch_read(&px, &py);
        if (down) { tx0 = px; ty0 = py; }
        if (down) snprintf(t, sizeof(t), "%d, %d  (raw %d,%d)", px, py, in.touch_rx, in.touch_ry);
        else snprintf(t, sizeof(t), tx0 >= 0 ? "last %d, %d" : "touch the screen", tx0, ty0);
        gfx_text(104, 150, t, F_SMALL, down ? C_WHITE : C_MUTED, 0);
        if (tx0 >= 0) gfx_ring(tx0, ty0, 6, 2, down ? C_YELLOW : C_MUTED);

        // motion sensor
        gfx_text(196, 28, "Motion", F_BOLD_S, C_ACCENT, 0);
        int16_t a[3] = {0}, g[3] = {0};
        bool m = hub_mpu(a, g);
        static const char *const ax[3] = {"x", "y", "z"};
        for (int i = 0; i < 3; i++)
        {
            gfx_text(196, 48 + i * 16, ax[i], F_SMALL, C_MUTED, 0);
            bar(208, 52 + i * 16, 104, m ? a[i] : 0, 16384, C_BLUE);
        }
        for (int i = 0; i < 3; i++)
        {
            gfx_text(196, 100 + i * 16, ax[i], F_SMALL, C_MUTED, 0);
            bar(208, 104 + i * 16, 104, m ? g[i] : 0, 8000, C_PINK);
        }
        gfx_text(196, 148, m ? "blue = tilt, pink = spin" : "no motion sensor", F_SMALL, m ? C_MUTED : C_RED, 0);

        // the link
        gfx_round_rect(8, 172, SCREEN_W - 16, 60, 10, C_CARD);
        snprintf(t, sizeof(t), "Link %lu baud, P4 hears on GPIO%d", (unsigned long)hub_baud(), hub_rx_pin());
        gfx_text(16, 178, t, F_SMALL, C_WHITE, 0);
        snprintf(t, sizeof(t), "hub up %lu min, %lu broken messages", hi ? (unsigned long)hi->uptime_s / 60 : 0UL, (unsigned long)hub_bad_frames());
        gfx_text(16, 194, t, F_SMALL, C_MUTED, 0);
        snprintf(t, sizeof(t), "screen %s  touch %s  camera %s", hi && hi->lcd_ok ? "OK" : "-", hi && hi->touch_ok ? "OK" : "-",
                 hi && hi->cam_ok ? hi->cam_name : "-");
        gfx_text(16, 210, t, F_SMALL, C_MUTED, 0);
        game_frame();
        vTaskDelay(pdMS_TO_TICKS(30));
    }
    hub_pointer_mode(old_mode);
}
