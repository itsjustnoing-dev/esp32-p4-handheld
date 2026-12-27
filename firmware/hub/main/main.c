// ESP32-S3-CAM "hub" (wiring v6): the screen, the touch, the joystick (a mouse cursor), the motion sensor and the camera.
// The ESP32-P4-NANO is the brain: it runs every app and sends the pictures; this board shows them and sends back
// what it measures. The format of every message is in common/hub_proto.h.
//
//   screen ILI9341   CS 47  DC 48  MOSI 21  SCK 14  MISO 38  light 41 (PWM)   RESET on 3V3 (so: a software reset)
//   touch XPT2046    CS 39 (shares SCK / MOSI / MISO)                       T_IRQ not used
//   joystick         X = GPIO1 (ADC1 ch0)  Y = GPIO2 (ADC1 ch1)  click = GPIO40
//   MPU-6050         SDA 42  SCL 3
//   camera           the board's own pins (4..18 without 14)
//   link to the P4   TX 43   RX 44 (also listens on 46)        the log goes over the USB port (USB Serial/JTAG)
//
// Without the P4 it shows a check screen: what is connected, live.
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/uart.h"
#include "driver/ledc.h"
#include "driver/i2c_master.h"
#include "driver/usb_serial_jtag.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_camera.h"
#include "esp_jpeg_dec.h"
#include "hub_proto.h"
#include "link_proto.h"
#include "q16.h"
#include "font.h"

static const char *TAG = "hub";
#define BUILD_DATE 20261226

// ---------------------------------------------------------------- pins
// the screen's wires: the plan (wiring v6), or the combination the wire test ("scan") found, kept in NVS hub/pins
static int pin_sck = 14, pin_mosi = 21, pin_miso = 38, pin_cs = 47, pin_dc = 48;
static uint8_t pins_combo = 1;            // 1..12, see combos[]
#define PIN_SCK    pin_sck
#define PIN_MOSI   pin_mosi
#define PIN_MISO   pin_miso
#define PIN_LCD_CS pin_cs
#define PIN_LCD_DC pin_dc
static const uint8_t combos[12][5] = {    // SCK, SDI(MOSI), SDO(MISO), CS, DC
    {14, 21, 38, 47, 48}, {14, 38, 21, 47, 48}, {21, 14, 38, 47, 48}, {21, 38, 14, 47, 48}, {38, 14, 21, 47, 48}, {38, 21, 14, 47, 48},
    {14, 21, 38, 48, 47}, {14, 38, 21, 48, 47}, {21, 14, 38, 48, 47}, {21, 38, 14, 48, 47}, {38, 14, 21, 48, 47}, {38, 21, 14, 48, 47}};
static void combo_apply(int n)
{
    if (n < 1 || n > 12) n = 1;
    pins_combo = n;
    const uint8_t *c = combos[n - 1];
    pin_sck = c[0]; pin_mosi = c[1]; pin_miso = c[2]; pin_cs = c[3]; pin_dc = c[4];
}
#define PIN_BL    41
#define PIN_TP_CS 39
#define PIN_JOY_SW 40
#define JOY_CH_X  ADC_CHANNEL_0     // GPIO1
#define JOY_CH_Y  ADC_CHANNEL_1     // GPIO2
#define PIN_SDA   42
#define PIN_SCL   3
#define PIN_TX    43
#define PIN_RX    44
#define PIN_RX_ALT 46
#define U_MAIN    UART_NUM_1
#define U_ALT     UART_NUM_2

#define LCD_HZ    (20 * 1000 * 1000)    // long jumper wires: 20 MHz is safe (USB command "s<MHz>" tries others)
#define DMA_PX    (320 * 24)

// ---------------------------------------------------------------- state
static spi_device_handle_t lcd, tp;
static uint16_t *shadow;           // what is on the screen, in the current rotation (W x H)
static uint16_t *jpg_out;          // decoded JPEGs
static uint16_t *dmab[2];
static int W = 320, H = 240;
static uint8_t madctl = 0xA8;
static uint8_t scr_fix;
static uint8_t i2c_swap;           // 1 = the motion sensor answered with SDA/SCL the other way round (remembered)            // saved correction for the screen direction (XOR on MADCTL), set in the hub's "Turn" test
static bool lcd_ok, touch_ok, mpu_ok, cam_ok, joy_ok;
static hub_show_t show = {.rotation = 0, .backlight = 80, .pointer = HUB_PTR_CURSOR, .cursor_speed = 5, .touch_on = 1, .cursor_x = -1, .cursor_y = -1};
static volatile bool p4_seen;      // the P4 sent something valid
static volatile int64_t p4_last;   // when
static volatile uint32_t frames_bad;
static uart_port_t rx_port = U_MAIN;
static volatile int rx_pin_used;   // 44 or 46 once known
static uint32_t baud = HUB_BAUD_START;
static SemaphoreHandle_t tx_lock;
static hub_input_t in;             // being filled by the screen task + the MPU task
static portMUX_TYPE in_mux = portMUX_INITIALIZER_UNLOCKED;
static char cam_name[12] = "-";

typedef struct { uint8_t type, seq; uint16_t len; uint8_t *data; } msg_t;
static QueueHandle_t screen_q, cam_q, free_q;
#define POOL 4

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

// ---------------------------------------------------------------- sending to the P4
static void send_frame(uint8_t type, uint8_t seq, const void *data, int len)
{
    uint8_t hdr[HUB_HDR] = {HUB_SYNC0, HUB_SYNC1, type, seq, (uint8_t)len, (uint8_t)(len >> 8)};
    uint32_t crc = esp_rom_crc32_le(0, hdr + 2, 4);
    if (len) crc = esp_rom_crc32_le(crc, data, len);
    xSemaphoreTake(tx_lock, portMAX_DELAY);
    uart_write_bytes(U_MAIN, hdr, HUB_HDR);
    if (len) uart_write_bytes(U_MAIN, data, len);
    uart_write_bytes(U_MAIN, &crc, 4);
    xSemaphoreGive(tx_lock);
}

static void hub_log(const char *fmt, ...)
{
    char b[160];
    va_list va;
    va_start(va, fmt);
    int n = vsnprintf(b, sizeof(b), fmt, va);
    va_end(va);
    ESP_LOGI(TAG, "%s", b);
    if (p4_seen) send_frame(HUB_LOG, 0, b, n < (int)sizeof(b) ? n : (int)sizeof(b) - 1);
}

// ---------------------------------------------------------------- the screen
static void IRAM_ATTR pre_cb(spi_transaction_t *t) { gpio_set_level(PIN_LCD_DC, (int)t->user); }

static void lcd_cmd(uint8_t c, const uint8_t *d, int n)
{
    spi_transaction_t t = {.length = 8, .tx_buffer = &c, .user = (void *)0};
    spi_device_polling_transmit(lcd, &t);
    if (n > 0)
    {
        spi_transaction_t t2 = {.length = n * 8, .tx_buffer = d, .user = (void *)1};
        spi_device_polling_transmit(lcd, &t2);
    }
}
#define CMD(c, ...) do { const uint8_t _d[] = {0, ##__VA_ARGS__}; lcd_cmd(c, _d + 1, sizeof(_d) - 1); } while (0)

static void lcd_setup(void)
{
    CMD(0x01);                                  // software reset (the RESET pin is tied to 3V3)
    vTaskDelay(pdMS_TO_TICKS(150));
    CMD(0x01);                                  // (twice: the first one may come while the screen still wakes up)
    vTaskDelay(pdMS_TO_TICKS(150));
    CMD(0x28);                                  // display off while it is set up
    CMD(0x3A, 0x55);
    CMD(0xCF, 0x00, 0xC3, 0x30);
    CMD(0xED, 0x64, 0x03, 0x12, 0x81);
    CMD(0xE8, 0x85, 0x00, 0x78);
    CMD(0xCB, 0x39, 0x2C, 0x00, 0x34, 0x02);
    CMD(0xF7, 0x20);
    CMD(0xEA, 0x00, 0x00);
    CMD(0xC0, 0x1B);
    CMD(0xC1, 0x12);
    CMD(0xC5, 0x32, 0x3C);
    CMD(0xC7, 0x91);
    CMD(0x36, madctl);
    CMD(0xB1, 0x00, 0x10);
    CMD(0xB6, 0x0A, 0xA2);
    CMD(0xF6, 0x01, 0x30);
    CMD(0xF2, 0x00);
    CMD(0x26, 0x01);
    CMD(0xE0, 0x0F, 0x31, 0x2B, 0x0C, 0x0E, 0x08, 0x4E, 0xF1, 0x37, 0x07, 0x10, 0x03, 0x0E, 0x09, 0x00);
    CMD(0xE1, 0x00, 0x0E, 0x14, 0x03, 0x11, 0x07, 0x31, 0xC1, 0x48, 0x08, 0x0F, 0x0C, 0x31, 0x36, 0x0F);
    CMD(0x11);
    vTaskDelay(pdMS_TO_TICKS(120));
    CMD(0x29);
}

static void backlight(int pct)
{
    static bool ready;
    if (!ready)
    {
        ledc_timer_config_t t = {.speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT, .timer_num = LEDC_TIMER_2,
                                 .freq_hz = 19531, .clk_cfg = LEDC_USE_XTAL_CLK};
        if (ledc_timer_config(&t) != ESP_OK) { t.clk_cfg = LEDC_AUTO_CLK; t.freq_hz = 20000; ledc_timer_config(&t); }
        ledc_channel_config_t c = {.gpio_num = PIN_BL, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_3, .timer_sel = LEDC_TIMER_2, .duty = 0};
        ledc_channel_config(&c);
        ready = true;
    }
    if (pct < 0) pct = 0;
    if (pct >= 100) { ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, 1); return; }   // steady on: nothing can flicker
    int duty = pct * pct * 1024 / 10000;
    if (pct && duty < 12) duty = 12;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3);
}

// ---- the cursor: drawn on top of every piece of picture that goes to the screen
static const char *const ARROW[] = {
    "X...........", "XX..........", "XOX.........", "XOOX........", "XOOOX.......", "XOOOOX......",
    "XOOOOOX.....", "XOOOOOOX....", "XOOOOOOOX...", "XOOOOOOOOX..", "XOOOOOOOOOX.", "XOOOOOXXXXXX",
    "XOOXOOX.....", "XOX.XOOX....", "XX..XOOX....", "X....XOOX...", ".....XOOX...", "......XX....",
};
static const char *const DOT[] = {
    "...XXXXX....", "..XOOOOOX...", ".XOOOOOOOX..", "XOOOOOOOOOX.", "XOOOOOOOOOX.", "XOOOOOOOOOX.",
    "XOOOOOOOOOX.", "XOOOOOOOOOX.", ".XOOOOOOOX..", "..XOOOOOX...", "...XXXXX....",
};
#define CUR_W 12
#define CUR_H 18
static volatile int cur_x = 160, cur_y = 120;   // tip of the arrow
static bool cur_vis;
static float cur_fx = 160, cur_fy = 120;

static const char *cur_row(int r)
{
    if (show.cursor_style == 1) return r < 11 ? DOT[r] : NULL;
    return r < CUR_H ? ARROW[r] : NULL;
}
static int cur_ox(void) { return show.cursor_style == 1 ? -5 : 0; }
static int cur_oy(void) { return show.cursor_style == 1 ? -5 : 0; }

static inline void compose_cursor(uint16_t *dst, int x, int y, int w)
{
    if (!cur_vis) return;
    int cx = cur_x + cur_ox(), cy = cur_y + cur_oy();
    if (y < cy || y >= cy + CUR_H || x + w <= cx || x >= cx + CUR_W) return;
    const char *row = cur_row(y - cy);
    if (!row) return;
    for (int i = 0; i < CUR_W; i++)
    {
        int sx = cx + i;
        if (sx < x || sx >= x + w) continue;
        char c = row[i];
        if (c == 'X') dst[sx - x] = 0x0000;
        else if (c == 'O') dst[sx - x] = 0xFFFF;
    }
}

// sends a part of the shadow picture to the screen (with the cursor on top)
static void push(int x, int y, int w, int h)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > W) w = W - x;
    if (y + h > H) h = H - y;
    if (w <= 0 || h <= 0 || !lcd_ok) return;
    uint8_t ca[4] = {x >> 8, x, (x + w - 1) >> 8, x + w - 1}, ra[4] = {y >> 8, y, (y + h - 1) >> 8, y + h - 1};
    lcd_cmd(0x2A, ca, 4);
    lcd_cmd(0x2B, ra, 4);
    lcd_cmd(0x2C, NULL, 0);
    static spi_transaction_t tr[2];
    int rows_per = DMA_PX / w, pend = 0, b = 0;
    for (int r = 0; r < h; r += rows_per)
    {
        int n = h - r < rows_per ? h - r : rows_per;
        if (pend == 2)
        {
            spi_transaction_t *done;
            spi_device_get_trans_result(lcd, &done, portMAX_DELAY);
            pend--;
        }
        uint16_t *d = dmab[b];
        for (int k = 0; k < n; k++)
        {
            memcpy(d + k * w, shadow + (size_t)(y + r + k) * W + x, w * 2);
            compose_cursor(d + k * w, x, y + r + k, w);
        }
        memset(&tr[b], 0, sizeof(tr[b]));
        tr[b].length = n * w * 16;
        tr[b].tx_buffer = d;
        tr[b].user = (void *)1;
        spi_device_queue_trans(lcd, &tr[b], portMAX_DELAY);
        pend++;
        b ^= 1;
    }
    while (pend--)
    {
        spi_transaction_t *done;
        spi_device_get_trans_result(lcd, &done, portMAX_DELAY);
    }
}

static void cursor_move(int nx, int ny, bool vis)
{
    int ox = cur_x + cur_ox(), oy = cur_y + cur_oy();
    bool was = cur_vis;
    cur_x = nx;
    cur_y = ny;
    cur_vis = vis;
    int x = cur_x + cur_ox(), y = cur_y + cur_oy();
    // a small step: one push that covers the old and the new place (no flicker, half the work)
    if (was && vis && abs(x - ox) < CUR_W * 2 && abs(y - oy) < CUR_H * 2)
    {
        int x0 = x < ox ? x : ox, y0 = y < oy ? y : oy;
        int x1 = (x > ox ? x : ox) + CUR_W, y1 = (y > oy ? y : oy) + CUR_H;
        push(x0, y0, x1 - x0, y1 - y0);
        return;
    }
    if (was) push(ox, oy, CUR_W, CUR_H);
    if (vis) push(x, y, CUR_W, CUR_H);
}

static void set_rotation(int r)
{
    static const uint8_t m[4] = {0xA8, 0xC8, 0x08, 0x68};   // this screen = the old one turned half around (photo 2026-12-26: 0xE8 was mirrored top-bottom)
    show.rotation = r & 3;
    madctl = m[show.rotation];
    if (show.rsv) madctl = show.rsv;            // the P4 can say the exact value (screen turned half around: SYS_FLIP)
    madctl ^= scr_fix;
    W = (show.rotation == 1 || show.rotation == 2) ? 240 : 320;
    H = 560 - W;
    CMD(0x36, madctl);
    if (cur_x >= W) cur_x = W - 1;
    if (cur_y >= H) cur_y = H - 1;
    cur_fx = cur_x;
    cur_fy = cur_y;
}

// ---- little drawing for the hub's own screens (only while the P4 doesn't send pictures)
static void fill(int x, int y, int w, int h, uint16_t c)
{
    for (int j = y; j < y + h; j++)
        for (int i = x; i < x + w; i++)
            if (i >= 0 && i < W && j >= 0 && j < H) shadow[j * W + i] = c;
}
#define RGB(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))
static inline uint16_t sw16(uint16_t c) { return (c >> 8) | (c << 8); }
static const font_glyph_t *glyph(const font_t *f, uint32_t c)
{
    const uint8_t *p = f->data;
    for (size_t i = 0; i < f->chars; i++)
    {
        const font_glyph_t *g = (const font_glyph_t *)p;
        if (g->code == c) return g;
        p += sizeof(font_glyph_t) + (g->width * g->height + 1) / 2;
    }
    return NULL;
}
static int text(int x, int y, const char *s, const font_t *f, uint16_t color)
{
    uint16_t fg = color;
    int fr = fg >> 11, fgc = (fg >> 5) & 63, fb = fg & 31;
    for (; *s; s++)
    {
        const font_glyph_t *g = glyph(f, (uint8_t)*s);
        if (!g) { x += f->width / 2; continue; }
        for (int j = 0; j < g->height; j++)
            for (int i = 0; i < g->width; i++)
            {
                int k = j * g->width + i, a = (g->data[k >> 1] >> ((k & 1) ? 0 : 4)) & 15;
                int px = x + g->xOffset + i, py = y + g->yOffset + j;
                if (!a || px < 0 || px >= W || py < 0 || py >= H) continue;
                uint16_t bg = sw16(shadow[py * W + px]);
                int br = bg >> 11, bgc = (bg >> 5) & 63, bb = bg & 31;
                uint16_t c = ((br + (fr - br) * a / 15) << 11) | ((bgc + (fgc - bgc) * a / 15) << 5) | (bb + (fb - bb) * a / 15);
                shadow[py * W + px] = sw16(c);
            }
        x += g->xDelta;
    }
    return x;
}

static char p4_text[200];
static char last_reset[40] = "";

// ---- the test screen: whole colors, then bars + what the screen is set to (shown at every start)
static int lcd_mhz = LCD_HZ / 1000000, lcd_drive = 2;
static volatile int req_mhz, req_madctl = -1, req_drive = -1;
static volatile bool req_test, req_init, req_scan;
static volatile int req_menu;
static volatile bool req_fix;          // f1..f4 came: set the look and save it          // a hub test asked for over USB (1..6)
static void test_screen(void)
{
    static const uint8_t cols[5][3] = {{255, 0, 0}, {0, 255, 0}, {0, 0, 255}, {255, 255, 255}, {0, 0, 0}};
    static const char *const names[5] = {"red", "green", "blue", "white", "black"};
    for (int i = 0; i < 5; i++)
    {
        fill(0, 0, W, H, sw16(RGB(cols[i][0], cols[i][1], cols[i][2])));
        push(0, 0, W, H);
        ESP_LOGI(TAG, "test screen: all %s", names[i]);
        vTaskDelay(pdMS_TO_TICKS(450));
    }
    static const uint8_t bars[8][3] = {{255, 255, 255}, {255, 255, 0}, {0, 255, 255}, {0, 255, 0}, {255, 0, 255}, {255, 0, 0}, {0, 0, 255}, {0, 0, 0}};
    for (int i = 0; i < 8; i++) fill(i * W / 8, 0, W / 8 + 1, H * 2 / 3, sw16(RGB(bars[i][0], bars[i][1], bars[i][2])));
    for (int x = 0; x < W; x++) fill(x, H * 2 / 3, 1, H / 3, sw16(RGB(x * 255 / W, x * 255 / W, x * 255 / W)));
    fill(0, H / 2 - 22, W, 44, sw16(RGB(0, 0, 0)));
    char b[64];
    text(10, H / 2 - 18, "SCREEN TEST", &font_bold, RGB(255, 255, 255));
    snprintf(b, sizeof(b), "%d MHz   MADCTL %02X   drive %d", lcd_mhz, madctl, lcd_drive);
    text(150, H / 2 - 12, b, &font_small, RGB(255, 220, 120));
    push(0, 0, W, H);
    ESP_LOGI(TAG, "test screen: color bars (%d MHz, MADCTL %02X, drive %d)", lcd_mhz, madctl, lcd_drive);
    vTaskDelay(pdMS_TO_TICKS(1800));
}

// commands over the S3's USB cable (for testing): t = test screen, i = set the screen up again,
// s20 = 20 MHz, m68 = MADCTL 0x68, d3 = wire drive strength 0..3
static void console_task(void *arg)
{
    char line[32];
    int n = 0;
    while (1)
    {
        uint8_t c;
        if (usb_serial_jtag_read_bytes(&c, 1, pdMS_TO_TICKS(100)) != 1) continue;
        if (c != '\r' && c != '\n') { if (n < (int)sizeof(line) - 1) line[n++] = c; continue; }
        line[n] = 0;
        n = 0;
        if (!line[0]) continue;
        int v = atoi(line + 1);
        static const char *const words[] = {"colors", "touch", "stick", "tilt", "camera", "turn", "pick"};
        int w = -1;
        for (int k = 0; k < 7; k++) if (!strcmp(line, words[k])) w = k;
        if (line[0] == 'f' && line[1] >= '1' && line[1] <= '4' && !line[2])   // f1..f4: keep that look
        {
            static const uint8_t lk[4] = {0x00, 0x40, 0x80, 0xC0};
            scr_fix = lk[line[1] - '1'];
            req_fix = true;
        }
        if (!strcmp(line, "scan")) { req_scan = true; printf("hub: command 'scan'\n"); continue; }
        if (!strcmp(line, "blink"))             // backlight off/on 6 times: is the LED wire on GPIO41?
        {
            printf("hub: blinking the backlight (GPIO%d)\n", PIN_BL);
            for (int k = 0; k < 6; k++) { backlight(0); vTaskDelay(pdMS_TO_TICKS(700)); backlight(100); vTaskDelay(pdMS_TO_TICKS(700)); }
            backlight(show.backlight);
            continue;
        }
        if (!strncmp(line, "pins", 4) && v >= 0)
        {
            int c = atoi(line + 4);
            nvs_handle_t h;
            if (c >= 1 && c <= 12 && nvs_open("hub", NVS_READWRITE, &h) == ESP_OK)
            {
                nvs_set_u8(h, "pins", (uint8_t)c);
                nvs_commit(h);
                nvs_close(h);
                printf("hub: screen wires = combination %d, restarting\n", c);
                vTaskDelay(pdMS_TO_TICKS(100));
                esp_restart();
            }
            continue;
        }
        if (w >= 0) req_menu = w + 1;
        else if (line[0] == 't') req_test = true;
        else if (line[0] == 'i') { req_init = true; req_test = true; }
        else if (line[0] == 's' && v >= 1 && v <= 80) { req_mhz = v; req_test = true; }
        else if (line[0] == 'm') { req_madctl = (int)strtol(line + 1, NULL, 16) & 255; req_test = true; }
        else if (line[0] == 'd' && v >= 0 && v <= 3) { req_drive = v; req_test = true; }
        printf("hub: command '%s'\n", line);
    }
}
// the SPI bus of the screen + touch on the current pins (pin_sck ...)
static bool bus_start(int hz)
{
    gpio_reset_pin(pin_dc);
    gpio_set_direction(pin_dc, GPIO_MODE_OUTPUT);
    gpio_set_direction(PIN_TP_CS, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_TP_CS, 1);
    spi_bus_config_t bus = {.sclk_io_num = pin_sck, .mosi_io_num = pin_mosi, .miso_io_num = pin_miso, .quadwp_io_num = -1, .quadhd_io_num = -1,
                            .max_transfer_sz = DMA_PX * 2};
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
    spi_device_interface_config_t dl = {.clock_speed_hz = hz, .mode = 0, .spics_io_num = pin_cs, .queue_size = 4, .pre_cb = pre_cb,
                                        .flags = SPI_DEVICE_NO_DUMMY};
    spi_bus_add_device(SPI2_HOST, &dl, &lcd);
    spi_device_interface_config_t dt = {.clock_speed_hz = 1500000, .mode = 0, .spics_io_num = PIN_TP_CS, .queue_size = 1};
    bool t = spi_bus_add_device(SPI2_HOST, &dt, &tp) == ESP_OK;
    gpio_set_drive_capability(pin_sck, lcd_drive);
    gpio_set_drive_capability(pin_mosi, lcd_drive);
    gpio_set_drive_capability(pin_cs, lcd_drive);
    gpio_set_drive_capability(pin_dc, lcd_drive);
    return t;
}
static void bus_stop(void)
{
    spi_bus_remove_device(lcd);
    spi_bus_remove_device(tp);
    spi_bus_free(SPI2_HOST);
    const int p[5] = {pin_sck, pin_mosi, pin_miso, pin_cs, pin_dc};
    for (int i = 0; i < 5; i++) gpio_reset_pin(p[i]);
}

// a big number from blocks (3x5 digits), for the wire test
static void big_number(int n, uint16_t color)
{
    static const uint16_t dig[10] = {075557, 022227, 071747, 071717, 055711, 074717, 074757, 071111, 075757, 075717};
    char s[4];
    int len = snprintf(s, sizeof(s), "%d", n), k = 22, dw = 3 * k, gap = k;
    int x0 = (W - (len * dw + (len - 1) * gap)) / 2, y0 = (H - 5 * k) / 2 + 12;
    for (int i = 0; i < len; i++)
    {
        uint16_t g = dig[s[i] - '0'];
        for (int r = 0; r < 5; r++)
            for (int c = 0; c < 3; c++)
                if (g & (1 << (14 - (r * 3 + c)))) fill(x0 + i * (dw + gap) + c * k, y0 + r * k, k, k, color);
    }
}

// the wire test: every way the 5 screen wires could be swapped. Each try draws its own big number;
// the number you can see tells which wire is where. "pins<N>" keeps that one.
static void wire_scan(void)
{
    static const uint8_t bg[6][3] = {{160, 0, 0}, {0, 110, 0}, {0, 0, 170}, {130, 0, 130}, {0, 100, 110}, {120, 80, 0}};
    int keep = pins_combo, keep_drive = lcd_drive;
    memcpy(jpg_out, shadow, 320 * 240 * 2);
    lcd_drive = 3;
    for (int i = 1; i <= 12; i++)
    {
        bus_stop();
        combo_apply(i);
        bus_start(8000000);
        lcd_setup();
        fill(0, 0, W, H, sw16(RGB(bg[(i - 1) % 6][0], bg[(i - 1) % 6][1], bg[(i - 1) % 6][2])));
        text(10, 8, "WIRE TEST - which number do you see?", &font_small, RGB(255, 255, 255));
        big_number(i, sw16(RGB(255, 255, 255)));
        push(0, 0, W, H);
        ESP_LOGI(TAG, "wire test %d: SCK %d  SDI %d  SDO %d  CS %d  DC %d", i, pin_sck, pin_mosi, pin_miso, pin_cs, pin_dc);
        vTaskDelay(pdMS_TO_TICKS(4000));
    }
    bus_stop();
    lcd_drive = keep_drive;
    combo_apply(keep);
    bus_start(lcd_mhz * 1000000);
    lcd_setup();
    memcpy(shadow, jpg_out, 320 * 240 * 2);
    push(0, 0, W, H);
    ESP_LOGI(TAG, "wire test done: back to combination %d", keep);
}

static void screen_requests(void)
{
    if (req_scan) { req_scan = false; wire_scan(); }
    if (req_mhz)
    {
        spi_bus_remove_device(lcd);
        spi_device_interface_config_t dl = {.clock_speed_hz = req_mhz * 1000000, .mode = 0, .spics_io_num = PIN_LCD_CS, .queue_size = 4,
                                            .pre_cb = pre_cb, .flags = SPI_DEVICE_NO_DUMMY};
        spi_bus_add_device(SPI2_HOST, &dl, &lcd);
        lcd_mhz = req_mhz;
        req_mhz = 0;
        req_init = true;
    }
    if (req_drive >= 0)
    {
        lcd_drive = req_drive;
        gpio_set_drive_capability(PIN_SCK, lcd_drive);
        gpio_set_drive_capability(PIN_MOSI, lcd_drive);
        gpio_set_drive_capability(PIN_LCD_CS, lcd_drive);
        gpio_set_drive_capability(PIN_LCD_DC, lcd_drive);
        req_drive = -1;
        req_init = true;
    }
    if (req_madctl >= 0) { madctl = req_madctl; show.rsv = madctl; req_madctl = -1; req_init = true; }
    if (req_init) { lcd_setup(); req_init = false; }
    if (req_test)
    {
        req_test = false;
        memcpy(jpg_out, shadow, 320 * 240 * 2);  // keep the P4's picture, put it back after the test
        test_screen();
        memcpy(shadow, jpg_out, 320 * 240 * 2);
        push(0, 0, W, H);
    }
}

// ---------------------------------------------------------------- touch + joystick
static int tp_read(uint8_t cmd)
{
    uint8_t tx[3] = {cmd, 0, 0}, rx[3] = {0};
    spi_transaction_t t = {.length = 24, .tx_buffer = tx, .rx_buffer = rx};
    if (spi_device_polling_transmit(tp, &t) != ESP_OK) return 0;
    return ((rx[1] << 8) | rx[2]) >> 3;
}
static int icmp(const void *a, const void *b) { return *(const int *)a - *(const int *)b; }
// the careful reading (the same as the old common/touchcore.h): pressure check, 9 readings, middle 5 averaged
static bool tp_sample(int *rx, int *ry)
{
    int z1 = tp_read(0xB1), z2 = tp_read(0xC1);
    if (z1 < 90 || z1 > 4000 || z2 < z1) { tp_read(0x90); return false; }
    int xs[9], ys[9];
    tp_read(0xD1);
    for (int i = 0; i < 9; i++) xs[i] = tp_read(0xD1);
    tp_read(0x91);
    for (int i = 0; i < 9; i++) ys[i] = tp_read(0x91);
    int z1b = tp_read(0xB1);
    tp_read(0x90);
    if (z1b < 90 || z1b > 4000) return false;
    qsort(xs, 9, sizeof(int), icmp);
    qsort(ys, 9, sizeof(int), icmp);
    if (xs[6] - xs[2] > 90 || ys[6] - ys[2] > 90) return false;
    int sx = 0, sy = 0;
    for (int i = 2; i <= 6; i++) { sx += xs[i]; sy += ys[i]; }
    sx = (sx + 2) / 5;
    sy = (sy + 2) / 5;
    if (sx < 30 || sx > 4070 || sy < 30 || sy > 4070) return false;
    *rx = sx;
    *ry = sy;
    return true;
}

static adc_oneshot_unit_handle_t adc;
static int joy_cx = 2048, joy_cy = 2048;
static void joy_init(void)
{
    adc_oneshot_unit_init_cfg_t u = {.unit_id = ADC_UNIT_1};
    adc_oneshot_new_unit(&u, &adc);
    adc_oneshot_chan_cfg_t c = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12};
    adc_oneshot_config_channel(adc, JOY_CH_X, &c);
    adc_oneshot_config_channel(adc, JOY_CH_Y, &c);
    gpio_config_t g = {.pin_bit_mask = 1ULL << PIN_JOY_SW, .mode = GPIO_MODE_INPUT, .pull_up_en = 1};
    gpio_config(&g);
    long sx = 0, sy = 0;
    for (int i = 0; i < 32; i++)
    {
        int x = 0, y = 0;
        adc_oneshot_read(adc, JOY_CH_X, &x);
        adc_oneshot_read(adc, JOY_CH_Y, &y);
        sx += x;
        sy += y;
    }
    sx /= 32;
    sy /= 32;
    // a stick that rests near the middle is a stick; a loose wire sits at 0 or 4095
    joy_ok = sx > 1000 && sx < 3100 && sy > 1000 && sy < 3100;
    if (joy_ok) { joy_cx = sx; joy_cy = sy; }
    ESP_LOGI(TAG, "joystick: %s (rests at %ld, %ld)", joy_ok ? "OK" : "not found", sx, sy);
}

// the stick as -1..1 in screen directions (SYS_JOYDIR of the P4: bit 0 swap, bit 1 flip x, bit 2 flip y)
static void joy_dir(int rx, int ry, float *fx, float *fy)
{
    int d = show.joy_flip;
    float x = (rx - joy_cx) / 1900.0f, y = (ry - joy_cy) / 1900.0f;
    if (d & 1) { float t = x; x = y; y = t; }
    if (d & 2) x = -x;
    if (d & 4) y = -y;
    // the screen turned: up on the stick stays up on the screen
    if (show.rotation == 1) { float t = x; x = -y; y = t; }
    else if (show.rotation == 2) { float t = x; x = y; y = -t; }
    else if (show.rotation == 3) { x = -x; y = -y; }
    *fx = x < -1 ? -1 : x > 1 ? 1 : x;
    *fy = y < -1 ? -1 : y > 1 ? 1 : y;
}

static int64_t touch_until;     // the cursor hides for a moment after a finger touched the screen
static volatile bool testing;       // a hub test is on the screen: no cursor
static float vel_x, vel_y;          // the cursor glides: its speed follows the stick softly
static void tick(void)
{
    static int odd, last_tx, last_ty;
    static bool last_t;
    odd ^= 1;
    int rx = 2048, ry = 2048;
    if (joy_ok)
    {
        int sx = 0, sy = 0;
        for (int i = 0; i < 4; i++)               // 4 readings averaged: a calmer cursor
        {
            int a = 0, b = 0;
            adc_oneshot_read(adc, JOY_CH_X, &a);
            adc_oneshot_read(adc, JOY_CH_Y, &b);
            sx += a;
            sy += b;
        }
        rx = sx / 4;
        ry = sy / 4;
    }
    bool sw = gpio_get_level(PIN_JOY_SW) == 0;
    int tx = last_tx, ty = last_ty;
    bool t = last_t;
    if (odd)
    {
        t = touch_ok && show.touch_on && tp_sample(&tx, &ty);
        last_t = t;
        if (t) { last_tx = tx; last_ty = ty; }
    }
    if (t) touch_until = now_ms() + 1500;
    // the cursor
    bool want = show.pointer == HUB_PTR_CURSOR && !testing;
    float fx, fy;
    joy_dir(rx, ry, &fx, &fy);
    float dead = 0.14f, mag = fabsf(fx) > fabsf(fy) ? fabsf(fx) : fabsf(fy);
    float tvx = 0, tvy = 0;                                      // the speed the stick asks for
    if (want && joy_ok && mag > dead)
    {
        float sp = (0.6f + show.cursor_speed * 0.75f) * 0.5f;    // pixels per 5 ms at full push
        float k = (mag - dead) / (1 - dead);
        k = k * k * sp / mag;
        tvx = fx * k;
        tvy = fy * k;
        touch_until = 0;
    }
    vel_x += (tvx - vel_x) * 0.35f;                              // ease in and out: no jumps
    vel_y += (tvy - vel_y) * 0.35f;
    if (fabsf(vel_x) < 0.01f && fabsf(vel_y) < 0.01f) vel_x = vel_y = 0;
    if (want && (vel_x || vel_y))
    {
        cur_fx += vel_x;
        cur_fy += vel_y;
        if (cur_fx < 0) cur_fx = 0;
        if (cur_fy < 0) cur_fy = 0;
        if (cur_fx > W - 1) cur_fx = W - 1;
        if (cur_fy > H - 1) cur_fy = H - 1;
    }
    if (!(want && joy_ok && mag > dead) && mag <= dead * 0.6f && !sw)
    {
        // resting: follow the slow drift of the middle
        joy_cx += (rx - joy_cx) / 64;
        joy_cy += (ry - joy_cy) / 64;
    }
    bool vis = want && now_ms() > touch_until;
    int nx = (int)cur_fx, ny = (int)cur_fy;
    if (vis != cur_vis || nx != cur_x || ny != cur_y) cursor_move(nx, ny, vis);
    portENTER_CRITICAL(&in_mux);
    in.n++;
    in.joy_x = rx;
    in.joy_y = ry;
    in.joy_sw = sw;
    in.touch = t;
    if (t) { in.touch_rx = tx; in.touch_ry = ty; }
    in.cur_x = cur_x;
    in.cur_y = cur_y;
    in.cur_vis = cur_vis;
    in.cur_btn = want && sw;
    // the middle of the stick, so the P4 can work in "joystick" units: rsv carries nothing
    hub_input_t c = in;
    portEXIT_CRITICAL(&in_mux);
    c.joy_x = (uint16_t)(rx - joy_cx + 2048 < 0 ? 0 : rx - joy_cx + 2048 > 4095 ? 4095 : rx - joy_cx + 2048);
    c.joy_y = (uint16_t)(ry - joy_cy + 2048 < 0 ? 0 : ry - joy_cy + 2048 > 4095 ? 4095 : ry - joy_cy + 2048);
    if (!joy_ok) { c.joy_x = c.joy_y = 2048; }
    if (p4_seen && odd) send_frame(HUB_INPUT, 0, &c, sizeof(c));
}

// ---------------------------------------------------------------- the screen task: pictures + touch + cursor
static void free_msg(msg_t *m) { if (m->data) xQueueSend(free_q, &m->data, 0); m->data = NULL; }

static bool draw_rect(const uint8_t *d, int len)
{
    if (len < (int)sizeof(hub_rect_t)) return false;
    hub_rect_t r;
    memcpy(&r, d, sizeof(r));
    const uint8_t *p = d + sizeof(r);
    int n = len - sizeof(r);
    if (r.w == 0 || r.h == 0 || r.x + r.w > W || r.y + r.h > H) return true;   // (old rotation: just skip it)
    switch (r.enc)
    {
    case HUB_ENC_RAW:
        if (n < r.w * r.h * 2) return false;
        for (int j = 0; j < r.h; j++) memcpy(shadow + (r.y + j) * W + r.x, p + j * r.w * 2, r.w * 2);
        break;
    case HUB_ENC_Q16:
        if (q16_decode(p, n, shadow + r.y * W + r.x, W, r.w, r.h) != r.w * r.h) return false;
        break;
    case HUB_ENC_FILL:
    {
        if (n < 2) return false;
        uint16_t c = p[0] | (p[1] << 8);
        for (int j = 0; j < r.h; j++) for (int i = 0; i < r.w; i++) shadow[(r.y + j) * W + r.x + i] = c;
        break;
    }
    case HUB_ENC_JPEG:
    {
        jpeg_dec_config_t cfg = DEFAULT_JPEG_DEC_CONFIG();
        cfg.output_type = JPEG_PIXEL_FORMAT_RGB565_BE;
        jpeg_dec_handle_t h = NULL;
        if (jpeg_dec_open(&cfg, &h) != JPEG_ERR_OK) return false;
        jpeg_dec_io_t io = {.inbuf = (uint8_t *)p, .inbuf_len = n};
        jpeg_dec_header_info_t info;
        bool ok = jpeg_dec_parse_header(h, &io, &info) == JPEG_ERR_OK && info.width == r.w && info.height == r.h;
        if (ok)
        {
            io.outbuf = (uint8_t *)jpg_out;
            ok = jpeg_dec_process(h, &io) == JPEG_ERR_OK;
        }
        jpeg_dec_close(h);
        if (!ok) return false;
        for (int j = 0; j < r.h; j++) memcpy(shadow + (r.y + j) * W + r.x, jpg_out + j * r.w, r.w * 2);
        break;
    }
    default:
        return false;
    }
    push(r.x, r.y, r.w, r.h);
    return true;
}


// ================================================================ the hub's own tests
// While the P4 doesn't send pictures, the hub shows what is connected and 6 buttons:
//   Colors  Touch  Stick  Tilt  Camera  Turn
// Point with the joystick cursor and click, or tap (after the Touch test has learned the screen).
// Over the USB cable: type colors / touch / stick / tilt / camera / turn.
static uint16_t *prev;              // what push_changed() sent last
static bool prev_ok;
static int64_t tick_next;
typedef struct { float a, b, c, d, e, f; } tcal_t;   // screen x = a*rx + b*ry + c,  y = d*rx + e*ry + f
static tcal_t tcal;
static bool tcal_ok;

static void settings_load(void)
{
    nvs_handle_t h;
    if (nvs_open("hub", NVS_READONLY, &h) != ESP_OK) return;
    nvs_get_u8(h, "fix3", &scr_fix);
    nvs_get_u8(h, "i2cswap", &i2c_swap);
    uint8_t pc = 1;
    if (nvs_get_u8(h, "pins", &pc) == ESP_OK) combo_apply(pc);
    size_t n = sizeof(tcal);
    tcal_ok = nvs_get_blob(h, "tcal", &tcal, &n) == ESP_OK && n == sizeof(tcal);
    nvs_close(h);
}
static void settings_save(void)
{
    nvs_handle_t h;
    if (nvs_open("hub", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "fix3", scr_fix);
    nvs_set_u8(h, "i2cswap", i2c_swap);
    if (tcal_ok) nvs_set_blob(h, "tcal", &tcal, sizeof(tcal));
    nvs_commit(h);
    nvs_close(h);
}

// only the bands of 8 rows that changed go to the screen
static void push_changed(void)
{
    if (!prev_ok)
    {
        push(0, 0, W, H);
        memcpy(prev, shadow, (size_t)W * H * 2);
        prev_ok = true;
        return;
    }
    for (int y = 0; y < H;)
    {
        int h = H - y < 8 ? H - y : 8;
        if (!memcmp(shadow + y * W, prev + y * W, (size_t)W * h * 2)) { y += h; continue; }
        int y0 = y;
        while (y < H)
        {
            h = H - y < 8 ? H - y : 8;
            if (!memcmp(shadow + y * W, prev + y * W, (size_t)W * h * 2)) break;
            y += h;
        }
        push(0, y0, W, y - y0);
        memcpy(prev + y0 * W, shadow + y0 * W, (size_t)W * (y - y0) * 2);
    }
}

static hub_input_t get_in(void)
{
    hub_input_t c;
    portENTER_CRITICAL(&in_mux);
    c = in;
    portEXIT_CRITICAL(&in_mux);
    return c;
}
// keeps the inputs fresh while a test runs
static void pump(void)
{
    int64_t t = now_ms();
    if (t >= tick_next)
    {
        tick();
        tick_next += 5;
        if (tick_next < t) tick_next = t + 5;
    }
    vTaskDelay(1);
}
static bool touch_px(int rx, int ry, int *x, int *y)
{
    if (!tcal_ok) return false;
    int sx = (int)(tcal.a * rx + tcal.b * ry + tcal.c), sy = (int)(tcal.d * rx + tcal.e * ry + tcal.f);
    *x = sx < 0 ? 0 : sx >= W ? W - 1 : sx;
    *y = sy < 0 ? 0 : sy >= H ? H - 1 : sy;
    return true;
}
// events for the tests: a click (joystick pushed in) and a tap (finger lifted)
typedef struct { bool sw, touch; int rx, ry; int64_t sw_since; } ev_t;
static ev_t ev;
static bool ev_click(const hub_input_t *c)
{
    bool e = c->joy_sw && !ev.sw;
    if (e) ev.sw_since = now_ms();
    ev.sw = c->joy_sw;
    return e;
}
static bool ev_tap(const hub_input_t *c, int *rx, int *ry)
{
    bool e = !c->touch && ev.touch;
    if (c->touch) { ev.rx = c->touch_rx; ev.ry = c->touch_ry; }
    ev.touch = c->touch;
    if (e) { *rx = ev.rx; *ry = ev.ry; }
    return e;
}
static void ev_reset(void)
{
    hub_input_t c = get_in();
    ev.sw = c.joy_sw;
    ev.touch = c.touch;
}
static uint16_t C(int r, int g, int b) { return sw16(RGB(r, g, b)); }
static void header(const char *title, const char *hint)
{
    fill(0, 0, W, 24, C(28, 34, 58));
    text(8, 4, title, &font_bold, RGB(255, 255, 255));
    if (hint) text(W - 8 - (int)strlen(hint) * 6, 6, hint, &font_small, RGB(170, 180, 210));
}
static void ring(int cx, int cy, int r, uint16_t col)
{
    for (int a = 0; a < 360; a += 2)
    {
        float t = a * 3.14159f / 180;
        fill(cx + (int)(r * cosf(t)), cy + (int)(r * sinf(t)), 2, 2, col);
    }
}
static void disc(int cx, int cy, int r, uint16_t col)
{
    for (int j = -r; j <= r; j++)
    {
        int w = (int)sqrtf((float)(r * r - j * j));
        fill(cx - w, cy + j, w * 2 + 1, 1, col);
    }
}
static void cross(int x, int y, uint16_t col)
{
    fill(x - 12, y, 25, 1, col);
    fill(x, y - 12, 1, 25, col);
    ring(x, y, 7, col);
}

// ---- 1. colors: whole colors + bars, then a grid with the corners named
static void t_colors(void)
{
    test_screen();
    uint16_t bg = C(0, 0, 0), line = C(80, 80, 90);
    fill(0, 0, W, H, bg);
    for (int x = 0; x < W; x += 40) fill(x, 0, 1, H, line);
    for (int y = 0; y < H; y += 40) fill(0, y, W, 1, line);
    fill(0, 0, W, 1, C(255, 255, 255)); fill(0, H - 1, W, 1, C(255, 255, 255));
    fill(0, 0, 1, H, C(255, 255, 255)); fill(W - 1, 0, 1, H, C(255, 255, 255));
    text(4, 4, "TOP LEFT", &font_small, RGB(255, 80, 80));
    text(W - 74, 4, "TOP RIGHT", &font_small, RGB(80, 255, 80));
    text(4, H - 18, "BOTTOM LEFT", &font_small, RGB(80, 160, 255));
    text(W - 92, H - 18, "BOTTOM RIGHT", &font_small, RGB(255, 255, 80));
    text(W / 2 - 70, H / 2 - 20, "Can you read this?", &font_normal, RGB(255, 255, 255));
    text(W / 2 - 92, H / 2 + 4, "If it's mirrored: use the Turn test", &font_small, RGB(200, 200, 200));
    text(W / 2 - 60, H / 2 + 22, "click / tap = back", &font_small, RGB(150, 150, 160));
    prev_ok = false;
    push_changed();
    ev_reset();
    int64_t end = now_ms() + 15000;
    while (now_ms() < end)
    {
        pump();
        hub_input_t c = get_in();
        int a, b;
        if (ev_click(&c) | ev_tap(&c, &a, &b)) break;
    }
}

// ---- 2. touch: 4 targets teach the hub where the finger is, then draw
static bool touch_point(int x, int y, int *rx, int *ry, const char *what)
{
    fill(0, 24, W, H - 24, C(10, 12, 22));
    text(W / 2 - 80, H / 2 - 10, what, &font_normal, RGB(220, 230, 255));
    cross(x, y, C(255, 220, 80));
    push_changed();
    int64_t end = now_ms() + 20000;
    long sx = 0, sy = 0;
    int n = 0;
    while (now_ms() < end)                          // hold the finger still for a moment
    {
        pump();
        hub_input_t c = get_in();
        if (ev_click(&c)) return false;
        if (c.touch) { sx += c.touch_rx; sy += c.touch_ry; n++; }
        else if (n) { sx = sy = 0; n = 0; }
        if (n >= 30) break;
    }
    if (n < 30) return false;
    *rx = sx / n;
    *ry = sy / n;
    disc(x, y, 6, C(80, 255, 120));
    push_changed();
    while (get_in().touch && now_ms() < end) pump();   // wait until the finger is lifted
    ev_reset();
    return true;
}
static void t_touch(void)
{
    if (!touch_ok)
    {
        fill(0, 0, W, H, C(10, 12, 22));
        header("Touch test", NULL);
        text(10, 50, "No touch chip found.", &font_normal, RGB(255, 200, 120));
        text(10, 80, "T_CS -> GPIO39, T_DO (MISO) -> GPIO38,", &font_small, RGB(200, 210, 230));
        text(10, 96, "T_DIN -> GPIO21, T_CLK -> GPIO14", &font_small, RGB(200, 210, 230));
        push_changed();
        for (int64_t e = now_ms() + 5000; now_ms() < e;) pump();
        return;
    }
    const int m = 30;
    const int px[4] = {m, W - m, W - m, m}, py[4] = {m + 10, m + 10, H - m, H - m};
    int rx[4], ry[4];
    fill(0, 0, W, H, C(10, 12, 22));
    header("Touch test", "click = stop");
    static const char *const say[4] = {"Touch the + (top left)", "Touch the + (top right)", "Touch the + (bottom right)", "Touch the + (bottom left)"};
    for (int i = 0; i < 4; i++)
        if (!touch_point(px[i], py[i], &rx[i], &ry[i], say[i])) return;
    // which raw number follows the screen's left-right?
    float dxx = (rx[1] + rx[2] - rx[0] - rx[3]) / 2.0f, dxy = (ry[1] + ry[2] - ry[0] - ry[3]) / 2.0f;
    bool swap = fabsf(dxy) > fabsf(dxx);
    tcal_t k = {0};
    if (!swap)
    {
        float u0 = (rx[0] + rx[3]) / 2.0f, u1 = (rx[1] + rx[2]) / 2.0f, v0 = (ry[0] + ry[1]) / 2.0f, v1 = (ry[2] + ry[3]) / 2.0f;
        k.a = (W - 2 * m) / (u1 - u0); k.c = m - k.a * u0;
        k.e = (py[2] - py[0]) / (v1 - v0); k.f = py[0] - k.e * v0;
    }
    else
    {
        float u0 = (ry[0] + ry[3]) / 2.0f, u1 = (ry[1] + ry[2]) / 2.0f, v0 = (rx[0] + rx[1]) / 2.0f, v1 = (rx[2] + rx[3]) / 2.0f;
        k.b = (W - 2 * m) / (u1 - u0); k.c = m - k.b * u0;
        k.d = (py[2] - py[0]) / (v1 - v0); k.f = py[0] - k.d * v0;
    }
    bool sane = isfinite(k.a + k.b + k.c + k.d + k.e + k.f) && fabsf(swap ? (ry[1] - ry[0]) : (rx[1] - rx[0])) > 300;
    ESP_LOGI(TAG, "touch test: corners raw (%d,%d) (%d,%d) (%d,%d) (%d,%d), axes %s, left-right %s, up-down %s -> %s",
             rx[0], ry[0], rx[1], ry[1], rx[2], ry[2], rx[3], ry[3], swap ? "swapped" : "straight",
             (swap ? k.b : k.a) < 0 ? "reversed" : "normal", (swap ? k.d : k.e) < 0 ? "reversed" : "normal", sane ? "saved" : "NOT saved (too close together)");
    if (sane) { tcal = k; tcal_ok = true; settings_save(); }

    // draw with the finger
    fill(0, 0, W, H, C(250, 250, 245));
    header("Touch: draw!", "click = done");
    push_changed();
    ev_reset();
    int64_t idle = now_ms() + 15000;
    int lx = -1, ly = -1;
    char b[48];
    while (now_ms() < idle)
    {
        pump();
        hub_input_t c = get_in();
        if (ev_click(&c)) break;
        int x, y;
        if (c.touch && touch_px(c.touch_rx, c.touch_ry, &x, &y))
        {
            if (lx >= 0)
            {
                int steps = abs(x - lx) > abs(y - ly) ? abs(x - lx) : abs(y - ly);
                for (int s2 = 0; s2 <= steps; s2++) disc(lx + (x - lx) * s2 / (steps ? steps : 1), ly + (y - ly) * s2 / (steps ? steps : 1), 2, C(30, 60, 200));
            }
            lx = x; ly = y;
            idle = now_ms() + 15000;
            fill(0, H - 16, W, 16, C(230, 230, 225));
            snprintf(b, sizeof(b), "x %d  y %d   (raw %d, %d)", x, y, c.touch_rx, c.touch_ry);
            text(6, H - 15, b, &font_small, RGB(60, 60, 70));
            push_changed();
        }
        else lx = -1;
    }
}

// ---- 3. stick: where it points, its middle, the click
static void t_stick(void)
{
    int lo_x = 4095, hi_x = 0, lo_y = 4095, hi_y = 0, clicks = 0;
    ev_reset();
    int64_t idle = now_ms() + 20000;
    char b[64];
    const int cx = 90, cy = 135, R = 80;
    while (now_ms() < idle)
    {
        pump();
        hub_input_t c = get_in();
        int a, bb;
        if (ev_tap(&c, &a, &bb)) break;
        if (ev_click(&c)) clicks++;
        if (c.joy_sw && now_ms() - ev.sw_since > 1500) break;   // hold the click = back
        int rx = c.joy_x, ry = c.joy_y;
        lo_x = rx < lo_x ? rx : lo_x;
        hi_x = rx > hi_x ? rx : hi_x;
        lo_y = ry < lo_y ? ry : lo_y;
        hi_y = ry > hi_y ? ry : hi_y;
        float fx, fy;
        joy_dir(rx, ry, &fx, &fy);
        if (fabsf(fx) > 0.2f || fabsf(fy) > 0.2f || c.joy_sw) idle = now_ms() + 20000;
        fill(0, 0, W, H, C(10, 12, 22));
        header("Stick test", "tap / hold click = back");
        ring(cx, cy, R, C(90, 100, 140));
        ring(cx, cy, (int)(R * 0.14f), C(70, 80, 110));
        fill(cx - R, cy, R * 2, 1, C(40, 46, 70));
        fill(cx, cy - R, 1, R * 2, C(40, 46, 70));
        disc(cx + (int)(fx * R), cy + (int)(fy * R), 9, c.joy_sw ? C(255, 90, 90) : C(90, 220, 255));
        int y = 40;
        snprintf(b, sizeof(b), "raw  %4d, %4d", rx, ry); text(190, y, b, &font_small, RGB(220, 230, 255)); y += 18;
        snprintf(b, sizeof(b), "middle %d, %d", joy_cx, joy_cy); text(190, y, b, &font_small, RGB(170, 180, 210)); y += 18;
        snprintf(b, sizeof(b), "x %d..%d", lo_x, hi_x); text(190, y, b, &font_small, RGB(170, 180, 210)); y += 18;
        snprintf(b, sizeof(b), "y %d..%d", lo_y, hi_y); text(190, y, b, &font_small, RGB(170, 180, 210)); y += 26;
        text(190, y, fy < -0.5f ? "UP" : fy > 0.5f ? "DOWN" : fx < -0.5f ? "LEFT" : fx > 0.5f ? "RIGHT" : "middle", &font_bold, RGB(255, 220, 120)); y += 30;
        snprintf(b, sizeof(b), "click: %s (%d)", c.joy_sw ? "DOWN" : "up", clicks); text(190, y, b, &font_normal, c.joy_sw ? RGB(255, 120, 120) : RGB(220, 230, 255)); y += 22;
        text(190, y, "Move it all the way", &font_small, RGB(150, 150, 170)); y += 15;
        text(190, y, "round: x and y should", &font_small, RGB(150, 150, 170)); y += 15;
        text(190, y, "reach near 0 and 4095", &font_small, RGB(150, 150, 170));
        push_changed();
    }
    ESP_LOGI(TAG, "stick test: x %d..%d, y %d..%d, middle %d,%d, %d clicks", lo_x, hi_x, lo_y, hi_y, joy_cx, joy_cy, clicks);
}

// ---- 4. tilt: a bubble level + how fast it turns
static void t_tilt(void)
{
    ev_reset();
    int64_t end = now_ms() + 60000;
    char b[64];
    const int cx = 90, cy = 135, R = 80;
    float bx = 0, by = 0;
    while (now_ms() < end)
    {
        pump();
        hub_input_t c = get_in();
        int a, bb;
        if (ev_click(&c) | ev_tap(&c, &a, &bb)) break;
        fill(0, 0, W, H, C(10, 12, 22));
        header("Tilt test", "click / tap = back");
        if (!c.mpu_ok)
        {
            text(10, 50, "Motion sensor not found (yet).", &font_normal, RGB(255, 200, 120));
            text(10, 80, "MPU-6050: SDA -> GPIO42, SCL -> GPIO3,", &font_small, RGB(200, 210, 230));
            text(10, 96, "VCC -> 3V3, GND -> GND. (SDA/SCL swapped", &font_small, RGB(200, 210, 230));
            text(10, 112, "works too.) It looks again every 2 s.", &font_small, RGB(200, 210, 230));
            push_changed();
            continue;
        }
        float ax = c.acc[0] / 16384.0f, ay = c.acc[1] / 16384.0f, az = c.acc[2] / 16384.0f;
        bx += (ax - bx) * 0.25f;
        by += (ay - by) * 0.25f;
        disc(cx, cy, R, C(30, 60, 40));
        ring(cx, cy, R, C(120, 200, 140));
        ring(cx, cy, 14, C(120, 200, 140));
        float px = -bx, py = by;
        float d = sqrtf(px * px + py * py);
        if (d > 1) { px /= d; py /= d; }
        disc(cx + (int)(px * (R - 12)), cy + (int)(py * (R - 12)), 11, d < 0.05f ? C(140, 255, 160) : C(230, 255, 200));
        int y = 36;
        snprintf(b, sizeof(b), "tilt x %+.2f g", ax); text(190, y, b, &font_small, RGB(220, 230, 255)); y += 16;
        snprintf(b, sizeof(b), "tilt y %+.2f g", ay); text(190, y, b, &font_small, RGB(220, 230, 255)); y += 16;
        snprintf(b, sizeof(b), "     z %+.2f g", az); text(190, y, b, &font_small, RGB(220, 230, 255)); y += 22;
        static const char *const ax_name[3] = {"turn x", "turn y", "turn z"};
        for (int i = 0; i < 3; i++)
        {
            float g = c.gyro[i] / 65.5f;                 // degrees per second
            text(190, y, ax_name[i], &font_small, RGB(170, 180, 210));
            fill(240, y + 4, 70, 8, C(40, 46, 70));
            int w = (int)(g / 500 * 35);
            w = w > 35 ? 35 : w < -35 ? -35 : w;
            if (w >= 0) fill(275, y + 4, w, 8, C(255, 180, 80)); else fill(275 + w, y + 4, -w, 8, C(255, 180, 80));
            y += 18;
        }
        snprintf(b, sizeof(b), "temp %.1f C", c.temp / 340.0f + 36.53f); text(190, y + 6, b, &font_small, RGB(170, 180, 210));
        text(190, y + 30, "Lay it flat: the", &font_small, RGB(150, 150, 170));
        text(190, y + 45, "bubble goes in the middle", &font_small, RGB(150, 150, 170));
        push_changed();
    }
}

// ---- 5. camera: the live picture right on the hub
static void t_camera(void)
{
    ev_reset();
    char b[48];
    if (!cam_ok)
    {
        fill(0, 0, W, H, C(10, 12, 22));
        header("Camera test", NULL);
        text(10, 50, "The camera isn't ready (or not found).", &font_normal, RGB(255, 200, 120));
        push_changed();
        for (int64_t e = now_ms() + 4000; now_ms() < e;) pump();
        return;
    }
    sensor_t *s = esp_camera_sensor_get();
    if (s) s->set_framesize(s, FRAMESIZE_QVGA);
    int frames = 0;
    int64_t t0 = now_ms(), end = now_ms() + 60000;
    float fps = 0;
    while (now_ms() < end)
    {
        pump();
        hub_input_t c = get_in();
        int a, bb;
        if (ev_click(&c) | ev_tap(&c, &a, &bb)) break;
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) continue;
        bool ok = false;
        if (fb->format == PIXFORMAT_JPEG && fb->width == 320 && fb->height == 240)
        {
            jpeg_dec_config_t cfg = DEFAULT_JPEG_DEC_CONFIG();
            cfg.output_type = JPEG_PIXEL_FORMAT_RGB565_BE;
            jpeg_dec_handle_t h = NULL;
            if (jpeg_dec_open(&cfg, &h) == JPEG_ERR_OK)
            {
                jpeg_dec_io_t io = {.inbuf = fb->buf, .inbuf_len = fb->len};
                jpeg_dec_header_info_t info;
                if (jpeg_dec_parse_header(h, &io, &info) == JPEG_ERR_OK)
                {
                    io.outbuf = (uint8_t *)jpg_out;
                    ok = jpeg_dec_process(h, &io) == JPEG_ERR_OK;
                }
                jpeg_dec_close(h);
            }
        }
        esp_camera_fb_return(fb);
        if (!ok) continue;
        for (int y = 0; y < H && y < 240; y++) memcpy(shadow + y * W, jpg_out + y * 320, (W < 320 ? W : 320) * 2);
        frames++;
        int64_t t = now_ms();
        if (t - t0 >= 1000) { fps = frames * 1000.0f / (t - t0); frames = 0; t0 = t; }
        snprintf(b, sizeof(b), "%s  %.0f fps  click = back", cam_name, fps);
        fill(0, 0, W, 16, C(0, 0, 0));
        text(4, 1, b, &font_small, RGB(255, 255, 255));
        push(0, 0, W, H);
    }
    prev_ok = false;
}

// ---- 6. turn: if the picture is mirrored or upside down, pick the look that reads right (saved)
static void t_turn(void)
{
    static const uint8_t looks[4] = {0x00, 0x40, 0x80, 0xC0};
    int cur = 0;
    for (int i = 0; i < 4; i++) if (looks[i] == scr_fix) cur = i;
    uint8_t first = scr_fix;
    ev_reset();
    int64_t keep_at = now_ms() + 8000;
    bool redraw = true;
    char b[64];
    while (1)
    {
        if (redraw)
        {
            scr_fix = looks[cur];
            set_rotation(show.rotation);
            fill(0, 0, W, H, C(10, 12, 22));
            fill(0, 0, W, 30, C(40, 90, 200));
            text(W / 2 - 22, 6, "TOP", &font_bold, RGB(255, 255, 255));
            for (int j = 0; j < 40; j++) fill(W / 2 - j / 2, 50 + j, j + 1, 1, C(255, 220, 80));   // an arrow pointing up
            fill(W / 2 - 8, 90, 17, 30, C(255, 220, 80));
            snprintf(b, sizeof(b), "Look %d of 4", cur + 1);
            text(W / 2 - 50, 130, b, &font_bold, RGB(255, 255, 255));
            text(10, 160, "Arrow up + this text reads normally?", &font_small, RGB(220, 230, 255));
            text(10, 178, "Then just wait: it is kept in 8 s.", &font_small, RGB(220, 230, 255));
            text(10, 196, "Click or tap = the next look.", &font_small, RGB(255, 220, 120));
            text(4, H - 16, "LEFT", &font_small, RGB(255, 80, 80));
            text(W - 40, H - 16, "RIGHT", &font_small, RGB(80, 255, 80));
            prev_ok = false;
            push_changed();
            redraw = false;
        }
        pump();
        hub_input_t c = get_in();
        int a, bb;
        if (ev_click(&c) | ev_tap(&c, &a, &bb)) { cur = (cur + 1) & 3; redraw = true; keep_at = now_ms() + 8000; }
        int left = (int)((keep_at - now_ms() + 999) / 1000);
        if (left <= 0) break;
    }
    if (scr_fix != first)
    {
        tcal_ok = false;                             // the touch has to learn the screen again
        ESP_LOGI(TAG, "turn test: look %d kept (MADCTL now %02X); do the Touch test again", cur + 1, madctl);
    }
    settings_save();
}

static void t_pick(void)
{
    static const uint8_t looks[4] = {0x00, 0x40, 0x80, 0xC0};
    uint8_t keep = scr_fix;
    char b[32];
    for (int round = 0; round < 3; round++)
        for (int i = 0; i < 4; i++)
        {
            scr_fix = looks[i];
            set_rotation(show.rotation);
            uint16_t bgc[4] = {C(150, 30, 30), C(30, 120, 40), C(30, 60, 160), C(140, 110, 20)};
            fill(0, 0, W, H, bgc[i]);
            fill(0, 0, W, 28, C(255, 255, 255));
            text(W / 2 - 22, 5, "TOP", &font_bold, RGB(0, 0, 0));
            for (int j = 0; j < 30; j++) fill(40 - j / 2, 40 + j, j + 1, 1, C(255, 255, 255));   // arrow up, at the left
            fill(33, 70, 15, 25, C(255, 255, 255));
            snprintf(b, sizeof(b), "LOOK %d", i + 1);
            for (int dy = 0; dy < 3; dy++) for (int dx = 0; dx < 3; dx++)   // big and fat
                text(100 + dx, 80 + dy, b, &font_bold, RGB(255, 255, 255));
            text(100, 115, "Reads normally? Tell Claude", &font_normal, RGB(255, 255, 255));
            text(100, 137, "the number.", &font_normal, RGB(255, 255, 255));
            text(4, H - 18, "LEFT", &font_normal, RGB(255, 255, 255));
            text(W - 54, H - 18, "RIGHT", &font_normal, RGB(255, 255, 255));
            prev_ok = false;
            push_changed();
            ESP_LOGI(TAG, "pick: showing look %d (MADCTL %02X)", i + 1, madctl);
            for (int64_t e = now_ms() + 4000; now_ms() < e;) pump();
        }
    scr_fix = keep;
    set_rotation(show.rotation);
}

static const char *const BTN[6] = {"Colors", "Touch", "Stick", "Tilt", "Camera", "Turn"};
static void run_test(int i)
{
    testing = true;
    cursor_move(cur_x, cur_y, false);
    ESP_LOGI(TAG, "hub test: %s", i < 6 ? BTN[i] : "pick");
    switch (i)
    {
    case 0: t_colors(); break;
    case 1: t_touch(); break;
    case 2: t_stick(); break;
    case 3: t_tilt(); break;
    case 4: t_camera(); break;
    case 5: t_turn(); break;
    case 6: t_pick(); break;
    }
    testing = false;
    prev_ok = false;
    ev_reset();
}
static int btn_at(int x, int y)
{
    int bw = W / 6;
    if (y < H - 44 || y >= H) return -1;
    int i = x / bw;
    return i >= 0 && i < 6 ? i : -1;
}

static void own_screen(void)
{
    uint16_t bg = C(12, 16, 30), card = C(28, 34, 58);
    fill(0, 0, W, H, bg);
    fill(0, 0, W, 26, card);
    text(8, 5, "Hub (ESP32-S3)", &font_bold, RGB(255, 255, 255));
    int y = 32;
    char b[90];
    if (p4_text[0]) { text(8, y, p4_text, &font_normal, RGB(255, 220, 120)); y += 24; }
    else
    {
        text(8, y, "Waiting for the main board (P4)...", &font_normal, RGB(255, 220, 120)); y += 21;
        text(8, y, "S3 43 -> P4 32,  S3 44 <- P4 33,  GND - GND", &font_small, RGB(180, 190, 215)); y += 18;
    }
    hub_input_t c = get_in();
    snprintf(b, sizeof(b), "Screen: OK    Touch: %s", touch_ok ? (c.touch ? "finger!" : tcal_ok ? "OK" : "OK (do the test)") : "not found");
    text(8, y, b, &font_normal, RGB(220, 230, 255)); y += 19;
    snprintf(b, sizeof(b), "Joystick: %s  %d, %d %s", joy_ok ? "OK" : "not found", c.joy_x, c.joy_y, c.joy_sw ? "(click)" : "");
    text(8, y, b, &font_normal, RGB(220, 230, 255)); y += 19;
    if (c.mpu_ok) snprintf(b, sizeof(b), "Motion: OK  tilt %d, %d", c.acc[0] / 164, c.acc[1] / 164);
    else snprintf(b, sizeof(b), "Motion: not found");
    text(8, y, b, &font_normal, RGB(220, 230, 255)); y += 19;
    snprintf(b, sizeof(b), "Camera: %s", cam_ok ? cam_name : "starting / not found");
    text(8, y, b, &font_normal, RGB(220, 230, 255)); y += 20;
    snprintf(b, sizeof(b), "Link: %s  %lu baud  bad %lu", p4_seen ? "P4 talks" : "silent", (unsigned long)baud, (unsigned long)frames_bad);
    text(8, y, b, &font_small, RGB(160, 170, 200)); y += 15;
    snprintf(b, sizeof(b), "Last restart: %s", last_reset);
    text(8, y, b, &font_small, RGB(160, 170, 200));
    int bw = W / 6, hover = cur_vis ? btn_at(cur_x, cur_y) : -1;
    for (int i = 0; i < 6; i++)
    {
        int x = i * bw;
        fill(x + 2, H - 42, bw - 4, 38, i == hover ? C(70, 110, 220) : card);
        int tw = (int)strlen(BTN[i]) * 7;
        text(x + (bw - tw) / 2, H - 31, BTN[i], &font_small, RGB(255, 255, 255));
    }
    push_changed();
}
// the buttons of the hub's screen: click on one with the cursor, or tap it
static void own_input(void)
{
    hub_input_t c = get_in();
    int rx, ry, x, y, pick = -1;
    if (ev_click(&c) && c.cur_vis) pick = btn_at(c.cur_x, c.cur_y);
    if (ev_tap(&c, &rx, &ry) && touch_px(rx, ry, &x, &y)) pick = btn_at(x, y);
    if (pick >= 0) run_test(pick);
}

static void screen_task(void *arg)
{
    int64_t own_next = 0, lcd_refresh = now_ms() + 2000;
    tick_next = now_ms();
    bool p4_owns = false;
    while (1)
    {
        int wait = (int)(tick_next - now_ms());
        msg_t m;
        if (xQueueReceive(screen_q, &m, pdMS_TO_TICKS(wait > 0 ? wait : 0)) == pdTRUE)
        {
            if (m.type == HUB_RECT)
            {
                p4_owns = true;
                p4_text[0] = 0;
                prev_ok = false;
                bool ok = draw_rect(m.data, m.len);
                send_frame(ok ? HUB_ACK : HUB_NAK, 0, &m.seq, 1);
            }
            else if (m.type == HUB_SHOW && m.len >= (int)sizeof(hub_show_t))
            {
                hub_show_t s;
                memcpy(&s, m.data, sizeof(s));
                bool rot = s.rotation != show.rotation || s.rsv != show.rsv;
                show = s;
                if (rot) set_rotation(s.rotation);
                backlight(s.backlight);
                if (s.cursor_x >= 0 && s.cursor_y >= 0) { cur_fx = s.cursor_x < W ? s.cursor_x : W - 1; cur_fy = s.cursor_y < H ? s.cursor_y : H - 1; }
            }
            else if (m.type == HUB_TEXT)
            {
                int n = m.len < (int)sizeof(p4_text) - 1 ? m.len : (int)sizeof(p4_text) - 1;
                memcpy(p4_text, m.data, n);
                p4_text[n] = 0;
                p4_owns = false;
                own_next = 0;
            }
            free_msg(&m);
        }
        int64_t t = now_ms();
        if (t >= tick_next)
        {
            tick();
            tick_next += 5;
            if (tick_next < t) tick_next = t + 5;
        }
        if (p4_owns && t - p4_last > 4000) { p4_owns = false; p4_text[0] = 0; }   // the P4 went quiet (restarting?)
        if (req_scan || req_test || req_init || req_mhz || req_madctl >= 0 || req_drive >= 0) screen_requests();
        if (req_menu && !p4_owns) { int k = req_menu - 1; req_menu = 0; run_test(k); own_next = 0; }
        if (req_fix) { req_fix = false; set_rotation(show.rotation); settings_save(); prev_ok = false; own_next = 0; ESP_LOGI(TAG, "look kept: MADCTL %02X", madctl); }
        if (!p4_owns) own_input();
        if (!p4_owns && t >= own_next) { own_screen(); own_next = now_ms() + 250; }
        // the screen's settings again now and then: a glitch on the long wires can't stay (like lcd_keep.h did)
        if (t >= lcd_refresh)
        {
            CMD(0x36, madctl);
            CMD(0x3A, 0x55);
            lcd_refresh = t + 1500;
        }
    }
}

// ---------------------------------------------------------------- MPU-6050
static i2c_master_dev_handle_t mpu;
static bool mpu_start(i2c_master_bus_handle_t bus)
{
    vTaskDelay(pdMS_TO_TICKS(20));               // (fresh wires: let them settle)
    for (int a = 0x68; a <= 0x69; a++)
    {
        bool there = false;
        for (int k = 0; k < 3 && !there; k++) { there = i2c_master_probe(bus, a, 50) == ESP_OK; if (!there) vTaskDelay(pdMS_TO_TICKS(10)); }
        if (!there) continue;
        i2c_device_config_t dc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = a, .scl_speed_hz = 100000};   // 100 kHz: safe with the weak inner pull-ups
        esp_err_t e = i2c_master_bus_add_device(bus, &dc, &mpu);
        if (e != ESP_OK) { ESP_LOGW(TAG, "motion sensor at 0x%02X, but: %s", a, esp_err_to_name(e)); return false; }
        const uint8_t init[][2] = {{0x6B, 0x00}, {0x1A, 0x03}, {0x1B, 0x08}, {0x1C, 0x00}, {0x19, 0x09}};
        for (int i = 0; i < 5; i++) i2c_master_transmit(mpu, init[i], 2, 30);
        ESP_LOGI(TAG, "motion sensor at 0x%02X", a);
        return true;
    }
    return false;
}
static void mpu_task(void *arg)
{
    // SDA 42 / SCL 3 as in the wiring sheet; if nothing answers there, the two wires may be swapped: try 3 / 42 too
    static const int pins[2][2] = {{PIN_SDA, PIN_SCL}, {PIN_SCL, PIN_SDA}};
    i2c_master_bus_handle_t bus = NULL;
    int fails = 0, tries = 0, which = i2c_swap ? 1 : 0;   // the way that worked last time first
    while (1)
    {
        if (!mpu_ok)
        {
            if (bus) { i2c_del_master_bus(bus); bus = NULL; }
            i2c_master_bus_config_t bc = {.i2c_port = I2C_NUM_0, .sda_io_num = pins[which][0], .scl_io_num = pins[which][1],
                                          .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true};
            if (i2c_new_master_bus(&bc, &bus) != ESP_OK) { bus = NULL; vTaskDelay(pdMS_TO_TICKS(2000)); continue; }
            mpu_ok = mpu_start(bus);
            if (!mpu_ok)
            {
                if (tries < 6)                    // the first times: which chips answer at all on these wires?
                {
                    char found[96] = "";
                    int n = 0;
                    for (int a = 0x08; a < 0x78; a++)
                        if (i2c_master_probe(bus, a, 10) == ESP_OK) n += snprintf(found + n, sizeof(found) - n, " 0x%02X", a);
                    ESP_LOGW(TAG, "motion sensor: nothing at 0x68/0x69 with SDA=GPIO%d SCL=GPIO%d (answering:%s)",
                             pins[which][0], pins[which][1], n ? found : " none");
                }
                tries++;
                if (mpu_start(bus)) { mpu_ok = true; goto found; }   // (the scan just heard it: once more)
                which ^= 1;
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
        found:
            if (which != i2c_swap) { i2c_swap = which; settings_save(); }
            if (which) ESP_LOGW(TAG, "motion sensor: SDA and SCL are swapped (SDA on GPIO3, SCL on GPIO42): works anyway");
        }
        uint8_t reg = 0x3B, b[14];
        if (i2c_master_transmit_receive(mpu, &reg, 1, b, 14, 20) == ESP_OK)
        {
            fails = 0;
            portENTER_CRITICAL(&in_mux);
            for (int i = 0; i < 3; i++) in.acc[i] = (int16_t)((b[i * 2] << 8) | b[i * 2 + 1]);
            in.temp = (int16_t)((b[6] << 8) | b[7]);
            for (int i = 0; i < 3; i++) in.gyro[i] = (int16_t)((b[8 + i * 2] << 8) | b[9 + i * 2]);
            in.mpu_ok = 1;
            portEXIT_CRITICAL(&in_mux);
        }
        else if (++fails > 20)
        {
            ESP_LOGW(TAG, "motion sensor lost (loose wire?), looking again");
            mpu_ok = false;
            in.mpu_ok = 0;
            i2c_master_bus_rm_device(mpu);
            fails = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ---------------------------------------------------------------- camera
static int cam_quality = 12;
static bool cam_init(void)
{
    camera_config_t c = {
        .pin_pwdn = -1, .pin_reset = -1, .pin_xclk = 15,
        .pin_sccb_sda = 4, .pin_sccb_scl = 5,
        .pin_d7 = 16, .pin_d6 = 17, .pin_d5 = 18, .pin_d4 = 12,
        .pin_d3 = 10, .pin_d2 = 8, .pin_d1 = 9, .pin_d0 = 11,
        .pin_vsync = 6, .pin_href = 7, .pin_pclk = 13,
        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0, .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_UXGA,
        .jpeg_quality = 12,
        .fb_count = 2,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_LATEST,
        .sccb_i2c_port = 1,
    };
    if (esp_camera_init(&c) != ESP_OK) return false;
    sensor_t *s = esp_camera_sensor_get();
    camera_sensor_info_t *info = s ? esp_camera_sensor_get_info(&s->id) : NULL;
    snprintf(cam_name, sizeof(cam_name), "%s", info ? info->name : "camera");
    if (s) s->set_framesize(s, FRAMESIZE_QVGA);
    return true;
}

static void cam_send(camera_fb_t *fb, uint32_t number)
{
    static uint8_t chunk[sizeof(hub_camdata_t) + 8192];
    hub_camdata_t h = {.number = number, .total = fb->len, .w = fb->width, .h = fb->height};
    for (uint32_t off = 0; off < fb->len; off += 8192)
    {
        int n = fb->len - off < 8192 ? fb->len - off : 8192;
        h.offset = off;
        memcpy(chunk, &h, sizeof(h));
        memcpy(chunk + sizeof(h), fb->buf + off, n);
        send_frame(HUB_CAMDATA, 0, chunk, sizeof(h) + n);
    }
}

static framesize_t stream_size(int v) { return v == 1 ? FRAMESIZE_VGA : v == 2 ? FRAMESIZE_SVGA : FRAMESIZE_QVGA; }
static framesize_t photo_size(int v) { return v == 1 ? FRAMESIZE_QVGA : v == 2 ? FRAMESIZE_SVGA : FRAMESIZE_UXGA; }

static void cam_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(1500));   // the camera isn't ready right after power-on
    for (int i = 0; i < 6 && !cam_ok; i++)
    {
        cam_ok = cam_init();
        if (!cam_ok) { esp_camera_deinit(); vTaskDelay(pdMS_TO_TICKS(1500)); }
    }
    hub_log("camera: %s", cam_ok ? cam_name : "not found");
    uint32_t number = 0;
    bool streaming = false;
    framesize_t live = FRAMESIZE_QVGA;
    while (1)
    {
        msg_t m;
        if (xQueueReceive(cam_q, &m, streaming ? 0 : portMAX_DELAY) == pdTRUE)
        {
            hub_cam_t c = {0};
            if (m.len >= (int)sizeof(c)) memcpy(&c, m.data, sizeof(c));
            free_msg(&m);
            sensor_t *s = cam_ok ? esp_camera_sensor_get() : NULL;
            if (!s) continue;
            if (c.quality) { cam_quality = c.quality; s->set_quality(s, c.quality); }
            switch (c.op)
            {
            case HUB_CAM_STOP: streaming = false; if (live != FRAMESIZE_QVGA) { live = FRAMESIZE_QVGA; s->set_framesize(s, live); } break;
            case HUB_CAM_STREAM:
                streaming = true;
                if (stream_size(c.value) != live) { live = stream_size(c.value); s->set_framesize(s, live); }
                break;
            case HUB_CAM_FRAME:
            {
                camera_fb_t *fb = esp_camera_fb_get();
                if (fb) { cam_send(fb, ++number); esp_camera_fb_return(fb); }
                break;
            }
            case HUB_CAM_PHOTO:
            {
                s->set_framesize(s, photo_size(c.value));
                for (int i = 0; i < 2; i++) { camera_fb_t *f = esp_camera_fb_get(); if (f) esp_camera_fb_return(f); }   // the first ones are old
                camera_fb_t *fb = esp_camera_fb_get();
                if (fb) { cam_send(fb, ++number); esp_camera_fb_return(fb); }
                s->set_framesize(s, live);
                break;
            }
            case HUB_CAM_SET:
                switch (c.what)
                {
                case LKC_EFFECT: s->set_special_effect(s, c.value); break;
                case LKC_BRIGHTNESS: s->set_brightness(s, c.value); break;
                case LKC_CONTRAST: s->set_contrast(s, c.value); break;
                case LKC_SATURATION: s->set_saturation(s, c.value); break;
                case LKC_MIRROR: s->set_hmirror(s, c.value); break;
                case LKC_FLIP: s->set_vflip(s, c.value); break;
                case LKC_QUALITY: cam_quality = c.value; s->set_quality(s, c.value); break;
                default: break;
                }
                break;
            }
            continue;
        }
        if (streaming)
        {
            camera_fb_t *fb = esp_camera_fb_get();
            if (fb) { cam_send(fb, ++number); esp_camera_fb_return(fb); }
            else vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

// ---------------------------------------------------------------- receiving from the P4
static void set_baud(uint32_t b)
{
    uart_wait_tx_done(U_MAIN, pdMS_TO_TICKS(100));
    baud = b;
    uart_set_baudrate(U_MAIN, b);
    if (rx_port != U_MAIN) uart_set_baudrate(rx_port, b);
}

static void handle(uint8_t type, uint8_t seq, uint8_t *data, int len)
{
    p4_seen = true;
    p4_last = now_ms();
    switch (type)
    {
    case HUB_HELLO:
    {
        hub_info_t i = {.version = HUB_VERSION, .lcd_ok = lcd_ok, .touch_ok = touch_ok, .mpu_ok = mpu_ok, .cam_ok = cam_ok, .joy_ok = joy_ok,
                        .rx_pin = rx_pin_used, .uptime_s = esp_timer_get_time() / 1000000, .frames_bad = frames_bad, .build = BUILD_DATE};
        strcpy(i.name, "S3 hub");
        snprintf(i.cam_name, sizeof(i.cam_name), "%s", cam_name);
        send_frame(HUB_INFO, seq, &i, sizeof(i));
        return;
    }
    case HUB_BAUD:
    {
        uint32_t b = 0;
        if (len >= 4) memcpy(&b, data, 4);
        send_frame(HUB_PONG, seq, data, len);   // "OK" at the old speed, then switch
        if (b >= 115200 && b <= 8000000) set_baud(b);
        return;
    }
    case HUB_PING: send_frame(HUB_PONG, seq, data, len); return;
    case HUB_RESTART: vTaskDelay(pdMS_TO_TICKS(50)); esp_restart(); return;
    default: break;
    }
    // the rest goes to a task, with its own copy of the data
    uint8_t *buf = NULL;
    if (xQueueReceive(free_q, &buf, pdMS_TO_TICKS(200)) != pdTRUE) { if (type == HUB_RECT) send_frame(HUB_NAK, 0, &seq, 1); return; }
    memcpy(buf, data, len);
    msg_t m = {.type = type, .seq = seq, .len = len, .data = buf};
    QueueHandle_t q = type == HUB_CAM ? cam_q : screen_q;
    if (xQueueSend(q, &m, pdMS_TO_TICKS(200)) != pdTRUE) free_msg(&m);
}

typedef struct { uint8_t hdr[HUB_HDR]; int have; int need; uint8_t *buf; } parser_t;

// feeds bytes into a frame parser; true when a good frame came out of it
static void feed(parser_t *p, const uint8_t *b, int n, int pin)
{
    for (int i = 0; i < n;)
    {
        if (p->have < HUB_HDR)
        {
            uint8_t c = b[i++];
            if ((p->have == 0 && c != HUB_SYNC0) || (p->have == 1 && c != HUB_SYNC1)) { p->have = c == HUB_SYNC0 ? 1 : 0; continue; }
            p->hdr[p->have++] = c;
            if (p->have == HUB_HDR)
            {
                int len = p->hdr[4] | (p->hdr[5] << 8);
                if (len > HUB_MAX_DATA) { p->have = 0; continue; }
                p->need = len + HUB_TAIL;
            }
            continue;
        }
        int got = p->have - HUB_HDR, take = p->need - got;
        if (take > n - i) take = n - i;
        memcpy(p->buf + got, b + i, take);
        i += take;
        p->have += take;
        if (p->have - HUB_HDR < p->need) continue;
        int len = p->need - HUB_TAIL;
        uint32_t crc = esp_rom_crc32_le(0, p->hdr + 2, 4), want;
        crc = esp_rom_crc32_le(crc, p->buf, len);
        memcpy(&want, p->buf + len, 4);
        p->have = 0;
        if (crc != want) { frames_bad++; continue; }
        if (!rx_pin_used) { rx_pin_used = pin; ESP_LOGI(TAG, "the P4's wire is on GPIO%d", pin); }
        if (rx_pin_used != pin) continue;
        handle(p->hdr[2], p->hdr[3], p->buf, len);
    }
}

// read what came: wakes up at the first byte, then takes everything that is waiting
// (uart_read_bytes(4096) waits the whole timeout when fewer bytes come: that made every answer 20 ms late)
static int read_now(uart_port_t u, uint8_t *b, int max, TickType_t wait)
{
    int n = uart_read_bytes(u, b, 1, wait);
    if (n <= 0) return n;
    size_t more = 0;
    uart_get_buffered_data_len(u, &more);
    if (more > (size_t)(max - 1)) more = max - 1;
    if (more)
    {
        int m = uart_read_bytes(u, b + 1, more, 0);
        if (m > 0) n += m;
    }
    return n;
}

static void rx_task(void *arg)
{
    static parser_t pm, pa;
    pm.buf = heap_caps_malloc(HUB_MAX_DATA + HUB_TAIL, MALLOC_CAP_INTERNAL);
    pa.buf = heap_caps_malloc(HUB_MAX_DATA + HUB_TAIL, MALLOC_CAP_INTERNAL);
    uint8_t *b = heap_caps_malloc(4096, MALLOC_CAP_INTERNAL);
    bool alt = true;
    while (1)
    {
        int n = read_now(U_MAIN, b, 4096, pdMS_TO_TICKS(alt ? 2 : 20));
        if (n > 0) feed(&pm, b, n, PIN_RX);
        if (alt)
        {
            n = uart_read_bytes(U_ALT, b, 4096, 0);
            if (n > 0) feed(&pa, b, n, PIN_RX_ALT);
            if (rx_pin_used == PIN_RX) { uart_driver_delete(U_ALT); alt = false; free(pa.buf); }
            else if (rx_pin_used == PIN_RX_ALT)
            {
                // the P4 talks on GPIO46: use that one from now on (the main UART keeps sending on GPIO43)
                uart_set_pin(U_MAIN, PIN_TX, PIN_RX_ALT, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
                uart_driver_delete(U_ALT);
                alt = false;
                free(pa.buf);
                pm.have = 0;
                rx_pin_used = PIN_RX_ALT;
            }
        }
        // the P4 went quiet for 2 s: maybe it restarted, it then talks at the start speed again
        if (p4_seen && now_ms() - p4_last > 2000 && baud != HUB_BAUD_START)
        {
            ESP_LOGW(TAG, "no message for 2 s: back to %d baud", HUB_BAUD_START);
            set_baud(HUB_BAUD_START);
        }
    }
}

static void uart_start(void)
{
    uart_config_t uc = {.baud_rate = HUB_BAUD_START, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
                        .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_APB};
    ESP_ERROR_CHECK(uart_driver_install(U_MAIN, 48 * 1024, 32 * 1024, 0, NULL, 0));
    uart_param_config(U_MAIN, &uc);
    uart_set_pin(U_MAIN, PIN_TX, PIN_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_set_rx_full_threshold(U_MAIN, 64);
    uart_set_rx_timeout(U_MAIN, 3);
    if (uart_driver_install(U_ALT, 32 * 1024, 0, 0, NULL, 0) == ESP_OK)
    {
        uart_param_config(U_ALT, &uc);
        uart_set_pin(U_ALT, UART_PIN_NO_CHANGE, PIN_RX_ALT, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
        uart_set_rx_full_threshold(U_ALT, 64);
        gpio_set_pull_mode(PIN_RX_ALT, GPIO_PULLDOWN_ONLY);   // (an empty pin: no noise. GPIO46 must stay low at power-on anyway)
    }
}

// ---------------------------------------------------------------- start
void app_main(void)
{
    ESP_LOGI(TAG, "hub firmware %d", BUILD_DATE);
    if (nvs_flash_init() != ESP_OK) { nvs_flash_erase(); nvs_flash_init(); }
    settings_load();
    esp_log_level_set("i2c.master", ESP_LOG_NONE);   // (looking for the motion sensor makes a lot of noise otherwise)
    madctl = 0xA8 ^ scr_fix;
    {
        esp_reset_reason_t r = esp_reset_reason();
        const char *w = r == ESP_RST_POWERON ? "power on" : r == ESP_RST_SW ? "restarted by the program" : r == ESP_RST_PANIC ? "CRASH" :
                        r == ESP_RST_BROWNOUT ? "POWER DIP (short circuit / weak power?)" : r == ESP_RST_USB ? "by USB" :
                        r == ESP_RST_EXT ? "reset button / pin" : (r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT || r == ESP_RST_WDT) ? "WATCHDOG (stuck)" :
                        r == ESP_RST_DEEPSLEEP ? "wake from sleep" : "other";
        snprintf(last_reset, sizeof(last_reset), "%s", w);
        ESP_LOGI(TAG, "last restart: %s (%d)", w, (int)r);
    }
    tx_lock = xSemaphoreCreateMutex();
    screen_q = xQueueCreate(POOL, sizeof(msg_t));
    cam_q = xQueueCreate(4, sizeof(msg_t));
    free_q = xQueueCreate(POOL, sizeof(uint8_t *));
    for (int i = 0; i < POOL; i++)
    {
        uint8_t *b = heap_caps_malloc(HUB_MAX_DATA, MALLOC_CAP_SPIRAM);
        xQueueSend(free_q, &b, 0);
    }
    shadow = heap_caps_aligned_calloc(16, 320 * 240, 2, MALLOC_CAP_SPIRAM);
    jpg_out = heap_caps_aligned_calloc(16, 320 * 240 + 64, 2, MALLOC_CAP_SPIRAM);
    prev = heap_caps_calloc(320 * 240, 2, MALLOC_CAP_SPIRAM);
    for (int i = 0; i < 2; i++) dmab[i] = heap_caps_malloc(DMA_PX * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);

    // screen + touch on one SPI bus
    if (pins_combo != 1)
        ESP_LOGW(TAG, "screen wires (from the wire test, combination %d): SCK %d  SDI %d  SDO %d  CS %d  DC %d", pins_combo, pin_sck,
                 pin_mosi, pin_miso, pin_cs, pin_dc);
    touch_ok = bus_start(LCD_HZ);
    backlight(0);
    lcd_setup();
    lcd_ok = true;
    memset(shadow, 0, 320 * 240 * 2);
    push(0, 0, W, H);
    backlight(show.backlight);
    test_screen();                              // colors + bars: is every wire right?
    // is there a touch chip? Its temperature reading is a middle value; nothing connected reads 0 or 4095
    int t0 = tp_read(0x87);
    tp_read(0x90);
    touch_ok = touch_ok && t0 > 50 && t0 < 4050;
    ESP_LOGI(TAG, "touch chip: %s (%d)", touch_ok ? "OK" : "not found", t0);
    joy_init();

    usb_serial_jtag_driver_config_t uj = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    if (usb_serial_jtag_driver_install(&uj) == ESP_OK)
    {
        usb_serial_jtag_vfs_use_driver();
        xTaskCreatePinnedToCore(console_task, "console", 3072, NULL, 2, NULL, 0);
    }
    uart_start();
    xTaskCreatePinnedToCore(rx_task, "rx", 6144, NULL, 12, NULL, 1);
    xTaskCreatePinnedToCore(screen_task, "screen", 6144, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(mpu_task, "mpu", 3072, NULL, 6, NULL, 0);
    xTaskCreatePinnedToCore(cam_task, "cam", 6144, NULL, 5, NULL, 0);
}
