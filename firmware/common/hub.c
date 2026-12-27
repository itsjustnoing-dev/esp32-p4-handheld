// The P4's side of the link to the S3 hub. See hub.h / hub_proto.h.
//
// The screen: the apps draw into their framebuffer and call lcd_flush() as always. Here the rows that changed
// since the last time are found (compared with "remote", a copy of what the hub shows), packed (q16.h: lossless,
// or JPEG while a video / camera / game runs) and sent. The hub answers every piece with ACK (it's on the screen)
// or NAK (it got scrambled: those rows go again). No more than MAX_INFLIGHT bytes wait for an answer at a time,
// so the hub's buffers never overflow.
#include "hub.h"
#include "q16.h"
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/jpeg_encode.h"
#include "driver/jpeg_decode.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_rom_gpio.h"
#include "soc/uart_periph.h"

static const char *TAG = "hub";

#define U_HUB      UART_NUM_2
#define U_ALT      UART_NUM_3
#define PIN_TX     33
#define PIN_RX     32
#define PIN_TX_V6  37        // wiring v6 (= the P4's own USB chip: only used when the hub is heard on GPIO38)
#define PIN_RX_V6  38
#define MAX_INFLIGHT (44 * 1024)
#define BAND       16        // rows per piece

static SemaphoreHandle_t tx_lock, scr_lock, hello_sem, pong_sem, cam_sem;
static volatile bool started, connected;
static hub_info_t info;
static volatile bool have_info;
static volatile int64_t last_rx_us, last_input_us;
static hub_input_t inp;
static portMUX_TYPE in_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t baud = HUB_BAUD_START, bad_frames;
static volatile int rx_pin;
static hub_show_t show = {.rotation = 0, .backlight = 80, .pointer = HUB_PTR_CURSOR, .cursor_speed = 5, .cursor_style = 0,
                          .joy_flip = 0, .touch_on = 1, .rsv = 0, .cursor_x = -1, .cursor_y = -1};
static volatile bool show_dirty = true;
static int mode = HUB_MODE_CURSOR;

static int64_t us(void) { return esp_timer_get_time(); }

// ---------------------------------------------------------------- sending
static uint8_t seq_any;
static void send2(uint8_t type, uint8_t seq, const void *a, int alen, const void *b, int blen)
{
    int len = alen + blen;
    uint8_t hdr[HUB_HDR] = {HUB_SYNC0, HUB_SYNC1, type, seq, (uint8_t)len, (uint8_t)(len >> 8)};
    uint32_t crc = esp_rom_crc32_le(0, hdr + 2, 4);
    if (alen) crc = esp_rom_crc32_le(crc, a, alen);
    if (blen) crc = esp_rom_crc32_le(crc, b, blen);
    xSemaphoreTake(tx_lock, portMAX_DELAY);
    uart_write_bytes(U_HUB, hdr, HUB_HDR);
    if (alen) uart_write_bytes(U_HUB, a, alen);
    if (blen) uart_write_bytes(U_HUB, b, blen);
    uart_write_bytes(U_HUB, &crc, 4);
    xSemaphoreGive(tx_lock);
}
static void send(uint8_t type, const void *d, int len) { send2(type, seq_any++, d, len, NULL, 0); }

// ---------------------------------------------------------------- the screen: state
static uint16_t *remote;               // what the hub shows (rw x rh)
static int rw = 320, rh = 240;
static volatile bool force_all = true;
static uint8_t force_row[320];         // 1 = send this row again (lost), 2 = it was sent as JPEG (send it sharp later)
static volatile bool photo;
static int64_t last_jpeg_us;
static const uint16_t *last_fb;        // for repairs when the app doesn't draw again
static int last_w, last_h;
typedef struct { uint32_t bytes; uint16_t y0, y1; int64_t t; bool used; } fl_t;
static fl_t fl[256];
static volatile int inflight;
static uint8_t rect_seq;
static portMUX_TYPE fl_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t ack_sem;
static uint8_t *txbuf;                 // one packed piece
static volatile bool want_repair;

static void lost(int y0, int y1)
{
    for (int y = y0; y < y1 && y < 320; y++) force_row[y] = 1;
    want_repair = true;
}

static void got_answer(uint8_t s, bool ok)
{
    portENTER_CRITICAL(&fl_mux);
    fl_t f = fl[s];
    if (f.used) { inflight -= f.bytes; fl[s].used = false; }
    if (inflight < 0) inflight = 0;
    portEXIT_CRITICAL(&fl_mux);
    if (f.used && !ok) lost(f.y0, f.y1);
    xSemaphoreGive(ack_sem);
}

// waits until there is room for n more bytes on the way. Pieces without an answer for 400 ms count as lost.
static bool wait_room(int n)
{
    int64_t start = us();
    while (inflight + n > MAX_INFLIGHT)
    {
        xSemaphoreTake(ack_sem, pdMS_TO_TICKS(20));
        if (!connected) return false;
        if (us() - start > 400000)
        {
            portENTER_CRITICAL(&fl_mux);
            for (int i = 0; i < 256; i++)
                if (fl[i].used) { fl[i].used = false; for (int y = fl[i].y0; y < fl[i].y1 && y < 320; y++) force_row[y] = 1; }
            inflight = 0;
            portEXIT_CRITICAL(&fl_mux);
            want_repair = true;
            ESP_LOGW(TAG, "screen pieces without an answer: sending them again");
            return true;
        }
    }
    return true;
}

static void send_rect(int x, int y, int w, int h, int enc, const uint8_t *data, int len, int y0, int y1)
{
    wait_room(len + 16);
    hub_rect_t r = {.x = x, .y = y, .w = w, .h = h, .enc = enc, .flags = 0};
    uint8_t s = rect_seq++;
    portENTER_CRITICAL(&fl_mux);
    fl[s] = (fl_t){.bytes = len + 16, .y0 = y0, .y1 = y1, .t = us(), .used = true};
    inflight += len + 16;
    portEXIT_CRITICAL(&fl_mux);
    send2(HUB_RECT, s, &r, sizeof(r), data, len);
}

// ---------------------------------------------------------------- JPEG (the P4's own JPEG hardware)
static jpeg_encoder_handle_t jenc;
static uint8_t *jin, *jout;
static size_t jin_size, jout_size;
static bool jswap = true;              // the hardware wants RGB565 low byte first (checked once, see jpeg_check)

static bool jpeg_start(void)
{
    if (jenc) return true;
    jpeg_encode_engine_cfg_t ec = {.timeout_ms = 200};
    if (jpeg_new_encoder_engine(&ec, &jenc) != ESP_OK) return false;
    jpeg_encode_memory_alloc_cfg_t mi = {.buffer_direction = JPEG_ENC_ALLOC_INPUT_BUFFER};
    jin = jpeg_alloc_encoder_mem(320 * 240 * 2, &mi, &jin_size);
    jpeg_encode_memory_alloc_cfg_t mo = {.buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER};
    jout = jpeg_alloc_encoder_mem(HUB_MAX_DATA, &mo, &jout_size);
    if (!jin || !jout) { ESP_LOGE(TAG, "no memory for JPEG"); return false; }
    // Which byte order does the hardware want? Pack a red square, unpack it with the decoder, look at the color.
    jpeg_decoder_handle_t dec = NULL;
    jpeg_decode_engine_cfg_t dc = {.timeout_ms = 200};
    if (jpeg_new_decoder_engine(&dc, &dec) == ESP_OK)
    {
        uint16_t *p = (uint16_t *)jin;
        for (int i = 0; i < 16 * 16; i++) p[i] = 0xF800;    // red, low byte first
        jpeg_encode_cfg_t cfg = {.height = 16, .width = 16, .src_type = JPEG_ENCODE_IN_FORMAT_RGB565, .sub_sample = JPEG_DOWN_SAMPLING_YUV420, .image_quality = 90};
        uint32_t n = 0;
        jpeg_decode_memory_alloc_cfg_t mo2 = {.buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER};
        size_t osz = 0;
        uint8_t *o = jpeg_alloc_decoder_mem(16 * 16 * 3, &mo2, &osz);
        if (o && jpeg_encoder_process(jenc, &cfg, jin, 16 * 16 * 2, jout, jout_size, &n) == ESP_OK)
        {
            jpeg_decode_cfg_t d = {.output_format = JPEG_DECODE_OUT_FORMAT_RGB888, .rgb_order = JPEG_DEC_RGB_ELEMENT_ORDER_RGB};
            uint32_t got = 0;
            if (jpeg_decoder_process(dec, &d, jout, n, o, osz, &got) == ESP_OK)
            {
                int a = o[0], b = o[2];        // R and B of the first pixel (or the other way around)
                jswap = a > b;                 // came out red: low byte first was right -> swap our high-byte-first pixels
                ESP_LOGI(TAG, "JPEG hardware: test color %d,%d,%d -> %s", o[0], o[1], o[2], jswap ? "swap bytes" : "as is");
            }
        }
        if (o) free(o);
        jpeg_del_decoder_engine(dec);
    }
    return true;
}

// packs w x h pixels at (x, y) of fb as a JPEG into jout. Returns its size, 0 = failed.
static int jpeg_pack(const uint16_t *fb, int stride, int x, int y, int w, int h, int quality)
{
    if (!jpeg_start()) return 0;
    uint16_t *d = (uint16_t *)jin;
    for (int j = 0; j < h; j++)
    {
        const uint16_t *s = fb + (size_t)(y + j) * stride + x;
        if (jswap) for (int i = 0; i < w; i++) d[i] = (uint16_t)((s[i] >> 8) | (s[i] << 8));
        else memcpy(d, s, w * 2);
        d += w;
    }
    jpeg_encode_cfg_t cfg = {.height = h, .width = w, .src_type = JPEG_ENCODE_IN_FORMAT_RGB565, .sub_sample = JPEG_DOWN_SAMPLING_YUV420, .image_quality = quality};
    uint32_t n = 0;
    if (jpeg_encoder_process(jenc, &cfg, jin, w * h * 2, jout, jout_size, &n) != ESP_OK) return 0;
    return n;
}

// ---------------------------------------------------------------- the screen: sending what changed
static void send_band(const uint16_t *fb, int w, int x0, int x1, int y0, int y1)
{
    int bw = x1 - x0, bh = y1 - y0;
    int n = q16_encode(fb + (size_t)y0 * w + x0, w, bw, bh, txbuf);
    if (n >= bw * bh * 2)
    {
        for (int j = 0; j < bh; j++) memcpy(txbuf + j * bw * 2, fb + (size_t)(y0 + j) * w + x0, bw * 2);
        send_rect(x0, y0, bw, bh, HUB_ENC_RAW, txbuf, bw * bh * 2, y0, y1);
    }
    else send_rect(x0, y0, bw, bh, HUB_ENC_Q16, txbuf, n, y0, y1);
    for (int j = y0; j < y1; j++) memcpy(remote + (size_t)j * w + x0, fb + (size_t)j * w + x0, bw * 2);
}

// first and last changed pixel of a row (false = the row is the same)
static bool row_diff(const uint16_t *a, const uint16_t *b, int w, int *x0, int *x1)
{
    const uint32_t *pa = (const uint32_t *)a, *pb = (const uint32_t *)b;
    int n = w / 2, i = 0, j = n - 1;
    while (i < n && pa[i] == pb[i]) i++;
    if (i == n) return false;
    while (j > i && pa[j] == pb[j]) j--;
    *x0 = i * 2;
    *x1 = j * 2 + 2;
    return true;
}

static void screen_send(const uint16_t *fb, int w, int h, int y0, int y1, bool repair_only)
{
    if (w != rw || h != rh) { rw = w; rh = h; force_all = true; }
    if (force_all)
    {
        memset(force_row, 1, sizeof(force_row));
        force_all = false;
    }
    if (y0 < 0) y0 = 0;
    if (y1 > h) y1 = h;
    static int16_t cx0[320], cx1[320];
    int changed = 0, bx0 = w, bx1 = 0, by0 = h, by1 = 0;
    bool lossy_left = false;
    for (int y = y0; y < y1; y++)
    {
        int a, b;
        bool f = force_row[y] != 0;
        if (force_row[y] == 2) lossy_left = true;
        if (f) { a = 0; b = w; }
        else if (repair_only || !row_diff(fb + (size_t)y * w, remote + (size_t)y * w, w, &a, &b)) { cx0[y] = -1; continue; }
        cx0[y] = a;
        cx1[y] = b;
        changed++;
        if (a < bx0) bx0 = a;
        if (b > bx1) bx1 = b;
        if (y < by0) by0 = y;
        if (y + 1 > by1) by1 = y + 1;
    }
    if (!changed) return;
    // photos / videos: one JPEG of everything that changed (when it is a big part of the screen)
    bool use_jpeg = photo && !repair_only && changed >= 24 && (bx1 - bx0) * (by1 - by0) >= 64 * 64;
    if (use_jpeg)
    {
        int jx0 = bx0 & ~15, jx1 = (bx1 + 15) & ~15, jy0 = by0 & ~15, jy1 = (by1 + 15) & ~15;
        if (jx1 > w) jx1 = w;
        if (jy1 > h) jy1 = h;
        int q = 80, n = 0;
        while (q >= 40 && (n = jpeg_pack(fb, w, jx0, jy0, jx1 - jx0, jy1 - jy0, q)) > HUB_MAX_DATA - 32) q -= 15;
        if (n > 0 && n <= HUB_MAX_DATA - 32)
        {
            memcpy(txbuf, jout, n);
            send_rect(jx0, jy0, jx1 - jx0, jy1 - jy0, HUB_ENC_JPEG, txbuf, n, jy0, jy1);
            for (int j = jy0; j < jy1; j++)
            {
                memcpy(remote + (size_t)j * w + jx0, fb + (size_t)j * w + jx0, (jx1 - jx0) * 2);
                force_row[j] = 2;              // not exactly right on the screen: sent sharp once the picture stands still
            }
            last_jpeg_us = us();
            return;
        }
    }
    // pieces of up to BAND rows, lossless
    int y = y0;
    while (y < y1)
    {
        if (cx0[y] < 0) { y++; continue; }
        int s = y, a = cx0[y], b = cx1[y];
        while (y < y1 && cx0[y] >= 0 && y - s < BAND)
        {
            if (cx0[y] < a) a = cx0[y];
            if (cx1[y] > b) b = cx1[y];
            force_row[y] = 0;
            y++;
        }
        send_band(fb, w, a, b, s, y);
    }
    (void)lossy_left;
}

void hub_screen(const uint16_t *fb, int w, int h, int y0, int y1)
{
    if (!started || !remote) return;
    xSemaphoreTake(scr_lock, portMAX_DELAY);
    last_fb = fb;
    last_w = w;
    last_h = h;
    if (connected) screen_send(fb, w, h, y0, y1, false);
    else force_all = true;
    xSemaphoreGive(scr_lock);
}

void hub_screen_all(void) { force_all = true; want_repair = true; }
void hub_photo(bool on)
{
    if (photo && !on) { for (int y = 0; y < 320; y++) if (force_row[y] == 2) force_row[y] = 1; want_repair = true; }
    photo = on;
}

// ---------------------------------------------------------------- settings of the hub's screen
void hub_rotation(int rot, uint8_t madctl, int w, int h)
{
    if (show.rotation != rot || show.rsv != madctl) { show.rotation = rot; show.rsv = madctl; show_dirty = true; force_all = true; }
    rw = w;
    rh = h;
}
void hub_backlight(int percent)
{
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    if (show.backlight != percent) { show.backlight = percent; show_dirty = true; }
}
void hub_pointer_mode(int m)
{
    mode = m;
    uint8_t p = m == HUB_MODE_STICK ? HUB_PTR_OFF : HUB_PTR_CURSOR;
    if (show.pointer != p) { show.pointer = p; show_dirty = true; }
}
int hub_pointer_get(void) { return mode; }
void hub_cursor_style(int speed, int style)
{
    if (speed < 1) speed = 1;
    if (speed > 10) speed = 10;
    if (show.cursor_speed != speed || show.cursor_style != style) { show.cursor_speed = speed; show.cursor_style = style; show_dirty = true; }
}
void hub_cursor_move(int x, int y) { show.cursor_x = x; show.cursor_y = y; show_dirty = true; }
void hub_joy_flip(int joydir) { if (show.joy_flip != joydir) { show.joy_flip = joydir; show_dirty = true; } }
void hub_text(const char *msg) { if (started) send(HUB_TEXT, msg, strlen(msg)); }

// ---------------------------------------------------------------- what the hub measures
bool hub_input(hub_input_t *out)
{
    portENTER_CRITICAL(&in_mux);
    *out = inp;
    portEXIT_CRITICAL(&in_mux);
    return connected && us() - last_input_us < 300000;
}
bool hub_touch_raw(int *rx, int *ry)
{
    hub_input_t i;
    if (!hub_input(&i) || !i.touch) return false;
    *rx = i.touch_rx;
    *ry = i.touch_ry;
    return true;
}
int hub_joy_raw(int axis)
{
    hub_input_t i;
    if (!hub_input(&i) || mode == HUB_MODE_CURSOR) return 2048;
    return axis ? i.joy_y : i.joy_x;
}
bool hub_joy_click(void)
{
    hub_input_t i;
    return hub_input(&i) && i.joy_sw && mode != HUB_MODE_CURSOR;
}
bool hub_cursor(int *x, int *y, bool *down)
{
    hub_input_t i;
    if (!hub_input(&i) || mode != HUB_MODE_CURSOR) { if (down) *down = false; return false; }
    *x = i.cur_x;
    *y = i.cur_y;
    if (down) *down = i.cur_btn;
    return i.cur_vis || i.cur_btn;
}
bool hub_mpu(int16_t acc[3], int16_t gyro[3])
{
    hub_input_t i;
    if (!hub_input(&i) || !i.mpu_ok) return false;
    memcpy(acc, i.acc, 6);
    memcpy(gyro, i.gyro, 6);
    return true;
}

// ---------------------------------------------------------------- camera
static uint8_t *cam_buf;               // being filled
static uint8_t *cam_done;              // the newest complete picture
static uint32_t cam_fill_n, cam_fill_total, cam_fill_got, cam_done_len, cam_done_n;
static uint16_t cam_fill_w, cam_fill_h, cam_done_w, cam_done_h;
static portMUX_TYPE cam_mux = portMUX_INITIALIZER_UNLOCKED;
#define CAM_MAX (400 * 1024)

static void cam_piece(const uint8_t *d, int len)
{
    if (len < (int)sizeof(hub_camdata_t)) return;
    hub_camdata_t h;
    memcpy(&h, d, sizeof(h));
    d += sizeof(h);
    len -= sizeof(h);
    if (!cam_buf) cam_buf = heap_caps_malloc(CAM_MAX, MALLOC_CAP_SPIRAM);
    if (!cam_done) cam_done = heap_caps_malloc(CAM_MAX, MALLOC_CAP_SPIRAM);
    if (!cam_buf || !cam_done || h.total > CAM_MAX || h.offset + len > h.total) return;
    if (h.offset == 0 || h.number != cam_fill_n) { cam_fill_n = h.number; cam_fill_total = h.total; cam_fill_got = 0; cam_fill_w = h.w; cam_fill_h = h.h; }
    memcpy(cam_buf + h.offset, d, len);
    cam_fill_got += len;
    if (cam_fill_got >= cam_fill_total)
    {
        portENTER_CRITICAL(&cam_mux);
        uint8_t *t = cam_done;
        cam_done = cam_buf;
        cam_buf = t;
        cam_done_len = cam_fill_total;
        cam_done_n = cam_fill_n;
        cam_done_w = cam_fill_w;
        cam_done_h = cam_fill_h;
        portEXIT_CRITICAL(&cam_mux);
        cam_fill_got = 0;
        xSemaphoreGive(cam_sem);
    }
}

static bool cam_cmd(int op, int what, int value)
{
    if (!connected) return false;
    hub_cam_t c = {.op = op, .what = what, .value = value};
    send(HUB_CAM, &c, sizeof(c));
    return true;
}

static int cam_take(uint8_t *jpg, int max, uint16_t *w, uint16_t *h, uint32_t *number, uint32_t newer_than, int timeout_ms)
{
    int64_t end = us() + timeout_ms * 1000LL;
    while (1)
    {
        portENTER_CRITICAL(&cam_mux);
        bool fresh = cam_done_len && cam_done_n != newer_than;
        portEXIT_CRITICAL(&cam_mux);
        if (fresh) break;
        int64_t left = (end - us()) / 1000;
        if (left <= 0) return 0;
        xSemaphoreTake(cam_sem, pdMS_TO_TICKS(left));
    }
    // (copied while the next one fills the other buffer; a piece of the next one can't land here: the buffers swap
    //  only when that one is complete, and copying 20 KB takes far less than receiving one)
    portENTER_CRITICAL(&cam_mux);
    uint8_t *src = cam_done;
    int n = cam_done_len;
    if (w) *w = cam_done_w;
    if (h) *h = cam_done_h;
    if (number) *number = cam_done_n;
    portEXIT_CRITICAL(&cam_mux);
    if (n > max) return -1;
    memcpy(jpg, src, n);
    return n;
}

static uint32_t cam_last_n;
int hub_cam_frame(uint8_t *jpg, int max, uint16_t *w, uint16_t *h, int timeout_ms)
{
    uint32_t before = cam_done_n;
    if (!cam_cmd(HUB_CAM_FRAME, 0, 0)) return 0;
    return cam_take(jpg, max, w, h, &cam_last_n, before, timeout_ms);
}
bool hub_cam_stream(int size) { return size < 0 ? cam_cmd(HUB_CAM_STOP, 0, 0) : cam_cmd(HUB_CAM_STREAM, 0, size); }
int hub_cam_next(uint8_t *jpg, int max, uint16_t *w, uint16_t *h, uint32_t *number, int timeout_ms)
{
    return cam_take(jpg, max, w, h, number, number ? *number : 0, timeout_ms);
}
int hub_cam_photo(int size, uint8_t **out, uint16_t *w, uint16_t *h, int timeout_ms)
{
    uint32_t before = cam_done_n;
    if (!cam_cmd(HUB_CAM_PHOTO, 0, size)) return 0;
    uint8_t *b = heap_caps_malloc(CAM_MAX, MALLOC_CAP_SPIRAM);
    if (!b) return 0;
    int n = cam_take(b, CAM_MAX, w, h, NULL, before, timeout_ms);
    if (n <= 0) { free(b); return 0; }
    *out = b;
    return n;
}
bool hub_cam_set(int what, int value) { return cam_cmd(HUB_CAM_SET, what, value); }
bool hub_cam_ok(void) { return have_info && info.cam_ok; }

// ---------------------------------------------------------------- receiving
static void handle(uint8_t type, uint8_t seq, const uint8_t *d, int len)
{
    last_rx_us = us();
    switch (type)
    {
    case HUB_INFO:
        if (len >= (int)sizeof(info)) { memcpy(&info, d, sizeof(info)); have_info = true; }
        xSemaphoreGive(hello_sem);
        break;
    case HUB_INPUT:
        if (len >= (int)sizeof(hub_input_t))
        {
            portENTER_CRITICAL(&in_mux);
            memcpy(&inp, d, sizeof(inp));
            portEXIT_CRITICAL(&in_mux);
            last_input_us = us();
        }
        break;
    case HUB_ACK: if (len >= 1) got_answer(d[0], true); break;
    case HUB_NAK: if (len >= 1) got_answer(d[0], false); break;
    case HUB_CAMDATA: cam_piece(d, len); break;
    case HUB_PONG: xSemaphoreGive(pong_sem); break;
    case HUB_LOG: ESP_LOGI(TAG, "hub says: %.*s", len, (const char *)d); break;
    default: break;
    }
}

// read what came: wakes up at the first byte, then takes everything that is waiting (no waiting for a full buffer)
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

typedef struct { uint8_t hdr[HUB_HDR]; int have, need; uint8_t *buf; } parser_t;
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
        if (crc != want) { bad_frames++; continue; }
        if (!rx_pin)
        {
            rx_pin = pin;
            if (pin == PIN_RX_V6)
            {
                // the hub's wire is on GPIO38 (wiring v6): our answers then go out on GPIO37 too (no more log on the USB port)
                ESP_LOGW(TAG, "The hub is on GPIO38/37: those pins belong to the P4's USB chip. Please move the wires to 32/33.");
                uart_set_pin(U_HUB, PIN_TX_V6, PIN_RX_V6, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
            }
            else ESP_LOGI(TAG, "hub found on GPIO%d", pin);
        }
        if (pin == rx_pin) handle(p->hdr[2], p->hdr[3], p->buf, len);
    }
}

static void rx_task(void *arg)
{
    static parser_t pm, pa;
    pm.buf = heap_caps_malloc(HUB_MAX_DATA + HUB_TAIL, MALLOC_CAP_INTERNAL);
    pa.buf = heap_caps_malloc(HUB_MAX_DATA + HUB_TAIL, MALLOC_CAP_SPIRAM);
    // (uart_read_bytes(4096) waits the whole timeout when fewer bytes come: read_now wakes up at the first byte)
    uint8_t *b = heap_caps_malloc(4096, MALLOC_CAP_INTERNAL);
    bool alt = true;
    while (1)
    {
        int n = read_now(U_HUB, b, 4096, pdMS_TO_TICKS(alt ? 2 : 20));
        if (n > 0) feed(&pm, b, n, rx_pin == PIN_RX_V6 ? PIN_RX_V6 : PIN_RX);
        if (alt)
        {
            n = uart_read_bytes(U_ALT, b, 4096, 0);
            if (n > 0) feed(&pa, b, n, PIN_RX_V6);
            if (rx_pin)
            {
                uart_driver_delete(U_ALT);
                if (rx_pin != PIN_RX_V6) esp_rom_gpio_connect_in_signal(PIN_RX_V6, UART_PERIPH_SIGNAL(UART_NUM_0, SOC_UART_RX_PIN_IDX), 0);
                alt = false;
                pm.have = 0;
            }
        }
    }
}

static bool ping(int ms)
{
    xSemaphoreTake(pong_sem, 0);
    uint8_t pat[64];
    for (int i = 0; i < 64; i++) pat[i] = (uint8_t)(i * 37 + 11);
    send(HUB_PING, pat, sizeof(pat));
    return xSemaphoreTake(pong_sem, pdMS_TO_TICKS(ms)) == pdTRUE;
}

static void set_baud(uint32_t b)
{
    uart_wait_tx_done(U_HUB, pdMS_TO_TICKS(100));
    baud = b;
    uart_set_baudrate(U_HUB, b);
}

static int ping_test(int *bad)
{
    int good = 0;
    uint32_t bad0 = bad_frames;
    for (int k = 0; k < 8; k++) good += ping(100);
    *bad = (int)(bad_frames - bad0);
    return good;
}

// another speed: ask, switch, test. The hub's "OK" can get lost while it switches anyway, so the new speed is
// always tested. Bad -> back to the start speed (the hub goes back by itself after 2 s of silence).
// When even the start speed loses messages (long or loose wires), slower speeds are tried instead of faster ones.
static void speed_up(void)
{
    static const uint32_t fast[] = {5000000, 4000000, 3000000}, slow[] = {1000000, 500000, 230400};
    int bad, good = ping_test(&bad);
    ESP_LOGI(TAG, "link test at %d baud: %d of 8 answers, %d broken", HUB_BAUD_START, good, bad);
    bool weak = good < 7 || bad > 1;
    const uint32_t *list = weak ? slow : fast;
    for (int i = 0; i < 3; i++)
    {
        uint32_t b = list[i];
        xSemaphoreTake(pong_sem, 0);
        send(HUB_BAUD, &b, 4);
        bool ok = xSemaphoreTake(pong_sem, pdMS_TO_TICKS(300)) == pdTRUE;
        set_baud(b);
        vTaskDelay(pdMS_TO_TICKS(20));
        good = ping_test(&bad);
        if (good >= 7 && bad <= 1) { ESP_LOGI(TAG, "link at %lu baud (%d broken)", (unsigned long)b, bad); return; }
        ESP_LOGW(TAG, "%lu baud: %s, %d of 8 answers, %d broken: trying the next speed", (unsigned long)b, ok ? "hub said OK" : "no OK from the hub",
                 good, bad);
        set_baud(HUB_BAUD_START);
        vTaskDelay(pdMS_TO_TICKS(2300));     // the hub goes back to the start speed after 2 s
        if (!ping(200) && !ping(200)) { ESP_LOGW(TAG, "no answer at the start speed after the test"); return; }
    }
    if (weak) ESP_LOGW(TAG, "the link wires lose messages even slowly: check the 3 link wires and GND");
}

static void link_task(void *arg)
{
    int64_t last_show = 0;
    while (1)
    {
        if (!connected)
        {
            set_baud(HUB_BAUD_START);
            hub_hello_t h = {.version = HUB_VERSION, .max_baud = 5000000};
            xSemaphoreTake(hello_sem, 0);
            send(HUB_HELLO, &h, sizeof(h));
            if (xSemaphoreTake(hello_sem, pdMS_TO_TICKS(300)) == pdTRUE)
            {
                ESP_LOGI(TAG, "hub: %s v%d, screen %d touch %d motion %d camera %d (%s) joystick %d", info.name, info.version, info.lcd_ok,
                         info.touch_ok, info.mpu_ok, info.cam_ok, info.cam_name, info.joy_ok);
                speed_up();
                connected = true;
                last_input_us = us();
                show_dirty = true;
                force_all = true;
                want_repair = true;
                portENTER_CRITICAL(&fl_mux);
                for (int i = 0; i < 256; i++) fl[i].used = false;
                inflight = 0;
                portEXIT_CRITICAL(&fl_mux);
            }
            continue;
        }
        // keep in touch: the screen settings twice a second (the hub knows from that the P4 is alive)
        int64_t t = us();
        if (show_dirty || t - last_show > 500000)
        {
            show_dirty = false;
            send(HUB_SHOW, &show, sizeof(show));
            show.cursor_x = show.cursor_y = -1;
            last_show = t;
        }
        // nothing from the hub for 1.5 s: it restarted or a wire came off
        if (t - last_rx_us > 1500000)
        {
            ESP_LOGW(TAG, "hub silent at %lu baud (broken messages so far: %lu): looking for it again", (unsigned long)baud,
                     (unsigned long)bad_frames);
            connected = false;
            continue;
        }
        // repairs: lost pieces, and JPEG parts that should be sharp now that the picture stands still
        bool sharpen = !photo || t - last_jpeg_us > 400000;
        if ((want_repair || sharpen) && last_fb && xSemaphoreTake(scr_lock, 0) == pdTRUE)
        {
            bool any = force_all;
            for (int y = 0; y < last_h && !any; y++) if (force_row[y] == 1 || (sharpen && force_row[y] == 2)) any = true;
            if (any)
            {
                if (sharpen) for (int y = 0; y < last_h; y++) if (force_row[y] == 2) force_row[y] = 1;
                want_repair = false;
                screen_send(last_fb, last_w, last_h, 0, last_h, true);
            }
            else want_repair = false;
            xSemaphoreGive(scr_lock);
        }
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

bool hub_start(int wait_ms)
{
    if (!started)
    {
        tx_lock = xSemaphoreCreateMutex();
        scr_lock = xSemaphoreCreateMutex();
        hello_sem = xSemaphoreCreateBinary();
        pong_sem = xSemaphoreCreateBinary();
        cam_sem = xSemaphoreCreateBinary();
        ack_sem = xSemaphoreCreateBinary();
        remote = heap_caps_aligned_calloc(16, 320 * 240, 2, MALLOC_CAP_SPIRAM);
        txbuf = heap_caps_malloc(HUB_MAX_DATA, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!txbuf) txbuf = heap_caps_malloc(HUB_MAX_DATA, MALLOC_CAP_SPIRAM);
        uart_config_t uc = {.baud_rate = HUB_BAUD_START, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
                            .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT};
        uart_driver_install(U_HUB, 32 * 1024, 48 * 1024, 0, NULL, 0);
        uart_param_config(U_HUB, &uc);
        uart_set_pin(U_HUB, PIN_TX, PIN_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
        uart_set_rx_full_threshold(U_HUB, 64);
        uart_set_rx_timeout(U_HUB, 3);
        // also listen on GPIO38 (wiring v6). Only listen: the P4's USB chip drives that pin too.
        if (uart_driver_install(U_ALT, 8 * 1024, 0, 0, NULL, 0) == ESP_OK)
        {
            uart_param_config(U_ALT, &uc);
            uart_set_pin(U_ALT, UART_PIN_NO_CHANGE, PIN_RX_V6, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
            // that made GPIO38 a plain pin: the USB port's serial line (UART0) listens there through the matrix again
            esp_rom_gpio_connect_in_signal(PIN_RX_V6, UART_PERIPH_SIGNAL(UART_NUM_0, SOC_UART_RX_PIN_IDX), 0);
        }
        started = true;
        xTaskCreatePinnedToCore(rx_task, "hub_rx", 6144, NULL, 15, NULL, 0);
        xTaskCreatePinnedToCore(link_task, "hub", 6144, NULL, 9, NULL, 0);
    }
    int64_t end = us() + wait_ms * 1000LL;
    while (!connected && us() < end) vTaskDelay(pdMS_TO_TICKS(10));
    return connected;
}

bool hub_ok(void) { return connected; }
const hub_info_t *hub_info(void) { return have_info ? &info : NULL; }
uint32_t hub_baud(void) { return baud; }
int hub_rx_pin(void) { return rx_pin; }
uint32_t hub_bad_frames(void) { return bad_frames; }
