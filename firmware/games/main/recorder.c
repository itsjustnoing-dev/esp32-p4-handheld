// The camera's video recorder: the live pictures from the hub (JPEG) become an H.264 .mp4 on the SD card,
// with the microphone's sound (AAC) when that is switched on.
//
//   hub camera (JPEG 320x240) -> decode (esp_new_jpeg) -> P4 H.264 hardware encoder -> mp4w.c -> /sd/recordings/video/VID_0001.mp4
//
// Slow motion: the film plays 2.4 times slower. Time-lapse: one picture every few seconds, played at 24 a second.
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <sys/stat.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "link.h"
#include "mp4w.h"
#include "esp_jpeg_dec.h"
#include "esp_h264_enc_single_hw.h"
#include "esp_h264_alloc.h"
#include "encoder/impl/esp_aac_enc.h"

static const char *TAG = "rec";

bool micrec_begin(void);                 // app_mic.c
int micrec_take(int16_t *out, int max);
void micrec_end(void);

#define VW 320
#define VH 240
#define FPS 25
#define JPG_MAX (96 * 1024)
#define MIC_RATE 22050

static lk_rec_t rec;
static int64_t t0;
static int interval_ms;
static bool want_sound;
static volatile bool run, busy;

bool rec_running(void) { return busy; }
void rec_want_sound(bool on) { want_sound = on; }

typedef struct {
    mp4w_t *mp4;
    esp_h264_enc_handle_t enc;
    uint8_t *yuv, *out;
    uint32_t yuv_len, out_len;
    void *aac;
    int aac_in, aac_out;
    int16_t *pcm;
    int pcm_n;
    uint8_t *aac_buf;
} rec_ctx_t;

static void sound_step(rec_ctx_t *c)
{
    if (!c->aac) return;
    int room = c->aac_in / 2 * 4 - c->pcm_n;
    if (room > 0) c->pcm_n += micrec_take(c->pcm + c->pcm_n, room);
    int frame = c->aac_in / 2;
    while (c->pcm_n >= frame)
    {
        esp_audio_enc_in_frame_t in = {.buffer = (uint8_t *)c->pcm, .len = c->aac_in};
        esp_audio_enc_out_frame_t out = {.buffer = c->aac_buf, .len = c->aac_out};
        if (esp_aac_enc_process(c->aac, &in, &out) == ESP_AUDIO_ERR_OK && out.encoded_bytes)
            mp4w_audio(c->mp4, c->aac_buf, out.encoded_bytes);
        memmove(c->pcm, c->pcm + frame, (c->pcm_n - frame) * 2);
        c->pcm_n -= frame;
    }
}

static void rec_task(void *arg)
{
    rec_ctx_t *c = arg;
    uint8_t *jpg = heap_caps_malloc(JPG_MAX, MALLOC_CAP_SPIRAM);
    jpeg_dec_handle_t dec = NULL;
    jpeg_dec_config_t cfg = DEFAULT_JPEG_DEC_CONFIG();
    cfg.output_type = JPEG_PIXEL_FORMAT_RGB565_LE;
    if (!jpg || jpeg_dec_open(&cfg, &dec) != JPEG_ERR_OK) run = false;
    uint32_t num = 0, frames = 0;
    int64_t due = esp_timer_get_time(), last_ms = -1000;
    while (run)
    {
        sound_step(c);
        int64_t now = esp_timer_get_time();
        if (rec.mode == LKR_TIMELAPSE && now < due) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
        int n = link_cam_frame(jpg, JPG_MAX, &num, NULL);
        if (n <= 0) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
        int64_t ms = (esp_timer_get_time() - t0) / 1000;
        if (rec.mode != LKR_TIMELAPSE && ms - last_ms < 1000 / FPS - 5) continue;   // not more than 25 a second
        last_ms = ms;
        jpeg_dec_io_t io = {.inbuf = jpg, .inbuf_len = n, .outbuf = c->yuv};
        jpeg_dec_header_info_t hi;
        if (jpeg_dec_parse_header(dec, &io, &hi) != JPEG_ERR_OK || hi.width != VW || hi.height != VH) continue;
        if (jpeg_dec_process(dec, &io) != JPEG_ERR_OK) continue;
        uint32_t t;                                       // when the picture shows in the film
        if (rec.mode == LKR_TIMELAPSE) { t = frames * 1000 / 24; due += interval_ms * 1000LL; if (due < now) due = now; }
        else if (rec.mode == LKR_SLOWMO) t = ms * 24 / 10;
        else t = ms;
        esp_h264_enc_in_frame_t in = {.raw_data = {.buffer = c->yuv, .len = c->yuv_len}, .pts = t};
        esp_h264_enc_out_frame_t out = {.raw_data = {.buffer = c->out, .len = c->out_len}};
        if (esp_h264_enc_process(c->enc, &in, &out) != ESP_H264_ERR_OK || !out.length) continue;
        if (!mp4w_video(c->mp4, c->out, out.length, t)) { ESP_LOGW(TAG, "the card is full?"); break; }
        frames++;
        rec.frames = frames;
        rec.bytes = mp4w_bytes(c->mp4);
    }
    sound_step(c);
    if (dec) jpeg_dec_close(dec);
    free(jpg);
    run = false;
    busy = false;
    vTaskDelete(NULL);
}

static rec_ctx_t ctx;

static void free_ctx(rec_ctx_t *c)
{
    if (c->enc) { esp_h264_enc_close(c->enc); esp_h264_enc_del(c->enc); }
    if (c->aac) esp_aac_enc_close(c->aac);
    if (c->aac) micrec_end();
    free(c->yuv); free(c->out); free(c->pcm); free(c->aac_buf);
    memset(c, 0, sizeof(*c));
}

bool link_rec_start(int mode, int interval, char *path_out, int path_size)
{
    if (busy) return false;
    rec_ctx_t *c = &ctx;
    memset(c, 0, sizeof(*c));
    memset(&rec, 0, sizeof(rec));
    const char *prefix = mode == LKR_SLOWMO ? "SLOWMO_" : mode == LKR_TIMELAPSE ? "TIMELAPSE_" : "VID_";
    // camera videos go into recordings/video, time-lapses into recordings/timelapse
    const char *dir = mode == LKR_TIMELAPSE ? "/sd/recordings/timelapse" : "/sd/recordings/video";
    mkdir("/sd/recordings", 0777);
    mkdir(dir, 0777);
    snprintf(rec.path, sizeof(rec.path), "%s/%s%04d.mp4", dir + 3, prefix, link_next_number(dir, prefix));
    char path[64];
    snprintf(path, sizeof(path), "/sd%s", rec.path);
    if (!link_cam_live()) return false;

    // the H.264 encoder (hardware): RGB565 in, about 300 kbit/s out
    esp_h264_enc_cfg_hw_t ec = {
        .pic_type = ESP_H264_RAW_FMT_RGB565_LE, .gop = FPS, .fps = FPS,
        .res = {.width = VW, .height = VH},
        .rc = {.bitrate = VW * VH * FPS / 6, .qp_min = 22, .qp_max = 38},
    };
    c->yuv = esp_h264_aligned_calloc(16, 1, VW * VH * 2, &c->yuv_len, ESP_H264_MEM_SPIRAM);
    c->out = esp_h264_aligned_calloc(16, 1, VW * VH * 2, &c->out_len, ESP_H264_MEM_SPIRAM);
    if (!c->yuv || !c->out || esp_h264_enc_hw_new(&ec, &c->enc) != ESP_H264_ERR_OK || esp_h264_enc_open(c->enc) != ESP_H264_ERR_OK)
    {
        ESP_LOGE(TAG, "no H.264 encoder");
        free_ctx(c);
        return false;
    }
    c->yuv_len = VW * VH * 2;
    // the sound (only for normal videos)
    bool sound = want_sound && mode == LKR_VIDEO && micrec_begin();
    if (sound)
    {
        esp_aac_enc_config_t ac = ESP_AAC_ENC_CONFIG_DEFAULT();
        ac.sample_rate = MIC_RATE;
        ac.channel = 1;
        ac.bitrate = 48000;
        ac.adts_used = false;
        if (esp_aac_enc_open(&ac, sizeof(ac), &c->aac) == ESP_AUDIO_ERR_OK &&
            esp_aac_enc_get_frame_size(c->aac, &c->aac_in, &c->aac_out) == ESP_AUDIO_ERR_OK)
        {
            c->pcm = heap_caps_malloc(c->aac_in * 4, MALLOC_CAP_SPIRAM);
            c->aac_buf = heap_caps_malloc(c->aac_out + 64, MALLOC_CAP_SPIRAM);
        }
        if (!c->pcm || !c->aac_buf)
        {
            if (c->aac) esp_aac_enc_close(c->aac);
            c->aac = NULL;
            micrec_end();
            sound = false;
        }
    }
    c->mp4 = mp4w_open(path, VW, VH, sound ? MIC_RATE : 0, 1);
    if (!c->mp4) { free_ctx(c); return false; }
    rec.mode = mode;
    interval_ms = interval < 100 ? 100 : interval;
    t0 = esp_timer_get_time();
    run = busy = true;
    if (xTaskCreatePinnedToCore(rec_task, "rec", 8192, c, 6, NULL, 0) != pdPASS)
    {
        run = busy = false;
        mp4w_close(c->mp4);
        free_ctx(c);
        rec.mode = LKR_NONE;
        return false;
    }
    if (path_out) snprintf(path_out, path_size, "%s", path);
    ESP_LOGI(TAG, "recording %s%s", path, sound ? " with sound" : "");
    return true;
}

bool link_rec_status(lk_rec_t *out)
{
    if (rec.mode && !busy && ctx.mp4)                // it stopped by itself (the card is full): finish the file
    {
        mp4w_close(ctx.mp4);
        free_ctx(&ctx);
        rec.mode = LKR_NONE;
    }
    if (rec.mode) rec.ms = (esp_timer_get_time() - t0) / 1000;
    if (out) *out = rec;
    return true;
}

bool link_rec_stop(lk_rec_t *out)
{
    if (!rec.mode) { link_rec_status(out); return true; }
    rec.ms = (esp_timer_get_time() - t0) / 1000;
    run = false;
    for (int i = 0; i < 300 && busy; i++) vTaskDelay(pdMS_TO_TICKS(10));
    bool ok = ctx.mp4 && mp4w_close(ctx.mp4);
    ctx.mp4 = NULL;
    free_ctx(&ctx);
    if (out) *out = rec;
    rec.mode = LKR_NONE;
    return ok;
}
