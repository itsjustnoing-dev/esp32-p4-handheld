// The videos dropped into /sd/inputs: made ready for this device (see common/inbox.h).
//   H.264 chosen: a file this board plays already is only moved to /sd/videos. A bigger one (but simple enough to
//                 read: "baseline" H.264) is made smaller: decoded, then H.264 again by the P4's hardware encoder,
//                 the sound (AAC) copied over unchanged -> NAME.mp4
//   MJPEG chosen: every picture becomes a JPEG (320x240) -> NAME.mjpeg, the sound -> NAME.wav, the speed -> NAME.fps
// Videos this board can't read at all ("High" profile, most phone videos) go to inputs/need-pc.
// The originals of converted videos go to inputs/originals (nothing is deleted).
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <dirent.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "nvs.h"
#include "board.h"
#include "lcd.h"
#include "gfx.h"
#include "font.h"
#include "input.h"
#include "inbox.h"
#include "mp4.h"
#include "mp4w.h"
#ifdef HAVE_MP4
#include "esp_jpeg_enc.h"
#include "esp_h264_enc_single_hw.h"
#include "esp_h264_alloc.h"
#include "esp_aac_dec.h"
#endif

static const char *TAG = "inbox";
#define VIDEOS "/sd/videos"

// ---------------------------------------------------------------- the screen
static char cur_name[64];
static int file_no, file_n;
static int64_t t_start;
static bool cancel;

static void show(int pct, const char *what)
{
    static int64_t last;
    int64_t now = esp_timer_get_time();
    if (pct < 100 && pct > 0 && now - last < 150000) return;
    last = now;
    gfx_clear(HEX(0x0B1422));
    gfx_text_center(SCREEN_W / 2, 22, "New videos", &font_bold, HEX(0x39D6C2));
    char t[80];
    snprintf(t, sizeof(t), "Video %d of %d", file_no, file_n);
    gfx_text_center(SCREEN_W / 2, 56, t, &font_bold_s, HEX(0xE8F0FA));
    gfx_text_center(SCREEN_W / 2, 80, cur_name, &font_small, HEX(0x91A9C2));
    gfx_round_rect(30, 112, SCREEN_W - 60, 14, 7, HEX(0x1E2A3C));
    gfx_round_rect(30, 112, (SCREEN_W - 60) * (pct < 0 ? 0 : pct > 100 ? 100 : pct) / 100 + 1, 14, 7, HEX(0x39D6C2));
    snprintf(t, sizeof(t), "%d%%  -  %s", pct, what);
    gfx_text_center(SCREEN_W / 2, 136, t, &font_small, HEX(0xC8D6E6));
    int s = (now - t_start) / 1000000;
    snprintf(t, sizeof(t), "%d:%02d", s / 60, s % 60);
    gfx_text_center(SCREEN_W / 2, 160, t, &font_small, HEX(0x6A7E96));
    gfx_text_center(SCREEN_W / 2, 214, "B = stop (the rest waits for next time)", &font_small, HEX(0x6A7E96));
    lcd_flush();
    input_event_t ev;
    while ((ev = input_poll()) != EV_NONE) if (ev == EV_BACK || ev == EV_STOP || ev == EV_EXIT) cancel = true;
}

static void note(const char *dir, const char *name, const char *why)
{
    char p[300];
    snprintf(p, sizeof(p), "%s/%s.txt", dir, name);
    FILE *f = fopen(p, "w");
    if (f) { fprintf(f, "%s\r\n\r\nOn the PC: pc\\tools\\convert-videos.ps1 makes it right, then put it in inputs again.\r\n", why); fclose(f); }
}

// a free name in /sd/videos: base + ext (" (2)" when taken)
static void free_name(const char *base, const char *ext, char *out, int n)
{
    struct stat st;
    snprintf(out, n, VIDEOS "/%s%s", base, ext);
    for (int k = 2; stat(out, &st) == 0 && k < 1000; k++) snprintf(out, n, VIDEOS "/%s (%d)%s", base, k, ext);
}

#ifdef HAVE_MP4
static void swap_into(const uint16_t *src, uint16_t *dst, int n)
{
    for (int i = 0; i < n; i++) dst[i] = __builtin_bswap16(src[i]);
}

static int src_fps(const mp4_track_t *v)
{
    double sec = mp4_time(v, v->n);
    int fps = sec > 0 ? (int)(v->n / sec + 0.5) : 25;
    return fps < 5 ? 5 : fps > 30 ? 30 : fps;
}

// ---------------------------------------------------------------- -> H.264 .mp4 (smaller)
static bool to_h264(mp4_t *m, const char *out_path)
{
    const mp4_track_t *v = &m->video, *a = &m->audio;
    int ow = 512, oh = 288;                          // wide videos
    if (v->w * 3 < v->h * 4 + v->h / 2) { ow = 384; oh = 288; }   // (about 4:3)
    int fps = src_fps(v);
    h264_player_t *dec = h264_open();
    esp_h264_enc_handle_t enc = NULL;
    esp_h264_enc_cfg_hw_t ec = {.pic_type = ESP_H264_RAW_FMT_RGB565_LE, .gop = fps, .fps = fps, .res = {.width = ow, .height = oh},
                                .rc = {.bitrate = ow * oh * fps / 7, .qp_min = 22, .qp_max = 38}};
    uint32_t in_len = 0, out_len = 0;
    uint8_t *in = esp_h264_aligned_calloc(16, 1, ow * oh * 2, &in_len, ESP_H264_MEM_SPIRAM);
    uint8_t *outb = esp_h264_aligned_calloc(16, 1, ow * oh * 2, &out_len, ESP_H264_MEM_SPIRAM);
    uint16_t *rgb = heap_caps_malloc(ow * oh * 2, MALLOC_CAP_SPIRAM);
    uint8_t *abuf = heap_caps_malloc(32768, MALLOC_CAP_SPIRAM);
    int arate = a->timescale >= 8000 && a->timescale <= 96000 ? (int)a->timescale : a->rate;
    mp4w_t *w = NULL;
    bool ok = dec && in && outb && rgb && abuf && esp_h264_enc_hw_new(&ec, &enc) == ESP_H264_ERR_OK && esp_h264_enc_open(enc) == ESP_H264_ERR_OK;
    if (ok) w = mp4w_open(out_path, ow, oh, a->n ? arate : 0, a->channels > 1 ? 2 : 1);
    ok = ok && w;
    uint32_t ai = 0;
    for (uint32_t i = 0; ok && i < v->n && !cancel; i++)
    {
        int len = 0;
        uint8_t *pic = mp4_read_picture(m, i, &len);
        if (!pic) continue;
        bool got = h264_picture(dec, pic, len, v, rgb, ow, oh);
        free(pic);
        uint32_t ms = (uint32_t)(mp4_time(v, i) * 1000);
        if (got)
        {
            swap_into(rgb, (uint16_t *)in, ow * oh);
            esp_h264_enc_in_frame_t fi = {.raw_data = {.buffer = in, .len = ow * oh * 2}, .pts = ms};
            esp_h264_enc_out_frame_t fo = {.raw_data = {.buffer = outb, .len = out_len}};
            if (esp_h264_enc_process(enc, &fi, &fo) == ESP_H264_ERR_OK && fo.length) ok = mp4w_video(w, outb, fo.length, ms);
        }
        // the sound up to this picture, copied as it is
        while (ok && ai < a->n && mp4_time(a, ai) * 1000 <= ms + 200)
        {
            uint32_t sz = a->size[ai];
            if (sz && sz <= 32768 && !fseek(m->f, a->off[ai], SEEK_SET) && fread(abuf, 1, sz, m->f) == sz) ok = mp4w_audio(w, abuf, sz);
            ai++;
        }
        show(i * 100 / v->n, "making it H.264");
    }
    while (ok && !cancel && ai < a->n)
    {
        uint32_t sz = a->size[ai];
        if (sz && sz <= 32768 && !fseek(m->f, a->off[ai], SEEK_SET) && fread(abuf, 1, sz, m->f) == sz) ok = mp4w_audio(w, abuf, sz);
        ai++;
    }
    if (w && !mp4w_close(w)) ok = false;
    if (enc) { esp_h264_enc_close(enc); esp_h264_enc_del(enc); }
    if (dec) h264_close(dec);
    free(in); free(outb); free(rgb); free(abuf);
    return ok && !cancel;
}

// ---------------------------------------------------------------- -> .mjpeg + .wav + .fps
static void wav_head(FILE *f, int rate, int ch, uint32_t bytes)
{
    uint8_t h[44];
    memcpy(h, "RIFF", 4);
    uint32_t v = 36 + bytes; memcpy(h + 4, &v, 4);
    memcpy(h + 8, "WAVEfmt ", 8);
    v = 16; memcpy(h + 16, &v, 4);
    uint16_t s = 1; memcpy(h + 20, &s, 2);
    s = ch; memcpy(h + 22, &s, 2);
    v = rate; memcpy(h + 24, &v, 4);
    v = rate * ch * 2; memcpy(h + 28, &v, 4);
    s = ch * 2; memcpy(h + 32, &s, 2);
    s = 16; memcpy(h + 34, &s, 2);
    memcpy(h + 36, "data", 4);
    memcpy(h + 40, &bytes, 4);
    fseek(f, 0, SEEK_SET);
    fwrite(h, 1, 44, f);
}

static bool sound_to_wav(mp4_t *m, const char *path)
{
    const mp4_track_t *a = &m->audio;
    void *dec = NULL;
    esp_aac_dec_cfg_t c = {.sample_rate = a->rate, .channel = a->channels, .bits_per_sample = 16, .no_adts_header = true,
                           .aac_plus_enable = a->aot == 5 || a->aot == 29};
    if (esp_aac_dec_open(&c, sizeof(c), &dec) != ESP_AUDIO_ERR_OK) return false;
    FILE *f = fopen(path, "wb");
    uint8_t *in = heap_caps_malloc(32768, MALLOC_CAP_SPIRAM);
    int pcm_bytes = 16384;
    uint8_t *pcm = heap_caps_malloc(pcm_bytes, MALLOC_CAP_SPIRAM);
    bool ok = f && in && pcm;
    if (f) { setvbuf(f, NULL, _IOFBF, 16384); wav_head(f, 44100, 2, 0); }
    uint32_t bytes = 0;
    int rate = a->rate, ch = a->channels;
    for (uint32_t i = 0; ok && i < a->n && !cancel; i++)
    {
        uint32_t sz = a->size[i];
        if (!sz || sz > 32768 || fseek(m->f, a->off[i], SEEK_SET) || fread(in, 1, sz, m->f) != sz) continue;
        esp_audio_dec_in_raw_t raw = {.buffer = in, .len = sz};
        esp_audio_dec_out_frame_t out = {.buffer = pcm, .len = pcm_bytes};
        esp_audio_dec_info_t di = {0};
        esp_audio_err_t e = esp_aac_dec_decode(dec, &raw, &out, &di);
        if (e == ESP_AUDIO_ERR_BUFF_NOT_ENOUGH && out.needed_size < 200000)
        {
            uint8_t *n = heap_caps_realloc(pcm, out.needed_size, MALLOC_CAP_SPIRAM);
            if (!n) break;
            pcm = n; pcm_bytes = out.needed_size;
            out = (esp_audio_dec_out_frame_t){.buffer = pcm, .len = pcm_bytes};
            raw = (esp_audio_dec_in_raw_t){.buffer = in, .len = sz};
            e = esp_aac_dec_decode(dec, &raw, &out, &di);
        }
        if (e != ESP_AUDIO_ERR_OK || !out.decoded_size) continue;
        if (di.sample_rate) rate = di.sample_rate;
        if (di.channel) ch = di.channel;
        ok = fwrite(pcm, 1, out.decoded_size, f) == out.decoded_size;
        bytes += out.decoded_size;
        if (i % 64 == 0) show(80 + i * 20 / a->n, "the sound");
    }
    if (f) { wav_head(f, rate, ch, bytes); if (fclose(f) != 0) ok = false; }
    esp_aac_dec_close(dec);
    free(in); free(pcm);
    return ok && !cancel;
}

static bool to_mjpeg(mp4_t *m, const char *out_path, const char *wav_path, const char *fps_path)
{
    const mp4_track_t *v = &m->video;
    const int ow = 320, oh = 240;
    h264_player_t *dec = h264_open();
    uint16_t *rgb = jpeg_calloc_align(ow * oh * 2, 16);
    uint8_t *jpg = heap_caps_malloc(96 * 1024, MALLOC_CAP_SPIRAM);
    jpeg_enc_handle_t je = NULL;
    jpeg_enc_config_t jc = DEFAULT_JPEG_ENC_CONFIG();
    jc.width = ow; jc.height = oh; jc.src_type = JPEG_PIXEL_FORMAT_RGB565_BE; jc.subsampling = JPEG_SUBSAMPLE_420; jc.quality = 75;
    FILE *f = fopen(out_path, "wb");
    bool ok = dec && rgb && jpg && f && jpeg_enc_open(&jc, &je) == JPEG_ERR_OK;
    if (f) setvbuf(f, NULL, _IOFBF, 32768);
    uint32_t frames = 0;
    for (uint32_t i = 0; ok && i < v->n && !cancel; i++)
    {
        int len = 0;
        uint8_t *pic = mp4_read_picture(m, i, &len);
        if (!pic) continue;
        bool got = h264_picture(dec, pic, len, v, rgb, ow, oh);
        free(pic);
        int n = 0;
        if (got && jpeg_enc_process(je, (uint8_t *)rgb, ow * oh * 2, jpg, 96 * 1024, &n) == JPEG_ERR_OK && n > 0)
        {
            ok = fwrite(jpg, 1, n, f) == (size_t)n;
            frames++;
        }
        show(i * (m->audio.n ? 80 : 100) / v->n, "making it MJPEG");
    }
    if (f && fclose(f) != 0) ok = false;
    if (je) jpeg_enc_close(je);
    if (dec) h264_close(dec);
    free(rgb); free(jpg);
    if (!ok || cancel || !frames) return false;
    // the speed: the pictures per second of the original
    double sec = mp4_time(v, v->n);
    int fps = sec > 0 ? (int)(frames / sec + 0.5) : 24;
    if (fps < 1) fps = 1;
    if (fps > 60) fps = 60;
    FILE *ff = fopen(fps_path, "w");
    if (ff) { fprintf(ff, "%d\n", fps); fclose(ff); }
    if (m->audio.n && !sound_to_wav(m, wav_path)) { remove(wav_path); return !cancel; }   // (no sound is OK)
    return true;
}
#endif

// ---------------------------------------------------------------- one video
static void one_video(const char *name, int fmt)
{
    char src[300], base[200];
    snprintf(src, sizeof(src), INBOX_DIR "/%s", name);
    snprintf(base, sizeof(base), "%s", name);
    char *dot = strrchr(base, '.');
    if (dot) *dot = 0;
    snprintf(cur_name, sizeof(cur_name), "%s", name);
    show(0, "reading");
    // (if the device stops in the middle, this file goes to need-pc next time)
    nvs_handle_t h;
    if (nvs_open("bootmenu", NVS_READWRITE, &h) == ESP_OK) { nvs_set_str(h, "inbox_cur", name); nvs_commit(h); nvs_close(h); }
#ifdef HAVE_MP4
    char err[96] = "";
    mp4_t *m = mp4_open(src, true, true, err, sizeof(err));
    const char *why = NULL;
    if (!m || !m->video.n) why = err[0] ? err : "No pictures found in this file.";
    else if (m->video.profile != 66 || m->video.cabac)
        why = "This video is H.264 'Main' or 'High' (phones and PCs make those). This board can only read 'Baseline'.";
    if (why)
    {
        if (m) mp4_close(m);
        inbox_move(INBOX_DIR, name, INBOX_DIR "/need-pc", NULL, 0);
        note(INBOX_DIR "/need-pc", name, why);
        ESP_LOGW(TAG, "%s: %s", name, why);
    }
    else if (fmt == INBOX_H264 && !mp4_video_problem(&m->video))
    {
        mp4_close(m);
        inbox_move(INBOX_DIR, name, VIDEOS, NULL, 0);        // plays already: only moved
    }
    else
    {
        char out[300], wav[300], fps[300];
        bool ok;
        if (fmt == INBOX_H264)
        {
            free_name(base, ".mp4", out, sizeof(out));
            ok = to_h264(m, out);
            wav[0] = fps[0] = 0;
        }
        else
        {
            free_name(base, ".mjpeg", out, sizeof(out));
            snprintf(wav, sizeof(wav), "%.*s.wav", (int)(strlen(out) - 6), out);
            snprintf(fps, sizeof(fps), "%.*s.fps", (int)(strlen(out) - 6), out);
            ok = to_mjpeg(m, out, wav, fps);
        }
        mp4_close(m);
        if (ok) inbox_move(INBOX_DIR, name, INBOX_DIR "/originals", NULL, 0);
        else
        {
            // (our own half-made files; the original stays in inputs)
            remove(out);
            if (wav[0]) remove(wav);
            if (fps[0]) remove(fps);
            if (!cancel) { inbox_move(INBOX_DIR, name, INBOX_DIR "/need-pc", NULL, 0); note(INBOX_DIR "/need-pc", name, "The conversion failed (SD card full?)."); }
        }
    }
#else
    inbox_move(INBOX_DIR, name, INBOX_DIR "/need-pc", NULL, 0);
#endif
    if (nvs_open("bootmenu", NVS_READWRITE, &h) == ESP_OK) { nvs_erase_key(h, "inbox_cur"); nvs_commit(h); nvs_close(h); }
}

void inbox_convert(int fmt)
{
    t_start = esp_timer_get_time();
    cancel = false;
    // the last time stopped in the middle of a file (no power?): that one needs the PC
    nvs_handle_t h;
    char stuck[200] = "";
    size_t sl = sizeof(stuck);
    if (nvs_open("bootmenu", NVS_READWRITE, &h) == ESP_OK)
    {
        if (nvs_get_str(h, "inbox_cur", stuck, &sl) == ESP_OK && stuck[0])
        {
            inbox_move(INBOX_DIR, stuck, INBOX_DIR "/need-pc", NULL, 0);
            note(INBOX_DIR "/need-pc", stuck, "The device stopped while converting this video.");
        }
        nvs_erase_key(h, "inbox_cur");
        nvs_commit(h);
        nvs_close(h);
    }
    inbox_sort_easy();
    static char names[32][256];
    file_n = 0;
    DIR *d = opendir(INBOX_DIR);
    struct dirent *e;
    while (d && (e = readdir(d)) && file_n < 32)
        if (inbox_kind(e->d_name) == INBOX_VIDEO) snprintf(names[file_n++], sizeof(names[0]), "%s", e->d_name);
    if (d) closedir(d);
    for (file_no = 1; file_no <= file_n && !cancel; file_no++) one_video(names[file_no - 1], fmt);
    show(100, cancel ? "stopped" : "done");
    vTaskDelay(pdMS_TO_TICKS(800));
}
