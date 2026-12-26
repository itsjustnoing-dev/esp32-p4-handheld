// Math Music: songs made from math ("bytebeat", like in the videos), and the code Bytebeat Studio makes.
//
// A counter t goes up 8000 times a second. The formula turns t into a number; the last 8 bits of that number
// (0..255) are sent to the speaker. Patterns in the bits = rhythms and melodies. Example: t*(t>>5|t>>8)
//
// Songs: a few are built in, and the files in /sd/mathmusic add more:
//   - a list, one song per line:
//         My song = t*(t>>5|t>>8)
//         Faster one = t*(t>>9|t>>13) @11025          (@ = how many t's per second, 8000 when you leave it out)
//         Smooth = sin(t/10)/2 @8000 float            ("float": the answer is -1..1 instead of 0..255)
//     A line can be as long as you like (a whole sound file as "...".charCodeAt(t) works too).
//   - a whole file = one song: what Bytebeat Studio's "Download Math (.txt)" saves (also a MIDI song: var trM = ...
//     return function(time) {...}). The file name is the song's name. A comment line like  // @44100 float  sets
//     the kind and the speed.
// The formula is JavaScript (mathjs.c), so formulas from bytebeat websites work. x and y = the joystick (0..255)!
//
// The math is worked out by a helper task (its own big stack, on the 2nd core) into a big buffer, ahead of the speaker.
// First it measures how fast it can do the song:
//   - fast enough: it plays right away, the helper stays a little ahead ("live").
//   - too slow: it works the song out first ("Getting ready: 40%"), then plays it from the buffer. It starts as soon as
//     what is left will be ready in time. A song with an end (MIDI) is done completely and starts again; an endless one
//     plays its first minute again and again. (Songs with the joystick x/y stay live: they get fewer samples per second.)
#include "games.h"
#include "theme.h"
#include "touch.h"
#include "ui.h"
#include "synth.h"
#include "mathjs.h"
#include "mathconv.h"
#include "devtest.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <strings.h>
#include <math.h>
#include <dirent.h>
#include <sys/stat.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"

#define DIR_MM "/sd/mathmusic"
enum { M_BYTE = MJ_BYTE, M_SIGNED = MJ_SIGNED, M_FLOAT = MJ_FLOAT, M_FUNC = MJ_FUNC, M_AUTO = MJ_AUTO };
static const char *const KIND_NAME[4] = {"Bytebeat", "Signed", "Floatbeat", "Funcbeat"};

static inline int32_t to_i32(double d)
{
    if (d > -2147483648.0 && d < 2147483648.0) return (int32_t)d;
    if (!isfinite(d)) return 0;
    double m = fmod(trunc(d), 4294967296.0);
    if (m < 0) m += 4294967296.0;
    return (int32_t)(uint32_t)m;
}

// ------------------------------------------------------------------ the sound helper

// The buffer (PSRAM). Positions count samples from the start of the song.
//   live: a ring; the helper stays at most b_lead ahead of the speaker
//   ready-first (b_fin): samples 0..b_T-1, the speaker starts again at 0 at the end
static int16_t *bbuf;
static uint32_t b_cap;                  // room in bbuf (samples)
static volatile uint32_t b_w, b_r;      // written / played
static volatile uint32_t b_T, b_lead;
static volatile bool b_fin, b_go;       // b_go: the speaker may take from the buffer
static volatile int b_state;            // 0 = measuring, 1 = live, 2 = ready-first
static volatile uint32_t b_under;       // how often the speaker found the buffer empty
static volatile int vis_step = 1;
#define st_live (b_state == 1)       // the picture: one byte every vis_step samples
#define LEAD_XY 3600                    // joystick songs: only 75 ms ahead (it still feels quick)
#define MEASURE_S 0.5                   // seconds of sound to measure how fast a song is
#define ENDLESS_S 60                    // an endless song that is too heavy: this many seconds, again and again
static volatile bool playing;
static volatile int vol = 150;          // Math Music's own loudness: 100 = like Bytebeat Studio, up to 400 (soft limit)
#define VOL_MAX 400
#define RING 4096
static EXT_RAM_BSS_ATTR uint8_t ring[RING];   // the last sound bytes (for the pictures)
static volatile uint32_t ring_w;

typedef struct {
    mj_t *m;
    int mode;
    double rate;                        // bytebeat: t's per second
    double tpos, last_t;
    int16_t hold;
    double R, fidx, fpos;               // funcbeat: samples per second, where it is
    int16_t a, b;
    double length;                      // seconds (MIDI songs: then it starts again)
    double out;                         // the speaker's samples per second
} play_t;
static play_t pl;                       // (only the helper touches it)

enum { W_IDLE, W_LOAD, W_RATE, W_RECORD, W_TEST, W_FREE, W_CONVERT };
static volatile int w_cmd;
static const char *w_src;
static size_t w_len;
static int w_mode, w_rate;
static volatile bool w_ok;
static char w_err[100];
static char w_path[48];
static char conv_in[112], conv_out[112];
static volatile int w_progress;
static TaskHandle_t helper;

// what the screen shows (written by the helper)
static volatile int st_mode, st_R, st_load;
static volatile bool st_xy, st_native;
static volatile double st_time, st_len;
static char st_info[80];
static char st_rterr[100];
static volatile int64_t st_rterr_at;
static volatile uint32_t st_big;
static volatile int st_ready = -1;              // "Getting ready": percent (-1 = not now)
static volatile int st_wait;                    // ... about this many seconds more
static volatile bool st_loops;                  // an endless song: its first minute again and again
static volatile int out_rate = SFX_RATE;        // the speaker's speed (48000 while Math Music runs, like a browser)
static const int FUNC_R[] = {48000, 32000, 24000, 16000, 12000, 8000};   // funcbeat: samples per second (fewer = lighter)

static inline int16_t to_out(double v, int mode, uint8_t *vb)
{
    if (mode == M_BYTE || mode == M_SIGNED)
    {
        int b = to_i32(v) & 255;
        if (mode == M_SIGNED) b = (int)(int8_t)b + 128;
        *vb = b;
        return (int16_t)((b * 2 - 255) * 32767 / 255);   // like Bytebeat Studio: (v & 255) / 127.5 - 1
    }
    if (!isfinite(v)) v = 0;
    if (v > 1) v = 1;
    if (v < -1) v = -1;
    *vb = (uint8_t)(v * 127.5 + 128);
    return (int16_t)(v * 32767);
}

static void play_reset(play_t *p)
{
    p->tpos = 0;
    p->last_t = -1;
    p->fidx = 0;
    p->fpos = 1;
    p->a = p->b = 0;
}

static int16_t next_sample(play_t *p, bool vis)
{
    uint8_t vb;
    if (p->mode != M_FUNC)
    {
        double t = floor(p->tpos);
        if (t != p->last_t)
        {
            p->hold = to_out(mj_sample(p->m, t), p->mode, &vb);
            p->last_t = t;
            if (vis) ring[ring_w++ % RING] = vb;
        }
        p->tpos += p->rate / p->out;
        return p->hold;
    }
    while (p->fpos >= 1)
    {
        p->fpos -= 1;
        p->a = p->b;
        double tm = p->fidx / p->R;
        if (p->length > 0 && tm > p->length + 1.5) { p->fidx = 0; tm = 0; }   // the end of a MIDI song: again
        p->b = to_out(mj_sample(p->m, tm), M_FUNC, &vb);
        p->fidx += 1;
        if (vis) ring[ring_w++ % RING] = vb;
    }
    int16_t s = (int16_t)(p->a + (p->b - p->a) * p->fpos);
    p->fpos += p->R / p->out;
    return s;
}

static void set_R(play_t *p, double R)
{
    p->fidx = p->fidx * R / p->R;
    p->R = R;
}

static void show_state(void)
{
    st_mode = pl.m ? pl.mode : -1;
    st_xy = pl.m && mj_uses_xy(pl.m);
    st_native = pl.m && mj_native(pl.m);
    st_len = pl.length;
    st_R = (int)pl.R;
    st_big = pl.m ? mj_biggest_text(pl.m) : 0;
    snprintf(st_info, sizeof(st_info), "%s", pl.m ? mj_info(pl.m) : "");
    st_rterr[0] = 0;
    st_rterr_at = 0;
}

static void record_now(void)
{
    char err[100];
    w_ok = false;
    mj_t *m = mj_load(w_src, w_len, w_mode, w_mode == M_FUNC ? SFX_RATE : w_rate, err, sizeof(err));
    if (!m) { snprintf(w_err, sizeof(w_err), "%s", err); return; }
    FILE *f = fopen(w_path, "wb");
    if (!f) { mj_free(m); snprintf(w_err, sizeof(w_err), "Couldn't make the file"); return; }
    play_t rp = {.m = m, .mode = mj_mode(m), .rate = w_rate, .R = SFX_RATE, .length = 0, .out = SFX_RATE};
    play_reset(&rp);
    wav_begin(f);
    const int seconds = 30, total = SFX_RATE * seconds;
    static EXT_RAM_BSS_ATTR int16_t buf[1024 * 2];
    for (int done = 0; done < total;)
    {
        int k = total - done < 1024 ? total - done : 1024;
        for (int i = 0; i < k; i++) buf[i * 2] = buf[i * 2 + 1] = next_sample(&rp, false);
        fwrite(buf, 4, k, f);
        done += k;
        w_progress = done * 100 / total;
        vTaskDelay(1);
    }
    wav_end(f, total);
    fclose(f);
    mj_free(m);
    w_ok = true;
}

// ------------------------------------------------------------------ the buffer (helper only)

static int64_t b_t0;                    // when measuring / working out started (us)
static uint32_t b_w0;

static void buffer_restart(int state)
{
    b_go = false;
    vTaskDelay(pdMS_TO_TICKS(4));       // (the speaker takes 128 samples at a time: let it finish)
    b_w = b_r = 0;
    b_under = 0;
    b_state = state;
    b_fin = state == 2;
    b_t0 = esp_timer_get_time();
    b_w0 = 0;
    st_ready = state == 1 ? -1 : 0;
    st_wait = 0;
    st_load = 0;
    vis_step = pl.mode == M_FUNC ? 1 : (int)fmax(1, floor(pl.out / pl.rate + 0.5));
}

static void buffer_free(void)
{
    b_go = false;
    vTaskDelay(pdMS_TO_TICKS(4));
    heap_caps_free(bbuf);
    bbuf = NULL;
    b_cap = 0;
    st_ready = -1;
}

static void buffer_new(void)
{
    // as much as there is, but some room stays for the math itself; at most 6 minutes
    size_t room = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    size_t keep = 6 << 20, most = (size_t)(pl.out * 360) * 2;
    size_t bytes = room > keep + (64 << 10) ? room - keep : 64 << 10;
    if (bytes > most) bytes = most;
    while (!bbuf && bytes >= 16384)
    {
        bbuf = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM);
        if (!bbuf) bytes /= 2;
    }
    b_cap = bbuf ? bytes / 2 : 0;
    st_loops = false;
    // joystick songs, or not enough memory to work out even a little: live
    bool live = mj_uses_xy(pl.m) || b_cap < pl.out * 2;
    b_lead = LEAD_XY;
    buffer_restart(live ? 1 : 0);
}

// too slow: work it out first. len = the song's seconds (0 = endless)
static void go_ready_first(double len)
{
    uint32_t T = len > 0 ? (uint32_t)(len * pl.out) : (uint32_t)(ENDLESS_S * pl.out);
    if (T > b_cap) T = b_cap;
    st_loops = !(len > 0 && T == (uint32_t)(len * pl.out));
    b_T = T;
    if (b_state == 0 && b_w <= T) { b_state = 2; b_fin = true; st_ready = 0; return; }   // (what was measured stays)
    play_reset(&pl);
    buffer_restart(2);
    b_T = T;
}

// after each piece: measuring done? may the speaker start? how long still?
static void buffer_check(void)
{
    double secs = (esp_timer_get_time() - b_t0) / 1e6;
    double made = (b_w - b_w0) / pl.out;              // seconds of sound made in that time
    double speed = secs > 0 ? made / secs : 99;       // seconds of sound per second (1 = just in time)
    double len = pl.length > 0 ? pl.length + 1.5 : 0;  // (a MIDI song starts again 1.5 s after its last note)
    if (b_state == 0)
    {
        if (made < MEASURE_S && secs < 2) return;
        if (speed >= 1.25)                            // fast enough: live, 2 seconds ahead
        {
            b_state = 1;
            b_lead = (uint32_t)fmin(pl.out * 2, b_cap - 1024);
            st_ready = -1;
            b_go = true;
            return;
        }
        go_ready_first(len);
        return;
    }
    if (b_state == 1)
    {
        // live but the speaker caught up a few times (the song got heavier): work it out first after all
        if (b_under > 2 && !mj_uses_xy(pl.m) && b_cap >= pl.out * 2) { b_under = 0; go_ready_first(len); }
        return;
    }
    // ready-first: the speaker may start when the rest will be ready before it gets there (with some room)
    if (b_go) { st_ready = -1; return; }
    double T = b_T;
    double need = T + pl.out * 0.5 - 0.85 * speed * T;
    if (need < pl.out * 0.3) need = pl.out * 0.3;
    if (need > T) need = T;
    st_ready = (int)fmin(99, b_w * 100.0 / need);
    st_wait = speed > 0 ? (int)((need - b_w) / pl.out / fmax(speed, 0.001)) : 0;
    if (b_w >= need) { st_ready = -1; b_go = true; }
}

static void do_cmd(int c)
{
    char err[100];
    switch (c)
    {
    case W_LOAD:
    {
        playing = false;
        buffer_free();
        mj_free(pl.m);   // first: a big song needs the memory
        pl.m = NULL;
        mj_t *m = w_src ? mj_load(w_src, w_len, w_mode, w_mode == M_FUNC || w_mode == M_AUTO ? out_rate : w_rate, err, sizeof(err)) : NULL;
        pl.m = m;
        w_ok = m != NULL;
        snprintf(w_err, sizeof(w_err), "%s", m ? "" : err);
        if (m)
        {
            pl.mode = mj_mode(m);
            pl.rate = w_rate;
            pl.out = out_rate;
            pl.R = out_rate;                    // (time = sample / 48000: exactly like the Studio in a browser)
            pl.length = mj_length(m);
            play_reset(&pl);
            buffer_new();
        }
        show_state();
        break;
    }
    case W_RATE:                                  // (from the start again: what was worked out is for the old speed)
        if (pl.m && pl.mode == M_FUNC) pl.R = w_rate;
        else pl.rate = w_rate;
        st_R = (int)pl.R;
        play_reset(&pl);
        buffer_restart(0);
        break;
    case W_RECORD: record_now(); break;
    case W_TEST:                                  // (the tests need memory: the buffer waits)
        buffer_free();
        w_ok = mj_selftest() == 0;
        if (pl.m) { play_reset(&pl); buffer_new(); }
        break;
    case W_FREE: playing = false; buffer_free(); mj_free(pl.m); pl.m = NULL; show_state(); w_ok = true; break;
    case W_CONVERT:                               // (its memory first: a long MP3 needs a lot)
        playing = false;
        buffer_free();
        mj_free(pl.m);
        pl.m = NULL;
        show_state();
        w_ok = mc_convert(conv_in, &w_progress, conv_out, sizeof(conv_out), w_err, sizeof(w_err));
        break;
    }
}

static void helper_task(void *arg)
{
    int slow = 0, chunks = 0;
    for (;;)
    {
        int c = w_cmd;
        if (c != W_IDLE) { do_cmd(c); w_cmd = W_IDLE; continue; }
        if (!pl.m) { ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20)); continue; }
        uint32_t w = b_w, n = 256;
        if (b_fin) n = b_w >= b_T ? 0 : (b_T - b_w < 256 ? b_T - b_w : 256);
        else if (b_state == 1 && w - b_r >= b_lead) n = 0;
        else if (b_state == 0 && w + 256 > b_cap) n = 0;
        if (!bbuf) n = 0;
        if (n == 0)
        {
            if (b_state == 2) buffer_check();
            else if (b_state == 1 && !b_go) b_go = true;
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(4));
            continue;
        }
        int64_t t0 = esp_timer_get_time();
        for (uint32_t i = 0; i < n; i++) bbuf[(w + i) % b_cap] = next_sample(&pl, false);
        __sync_synchronize();
        b_w = w + n;
        int us = (int)(esp_timer_get_time() - t0);
        int chunk_us = (int)(n * 1000000LL / pl.out);  // (how long these samples last)
        st_load = (st_load * 7 + us * 100 / chunk_us) / 8;   // the work it takes, in % of the time there is
        if (b_state == 1 && mj_uses_xy(pl.m))         // joystick songs: too slow = fewer samples per second
        {
            if (us > chunk_us * 9 / 10) slow++;
            else if (slow) slow--;
            if (slow >= 8 && pl.mode == M_FUNC && pl.R > 8000)
            {
                int i = 0;
                while (i < 5 && FUNC_R[i] >= pl.R) i++;
                set_R(&pl, FUNC_R[i]);
                st_R = FUNC_R[i];
                slow = 0;
            }
            if (!b_go && b_w >= 2048) b_go = true;
        }
        else buffer_check();
        const char *e = mj_runtime_error(pl.m);
        if (e[0]) { snprintf(st_rterr, sizeof(st_rterr), "%s", e); st_rterr_at = esp_timer_get_time(); }
        if (++chunks % 3 == 0) vTaskDelay(1);      // the other tasks (and the watchdog) get a moment
    }
}

// louder: above 80 % it bends softly instead of cracking (so 400 % still sounds clean, just fuller)
static inline int16_t loud(int16_t s)
{
    float x = s * (vol / 100.0f) * (1.0f / 32768);
    float a = fabsf(x);
    if (a > 0.8f) a = 0.8f + 0.2f * tanhf((a - 0.8f) * 5);
    return (int16_t)((x < 0 ? -a : a) * 32000);
}

static void render(int16_t *buf, int frames)
{
    static int16_t last;
    static int vc;
    static bool was_under;
    for (int i = 0; i < frames; i++)
    {
        int16_t s = 0;
        if (playing && b_go && bbuf)
        {
            uint32_t r = b_r;
            if (b_fin && r >= b_T) r = 0;                     // the end: again from the start
            if (r < b_w) { last = bbuf[r % b_cap]; b_r = r + 1; was_under = false; }
            else if ((!b_fin || b_w < b_T) && !was_under) { b_under++; was_under = true; }   // not ready: hold the last one
            s = last;
            if (++vc >= vis_step) { vc = 0; ring[ring_w++ % RING] = (uint8_t)((s >> 8) + 128); }
        }
        else last = 0;
        buf[i * 2] = buf[i * 2 + 1] = loud(s);
    }
    if (b_go && bbuf)
    {
        double tm = b_r / pl.out;
        st_time = pl.length > 0 && !b_fin ? fmod(tm, pl.length + 1.5) : tm;
    }
}

// main task -> helper: do it and wait
static bool helper_do(int cmd, const char *busy)
{
    w_cmd = cmd;
    xTaskNotifyGive(helper);
    int64_t t0 = millis();
    bool shown = false;
    while (w_cmd != W_IDLE)
    {
        vTaskDelay(pdMS_TO_TICKS(10));
        if ((cmd == W_RECORD || cmd == W_CONVERT) && millis() - t0 > 300)
        {
            static int last = -1;
            if (w_progress / 5 != last || !shown)
            {
                last = w_progress / 5;
                shown = true;
                char m[40];
                snprintf(m, sizeof(m), "%s %d%%", cmd == W_RECORD ? "Recording..." : "Making math...", w_progress);
                ui_message(m, cmd == W_RECORD ? w_path + 4 : busy, th.bright);
            }
        }
        else if (!shown && busy && millis() - t0 > 250) { ui_message(busy, NULL, th.bright); shown = true; }
    }
    return w_ok;
}

// ------------------------------------------------------------------ the songs

typedef struct { char name[32]; int16_t file; uint8_t mode, whole; int32_t rate; uint32_t off, len; } song_t;
#define MAX_SONGS 400
#define MAX_FILES 64
static song_t *songs;
static int song_n;
static char (*files)[80];
static int file_n;

static const struct { const char *name, *f; int rate; } BUILTIN[] = {
    {"Hello bytebeat", "t*(t>>5|t>>8)", 8000},
    {"Forty-two", "t*(42&t>>10)", 8000},
    {"Triangles", "t&t>>8", 8000},
    {"Space walk", "t*((t>>12|t>>8)&63&t>>4)", 8000},
    {"Two voices", "(t*5&t>>7)|(t*3&t>>10)", 8000},
    {"Robot march", "t*(t>>11&t>>8&123&t>>3)", 8000},
    {"Falling", "(t*(t>>5|t>>8))>>(t>>16)", 8000},
    {"Three voices", "t*9&t>>4|t*5&t>>7|t*3&t/1024", 8000},
    {"Busy city", "(t>>7|t|t>>6)*10+4*(t&t>>13|t>>6)", 8000},
    {"Major chord", "((t*4&128)+(t*5&128)+(t*6&128))>>1", 8000},
    {"Pure tone", "128+127*sin(t/5.8)", 8000},
    {"Siren", "t*(1+(t>>12&3))&128", 8000},
    {"Bass and beep", "(t>>4&t>>8)*(t>>12&3)|t*(t>>9&3)&64", 11025},
    {"Bubbles", "t*(t>>((t>>11)&7)&15)&255", 8000},
    {"Calm waves", "sin(t/9)*sin(t/40000)/1.5", 8000},
    {"Joystick synth", "t*(x>>4)&t>>(y>>5)", 8000},
    {"Talking robot", "(t*(t>>(y>>5)|t>>8))&x", 8000},
};
#define BUILTIN_N (int)(sizeof(BUILTIN) / sizeof(BUILTIN[0]))

static int kind_word(const char *w, int n)
{
    if (n >= 4 && !strncasecmp(w, "func", 4)) return M_FUNC;
    if (n >= 5 && !strncasecmp(w, "float", 5)) return M_FLOAT;
    if (n >= 6 && !strncasecmp(w, "signed", 6)) return M_SIGNED;
    if (n >= 4 && !strncasecmp(w, "byte", 4)) return M_BYTE;
    return -1;
}

// "... @11025 float" at the end of a line. tail = the last bytes of the line. Returns where the @ is (-1 = none).
static int parse_suffix(const char *tail, int n, int *rate, int *mode)
{
    int at = -1;
    for (int i = n - 1; i >= 0; i--) if (tail[i] == '@') { at = i; break; }
    if (at < 0) return -1;
    int i = at + 1;
    while (i < n && tail[i] == ' ') i++;
    int r = 0, digits = 0;
    while (i < n && isdigit((unsigned char)tail[i])) { r = r * 10 + tail[i++] - '0'; digits++; }
    if (!digits || digits > 6) return -1;
    while (i < n && tail[i] == ' ') i++;
    int m = -1;
    if (i < n && isalpha((unsigned char)tail[i]))
    {
        int s = i;
        while (i < n && isalpha((unsigned char)tail[i])) i++;
        m = kind_word(tail + s, i - s);
        if (m < 0) return -1;
    }
    while (i < n && (tail[i] == ' ' || tail[i] == '\r' || tail[i] == ';')) i++;
    if (i != n) return -1;
    *rate = r < 1000 ? 1000 : r > 96000 ? 96000 : r;
    if (m >= 0) *mode = m;
    return at;
}

// "Song name = formula": where the formula starts (0 = no name). The name may only have letters, digits, spaces
// and - _ ' ! ? . , # (so the = of "a=t>>8" in a formula is not taken for a name).
static int split_name(const char *h, int n, char *name, int size)
{
    for (int i = 0; i < n; i++)
    {
        char c = h[i];
        if (c == '=')
        {
            if (i == 0 || (i + 1 < n && h[i + 1] == '=')) return 0;
            int e = i;
            while (e > 0 && h[e - 1] == ' ') e--;
            if (!e) return 0;
            bool letter = false, space = false;
            for (int k = 0; k < e; k++) { if (isalpha((unsigned char)h[k])) letter = true; if (h[k] == ' ') space = true; }
            if (!letter || (!space && e <= 2)) return 0;
            snprintf(name, size, "%.*s", e, h);
            int f = i + 1;
            while (f < n && h[f] == ' ') f++;
            return f;
        }
        if (!(isalnum((unsigned char)c) || c == ' ' || c == '_' || c == '-' || c == '\'' || c == '!' || c == '?' || c == '.' || c == ',' || c == '#'))
            return 0;
    }
    return 0;
}

static void add_song(const char *name, int file, int mode, int rate, uint32_t off, uint32_t len, bool whole)
{
    if (song_n >= MAX_SONGS || !len) return;
    song_t *s = &songs[song_n++];
    snprintf(s->name, sizeof(s->name), "%s", name);
    s->file = file;
    s->mode = mode;
    s->rate = rate;
    s->off = off;
    s->len = len;
    s->whole = whole;
}

// is it code (one song in the whole file)? Lines that start like JavaScript statements.
static bool looks_like_code(const char *h, int n)
{
    static const char *const W[] = {"var ", "let ", "const ", "function", "return", "for ", "for(", "if ", "if(", "while", "{", NULL};
    int i = 0;
    while (i < n)
    {
        while (i < n && (h[i] == ' ' || h[i] == '\t' || h[i] == '\r')) i++;
        for (int k = 0; W[k]; k++) if (!strncmp(h + i, W[k], strlen(W[k]))) return true;
        while (i < n && h[i] != '\n') i++;
        i++;
    }
    return false;
}

// "// @44100 float" or "// funcbeat" in a comment at the top of a code file
static void code_options(const char *h, int n, int *rate, int *mode)
{
    int i = 0;
    while (i < n)
    {
        while (i < n && (h[i] == ' ' || h[i] == '\t')) i++;
        int s = i;
        while (i < n && h[i] != '\n') i++;
        if (i - s > 2 && ((h[s] == '/' && h[s + 1] == '/') || h[s] == '#'))
        {
            for (int k = s; k < i; k++)
            {
                if (h[k] == '@' && k + 1 < i && isdigit((unsigned char)h[k + 1])) *rate = atoi(h + k + 1);
                if (isalpha((unsigned char)h[k]) && (k == s || !isalpha((unsigned char)h[k - 1])))
                {
                    int e = k;
                    while (e < i && isalpha((unsigned char)h[e])) e++;
                    int m = kind_word(h + k, e - k);
                    if (m >= 0) *mode = m;
                }
            }
        }
        i++;
    }
    if (*rate < 1000) *rate = 1000;
    if (*rate > 96000) *rate = 96000;
}

static void scan_file(int fi, const char *path, const char *fname)
{
    FILE *f = fopen(path, "rb");
    if (!f) return;
    static EXT_RAM_BSS_ATTR char head[4096];
    int hn = fread(head, 1, sizeof(head), f);
    char title[32];
    snprintf(title, sizeof(title), "%s", fname);
    char *dot = strrchr(title, '.');
    if (dot) *dot = 0;
    const char *ext = strrchr(fname, '.');
    if ((ext && !strcasecmp(ext, ".js")) || looks_like_code(head, hn))
    {
        fseek(f, 0, SEEK_END);
        long size = ftell(f);
        int rate = 8000, mode = M_AUTO;
        code_options(head, hn, &rate, &mode);
        add_song(title, fi, mode, rate, 0, size, true);
        fclose(f);
        return;
    }
    // a list: one song per line (a line can be megabytes long: only its start and its end are kept)
    fseek(f, 0, SEEK_SET);
    static EXT_RAM_BSS_ATTR char buf[8192];
    char lh[96], tail[48];
    int lhn = 0, tn = 0, first = song_n, count = 0;
    uint32_t pos = 0, start = 0;
    bool done = false;
    while (!done)
    {
        int n = fread(buf, 1, sizeof(buf), f);
        if (n <= 0) { done = true; n = 0; }
        for (int i = 0; i <= n; i++)
        {
            bool end = i == n ? done : buf[i] == '\n';
            if (i == n && !done) break;
            if (!end)
            {
                char c = buf[i];
                if (lhn < (int)sizeof(lh)) lh[lhn++] = c;
                if (tn == sizeof(tail)) { memmove(tail, tail + 1, sizeof(tail) - 1); tn--; }
                tail[tn++] = c;
                pos++;
                continue;
            }
            // a whole line: start .. pos
            uint32_t len = pos - start;
            int skip = 0;
            while (skip < lhn && (lh[skip] == ' ' || lh[skip] == '\t' || (uint8_t)lh[skip] == 0xEF || (uint8_t)lh[skip] == 0xBB || (uint8_t)lh[skip] == 0xBF)) skip++;
            bool comment = skip >= lhn || lh[skip] == '#' || (lh[skip] == '/' && skip + 1 < lhn && lh[skip + 1] == '/') || lh[skip] == '\r';
            if (!comment && len)
            {
                char name[32] = "";
                int fstart = skip + split_name(lh + skip, lhn - skip, name, sizeof(name));
                if (fstart == skip) name[0] = 0;
                int rate = 8000, mode = M_AUTO;
                int at = parse_suffix(tail, tn, &rate, &mode);
                uint32_t fend = at >= 0 ? pos - (tn - at) : pos;
                while (fend > start + fstart && tn && (tail[tn - 1] == '\r')) { fend--; break; }
                if (fend > start + fstart)
                {
                    if (!name[0]) snprintf(name, sizeof(name), "Song %d", song_n + 1);
                    add_song(name, fi, mode, rate, start + fstart, fend - (start + fstart), false);
                    count++;
                }
            }
            pos++;          // the \n
            start = pos;
            lhn = tn = 0;
            if (i == n) break;
        }
    }
    fclose(f);
    if (count == 1 && !strncmp(songs[first].name, "Song ", 5)) snprintf(songs[first].name, sizeof(songs[first].name), "%s", title);
}

static void make_example_file(void)
{
    mkdir(DIR_MM, 0775);
    struct stat st;
    if (stat(DIR_MM "/my songs.txt", &st) == 0) return;
    FILE *f = fopen(DIR_MM "/my songs.txt", "w");
    if (!f) return;
    fputs("# Math Music: one song per line.   name = formula\n"
          "# t counts up 8000 times a second. The formula turns t into a sound.\n"
          "# Add @11025 (or another number) at the end to make t count faster.\n"
          "# Add @8000 float at the end when your formula gives -1..1 (like sin).\n"
          "# x and y are the joystick (0..255): move it while the song plays!\n"
          "# Copy formulas from bytebeat videos and websites: they work here too.\n"
          "# Code from Bytebeat Studio (Download Math): put that .txt file in this folder, one song per file.\n"
          "\n"
          "Sawtooth = t\n"
          "Octaves = t*2&t>>6|t*3&t>>9\n"
          "My first song = t*(t>>6|t>>9)&t>>3\n", f);
    fclose(f);
}

static void load_songs(void)
{
    song_n = 0;
    file_n = 0;
    for (int i = 0; i < BUILTIN_N; i++)
        add_song(BUILTIN[i].name, -1, strstr(BUILTIN[i].f, "sin(") && !strstr(BUILTIN[i].f, "128") ? M_FLOAT : M_BYTE,
                 BUILTIN[i].rate, i, strlen(BUILTIN[i].f), false);
    if (!sd_mount()) return;
    make_example_file();
    DIR *d = opendir(DIR_MM);
    if (!d) return;
    struct dirent *e;
    while ((e = readdir(d)) && song_n < MAX_SONGS && file_n < MAX_FILES)
    {
        const char *dot = strrchr(e->d_name, '.');
        if (!dot || (strcasecmp(dot, ".txt") && strcasecmp(dot, ".js")) || e->d_name[0] == '.') continue;
        snprintf(files[file_n], sizeof(files[0]), DIR_MM "/%s", e->d_name);
        scan_file(file_n, files[file_n], e->d_name);
        file_n++;
    }
    closedir(d);
}

// the text of song i (in PSRAM, ends with a 0). NULL = can't read it.
static char *song_text(int i, size_t *len)
{
    song_t *s = &songs[i];
    char *b = heap_caps_malloc(s->len + 1, MALLOC_CAP_SPIRAM);
    if (!b) return NULL;
    if (s->file < 0) memcpy(b, BUILTIN[s->off].f, s->len);
    else
    {
        FILE *f = fopen(files[s->file], "rb");
        if (!f || fseek(f, s->off, SEEK_SET) || fread(b, 1, s->len, f) != s->len) { if (f) fclose(f); free(b); return NULL; }
        fclose(f);
    }
    b[s->len] = 0;
    *len = s->len;
    return b;
}

// ------------------------------------------------------------------ the screen

static int cur;                 // which song
static char *src;               // the code that plays (PSRAM)
static size_t src_len;
static bool edited;             // changed with Edit / Mix (not the file's any more)
static int want_mode, want_rate;
static bool ok_formula;
static char err[100];
static char shown[220];         // a short version of the code for the screen
static int view;                // 0 wave, 1 picture
static uint16_t *pic;           // the picture view (320 x 100)
static uint32_t pic_r;
static int64_t guard_until;     // the song is new: is it still alive after this? (then it didn't crash the device)
#define VIS_Y 98
#define VIS_H 98

static bool short_code(void) { return src && src_len <= 150 && !memchr(src, '\n', src_len); }

static void make_shown(void)
{
    int n = 0;
    bool sp = false;
    for (size_t i = 0; src && i < src_len && n < (int)sizeof(shown) - 24; i++)
    {
        char c = src[i];
        if (c == '/' && i + 1 < src_len && src[i + 1] == '/') { while (i < src_len && src[i] != '\n') i++; continue; }
        if (c == '"' || c == '\'' || c == '`')
        {
            size_t j = i + 1;
            while (j < src_len && src[j] != c) { if (src[j] == '\\') j++; j++; }
            if (j - i > 26)
            {
                size_t l = j - i;
                if (l >= 1 << 20) n += snprintf(shown + n, sizeof(shown) - n, "%c<sound %.1f MB>%c", c, l / 1048576.0, c);
                else n += snprintf(shown + n, sizeof(shown) - n, "%c<sound %u KB>%c", c, (unsigned)(l / 1024 + 1), c);
                i = j;
                sp = false;
                continue;
            }
        }
        if (c == '\n' || c == '\r' || c == '\t' || c == ' ') { if (!sp && n) { shown[n++] = ' '; sp = true; } continue; }
        if ((uint8_t)c < 32 || (uint8_t)c > 126) continue;
        shown[n++] = c;
        sp = false;
    }
    shown[n] = 0;
}

static uint32_t name_hash(const char *s) { uint32_t h = 5381; while (*s) h = h * 33 + (uint8_t)*s++; return h; }
static void choice_key(char *k) { snprintf(k, 16, "mk%08lx", (unsigned long)name_hash(songs[cur].name)); }

// the code in src -> the helper
static void start_code(int mode, int rate)
{
    want_mode = mode;
    want_rate = rate;
    w_src = src;
    w_len = src_len;
    w_mode = mode;
    w_rate = rate;
    bool big = src_len > 20000;
    ok_formula = helper_do(W_LOAD, big ? "Loading the song..." : NULL);
    snprintf(err, sizeof(err), "%s", w_err);
    if (pic) memset(pic, 0, 320 * VIS_H * 2);
    pic_r = ring_w;
}


static void set_formula(const char *f, int mode, int rate)   // a short formula (Edit / Mix)
{
    size_t n = strlen(f);
    char *b = heap_caps_malloc(n + 1, MALLOC_CAP_SPIRAM);
    if (!b) return;
    memcpy(b, f, n + 1);
    free(src);
    src = b;
    src_len = n;
    edited = true;
    make_shown();
    start_code(mode, rate);
    playing = ok_formula;
}

static void open_song(int i, bool play)
{
    cur = (i + song_n) % song_n;
    playing = false;
    helper_do(W_FREE, NULL);          // (its memory first: the next song can be big)
    free(src);
    src = NULL;
    src_len = 0;
    edited = false;
    shown[0] = 0;
    ok_formula = false;
    if (!play) { snprintf(err, sizeof(err), "It stopped the device last time: press Play"); return; }
    bool big = songs[cur].len > 20000;
    if (big) ui_message("Loading the song...", songs[cur].name, th.bright);
    src = song_text(cur, &src_len);
    if (!src) { snprintf(err, sizeof(err), "Can't read the file"); return; }
    make_shown();
    int mode = songs[cur].mode, rate = songs[cur].rate;
    char k[16];
    choice_key(k);
    int remembered = score_load(k, -1);       // the kind / speed chosen in the menu for this song
    if (remembered >= 0) { mode = remembered / 100000; rate = remembered % 100000; }
    score_save("mm_try", cur + 1);            // if the device stops now, the next time this song is skipped
    guard_until = millis() + 3000;
    start_code(mode, rate);
    playing = ok_formula;
}

static uint16_t palette(int v)   // 0..255 -> a nice color
{
    int r = v < 128 ? v * 2 : 255, g = v < 128 ? v : 128 + (v - 128), b = v < 128 ? 255 - v : 255 - v;
    if (view == 1) { r = (r * 3 + 40) / 4; }
    return RGB(r > 255 ? 255 : r, g > 255 ? 255 : g, b < 0 ? 0 : b);
}

static void draw_visual(void)
{
    uint16_t *fb = lcd_framebuffer();
    gfx_rect(0, VIS_Y, SCREEN_W, VIS_H, HEX(0x05070C));
    if (view == 0)
    {
        // the wave: the last 320 sound bytes, starting where it goes up through the middle (it stands still better)
        uint32_t w = ring_w;
        uint32_t s = w - 640;
        for (int k = 0; k < 300; k++)
        {
            uint8_t a = ring[(s + k) % RING], b = ring[(s + k + 1) % RING];
            if (a < 128 && b >= 128) { s += k; break; }
        }
        int prev = -1;
        for (int x = 0; x < SCREEN_W; x++)
        {
            int v = ring[(s + x) % RING];
            int y = VIS_Y + VIS_H - 2 - v * (VIS_H - 4) / 255;
            int y0 = prev < 0 ? y : prev, y1 = y;
            if (y0 > y1) { int q = y0; y0 = y1; y1 = q; }
            gfx_rect(x, y0, 1, y1 - y0 + 1, palette(v));
            prev = y;
        }
        gfx_rect(0, VIS_Y + VIS_H / 2, SCREEN_W, 1, HEX(0x1A2230));
        return;
    }
    // the picture: every column is the next VIS_H sound bytes as colors, it scrolls to the left
    if (!pic) return;
    uint32_t w = ring_w;
    if (w - pic_r > RING - VIS_H) pic_r = w - (RING - VIS_H);
    int cols = 0;
    while (w - pic_r >= VIS_H && cols < 6)
    {
        for (int y = 0; y < VIS_H; y++) memmove(pic + y * 320, pic + y * 320 + 1, 319 * 2);
        for (int y = 0; y < VIS_H; y++) pic[y * 320 + 319] = palette(ring[(pic_r + y) % RING]);
        pic_r += VIS_H;
        cols++;
    }
    for (int y = 0; y < VIS_H; y++) memcpy(fb + (VIS_Y + y) * SCREEN_W, pic + y * 320, 320 * 2);
}

// on the picture: the "MIDI / MP3 -> Math" button (top left) and the volume bar (right side)
#define MK_X 6
#define MK_Y (VIS_Y + 5)
#define MK_W 108
#define MK_H 20
#define VB_X (SCREEN_W - 26)            // the volume bar: touch anywhere from here to the right edge
#define VB_Y (VIS_Y + 18)
#define VB_H (VIS_H - 24)
static void draw_extras(void)
{
    gfx_round_rect(MK_X, MK_Y, MK_W, MK_H, 10, HEX(0x3A2A60));
    gfx_text_center(MK_X + MK_W / 2, MK_Y + 3, "MIDI/MP3 > Math", F_SMALL, HEX(0xE0D0FF));
    char t[8];
    snprintf(t, sizeof(t), "%d", (int)vol);
    gfx_round_rect(VB_X - 8, VIS_Y + 2, 32, 15, 7, HEX(0x101826));
    gfx_text_center(VB_X + 8, VIS_Y + 2, t, F_SMALL, HEX(0xCFE8FF));
    gfx_round_rect(VB_X + 3, VB_Y, 10, VB_H, 5, HEX(0x1A2436));
    int h = VB_H * vol / VOL_MAX;
    if (h > 0) gfx_round_rect(VB_X + 3, VB_Y + VB_H - h, 10, h, 5, vol > 250 ? HEX(0xFF8A5C) : HEX(0x4FD1FF));
    int y100 = VB_Y + VB_H - VB_H * 100 / VOL_MAX;     // a little line at 100 % (= like Bytebeat Studio)
    gfx_rect(VB_X, y100, 16, 1, HEX(0x8090A0));
}

static void set_vol(int v)
{
    vol = v < 0 ? 0 : v > VOL_MAX ? VOL_MAX : v;
}

enum { B_PREV, B_PLAY, B_NEXT, B_EDIT, B_MIX, B_SAVE, B_REC, B_COUNT };
static const char *const B_NAME[B_COUNT] = {"<<", "Play", ">>", "Edit", "Mix", "Save", "Rec"};

static void mmss(char *b, int size, double s)
{
    int v = s > 0 ? (int)s : 0;
    snprintf(b, size, "%d:%02d", v / 60, v % 60);
}

// text on up to `rows` lines from y; returns the lines used
static int wrap_text(const char *p, int y, int rows, uint16_t col)
{
    char line[80];
    int row = 0;
    for (; row < rows && *p; row++)
    {
        int n = 0;
        while (p[n] && n < 78)
        {
            memcpy(line, p, n + 1);
            line[n + 1] = 0;
            if (gfx_text_width(line, F_NORMAL) > SCREEN_W - 28) break;
            n++;
        }
        if (!n) break;
        memcpy(line, p, n);
        line[n] = 0;
        if (row == rows - 1 && p[n] && n > 3) strcpy(line + n - 3, "...");
        gfx_text(14, y + row * 15, line, F_NORMAL, col, 0);
        p += n;
    }
    return row;
}

static void draw(ui_t *u, const char *msg, uint16_t msg_col)
{
    gfx_clear(th.bg);
    // header
    gfx_rect(0, 0, SCREEN_W, 22, th.bar);
    gfx_text(8, 3, "MATH MUSIC", F_BOLD_S, HEX(0xC08CFF), 0);
    char s[64];
    snprintf(s, sizeof(s), "%d / %d", cur + 1, song_n);
    gfx_text(102, 4, s, F_SMALL, th.dim, 0);
    int mode = ok_formula ? st_mode : want_mode;
    bool getting_ready = ok_formula && st_ready >= 0;
    if (getting_ready)
    {
        if (st_wait > 0) snprintf(s, sizeof(s), "Loading %d%% %d:%02d", (int)st_ready, (int)st_wait / 60, (int)st_wait % 60);
        else snprintf(s, sizeof(s), "Loading %d%%", (int)st_ready);
    }
    else if (ok_formula && st_load > 100 && st_live) snprintf(s, sizeof(s), "too heavy: %d%%", (int)st_load);
    else if (ok_formula && mode == M_FUNC)
    {
        char a[12], b[12];
        mmss(a, sizeof(a), st_time);
        if (st_len > 0) { mmss(b, sizeof(b), st_len); snprintf(s, sizeof(s), "%s / %s", a, b); }
        else snprintf(s, sizeof(s), "%s  %d/s", a, (int)st_R);
    }
    else if (mode >= 0 && mode < 4) snprintf(s, sizeof(s), "t = %d/s%s", want_rate, mode == M_FLOAT ? " float" : mode == M_SIGNED ? " signed" : "");
    else s[0] = 0;
    gfx_text(SCREEN_W - 8 - gfx_text_width(s, F_SMALL), 4, s, F_SMALL,
             getting_ready ? HEX(0xFFD166) : ok_formula && st_load > 100 && st_live ? C_RED : th.muted, 0);
    // name + formula
    char nm[48];
    snprintf(nm, sizeof(nm), "%s%s", songs[cur].name, edited ? " *" : "");
    gfx_text(10, 26, nm, F_BOLD, th.bright, st_xy ? 210 : 300);
    if (ok_formula && st_xy)
    {
        snprintf(s, sizeof(s), "x %d  y %d", (int)mj_x, (int)mj_y);
        gfx_round_rect(SCREEN_W - 98, 26, 90, 18, 9, HEX(0x3A2A60));
        gfx_text_center(SCREEN_W - 53, 28, s, F_SMALL, HEX(0xE0D0FF));
    }
    gfx_round_rect(6, 46, SCREEN_W - 12, 48, 8, th.light ? HEX(0xFFFFFF) : HEX(0x0E1A2A));
    uint16_t code_col = ok_formula ? (th.light ? HEX(0x30206A) : HEX(0xFFE066)) : C_RED;
    char info[96] = "";
    if (st_info[0] && ok_formula) snprintf(info, sizeof(info), "%s", st_info);
    else if (ok_formula && st_big > 4000) snprintf(info, sizeof(info), "Sound from a file: %d:%02d long", (int)(st_big / (want_rate ? want_rate : 8000)) / 60, (int)(st_big / (want_rate ? want_rate : 8000)) % 60);
    else if (ok_formula && mode == M_FUNC && src_len > 150) snprintf(info, sizeof(info), "Funcbeat code, %u letters", (unsigned)src_len);
    if (ok_formula && b_state == 2 && st_loops)        // too heavy and endless: a piece, again and again
        snprintf(info + strlen(info), sizeof(info) - strlen(info), "%sHeavy: plays its first %d s again and again",
                 info[0] ? " - " : "", (int)(b_T / (pl.out > 0 ? pl.out : 48000)));
    if (info[0])
    {
        gfx_text(14, 48, info, F_SMALL, th.accent, SCREEN_W - 28);
        wrap_text(shown, 63, 2, code_col);
    }
    else wrap_text(shown, 48, 3, code_col);
    draw_visual();
    draw_extras();
    bool rt = ok_formula && st_rterr_at && esp_timer_get_time() - st_rterr_at < 1500000;
    if (msg) { gfx_round_rect(20, VIS_Y + 30, SCREEN_W - 40, 34, 10, th.card); gfx_text_center(SCREEN_W / 2, VIS_Y + 38, msg, F_BOLD_S, msg_col); }
    else if (!ok_formula && err[0])
    {
        gfx_round_rect(10, VIS_Y + 26, SCREEN_W - 20, 46, 10, th.card);
        gfx_text_center(SCREEN_W / 2, VIS_Y + 30, src ? "Oops! The formula has a mistake:" : songs[cur].name, F_BOLD_S, C_RED);
        gfx_text_center(SCREEN_W / 2, VIS_Y + 50, err, F_SMALL, th.bright);
    }
    else if (rt)
    {
        gfx_round_rect(10, VIS_Y + 26, SCREEN_W - 20, 46, 10, th.card);
        gfx_text_center(SCREEN_W / 2, VIS_Y + 30, "Oops! While playing:", F_BOLD_S, C_RED);
        gfx_text_center(SCREEN_W / 2, VIS_Y + 50, st_rterr, F_SMALL, th.bright);
    }
    // the buttons
    for (int i = 0; i < u->n; i++)
    {
        ui_btn_t *b = &u->b[i];
        bool on = b->id == B_PLAY && playing;
        uint16_t bg = b->id == B_PLAY ? (playing ? HEX(0xFF5C8A) : HEX(0x7A3AD0)) : b->id == B_REC ? HEX(0x8A2A2A) : th.card2;
        gfx_round_rect(b->x, b->y, b->w, b->h, 8, bg);
        gfx_text_center(b->x + b->w / 2, b->y + 7, b->id == B_PLAY ? (on ? "Stop" : "Play") : B_NAME[b->id], F_BOLD_S,
                        b->id == B_PLAY || b->id == B_REC ? HEX(0xFFFFFF) : th.bright);
    }
    ui_focus_frame(u, th.accent);
    lcd_flush();
}

static void too_long(void)
{
    SFX_HIT();
    ui_message("This one is too long for here", "Change it on the PC (the .txt file)", th.bright);
    vTaskDelay(pdMS_TO_TICKS(1800));
}

// change one number or one sign in the formula: a new song
static bool mutate(void)
{
    if (!short_code()) { too_long(); return false; }
    char base[192], tryf[192];
    snprintf(base, sizeof(base), "%.*s", (int)src_len, src);
    for (int attempt = 0; attempt < 20; attempt++)
    {
        snprintf(tryf, sizeof(tryf), "%s", base);
        int nums[40], nn = 0, ops[40], no = 0;
        for (int i = 0; tryf[i]; i++)
        {
            if (isdigit((unsigned char)tryf[i]) && (i == 0 || !isalnum((unsigned char)tryf[i - 1])) && nn < 40) nums[nn++] = i;
            char c = tryf[i], l = i ? tryf[i - 1] : 0, r = tryf[i + 1];
            if (strchr("&|^+", c) && c && l != c && r != c && l != '<' && l != '>' && no < 40) ops[no++] = i;
        }
        if (nn && (rnd(3) || !no))
        {
            int at = nums[rnd(nn)];
            char *end;
            long v = strtol(tryf + at, &end, 0);
            int choice = rnd(5);
            long nv = choice == 0 ? v * 2 : choice == 1 ? v / 2 : choice == 2 ? v + 1 : choice == 3 ? (v > 1 ? v - 1 : v + 2) : 1 + rnd(16);
            if (nv == v) nv = v + 1;
            char rest[192];
            snprintf(rest, sizeof(rest), "%s", end);
            snprintf(tryf + at, sizeof(tryf) - at, "%ld%s", nv, rest);
        }
        else if (no)
        {
            static const char opset[4] = {'&', '|', '^', '+'};
            int at = ops[rnd(no)];
            char c;
            do c = opset[rnd(4)]; while (c == tryf[at]);
            tryf[at] = c;
        }
        set_formula(tryf, want_mode, want_rate);
        if (ok_formula) return true;
    }
    set_formula(base, want_mode, want_rate);
    return false;
}

static void save_song(void)
{
    if (!ok_formula) { SFX_HIT(); return; }
    if (!short_code()) { ui_message("It is already in a file", songs[cur].file >= 0 ? files[songs[cur].file] + 4 : "", th.bright); vTaskDelay(pdMS_TO_TICKS(1500)); return; }
    char name[28];
    snprintf(name, sizeof(name), "%s", songs[cur].name);
    bool was = ui_type_math;
    ui_type_math = false;
    bool go = ui_type("Name for your song", name, sizeof(name));
    ui_type_math = was;
    if (!go || !name[0]) return;
    if (!sd_mount()) { ui_message("No SD card", "The song can't be saved", C_RED); vTaskDelay(pdMS_TO_TICKS(1500)); return; }
    mkdir(DIR_MM, 0775);
    FILE *f = fopen(DIR_MM "/my songs.txt", "a");
    if (!f) { ui_message("Oops", "Couldn't write the file", C_RED); vTaskDelay(pdMS_TO_TICKS(1500)); return; }
    int mode = st_mode >= 0 ? st_mode : M_BYTE;
    fprintf(f, "%s = %.*s @%d%s\n", name, (int)src_len, src, want_rate,
            mode == M_FLOAT ? " float" : mode == M_SIGNED ? " signed" : mode == M_FUNC ? " func" : "");
    fclose(f);
    SFX_SELECT();
    ui_message("Saved!", "in /mathmusic/my songs.txt", C_GREEN);
    vTaskDelay(pdMS_TO_TICKS(1200));
    // the list again (the new song is in the file now)
    bool was_playing = playing;
    playing = false;
    char keep[32];
    snprintf(keep, sizeof(keep), "%s", name);
    load_songs();
    for (int i = song_n - 1; i >= 0; i--) if (!strcmp(songs[i].name, keep)) { cur = i; break; }
    edited = false;
    playing = was_playing;
}

// 30 seconds into a WAV file for the Media Player
static void record(void)
{
    if (!ok_formula || !src) { SFX_HIT(); return; }
    if (!sd_mount()) { ui_message("No SD card", NULL, C_RED); vTaskDelay(pdMS_TO_TICKS(1200)); return; }
    mkdir("/sd/music", 0775);
    struct stat st;
    int n = 1;
    do snprintf(w_path, sizeof(w_path), "/sd/music/math%02d.wav", n++); while (stat(w_path, &st) == 0 && n < 100);
    bool was = playing;
    playing = false;
    w_src = src;
    w_len = src_len;
    w_mode = st_mode >= 0 ? st_mode : want_mode;
    w_rate = want_rate;
    w_progress = 0;
    bool ok = helper_do(W_RECORD, NULL);
    playing = was;
    if (!ok) { ui_message("Oops", w_err, C_RED); vTaskDelay(pdMS_TO_TICKS(1500)); return; }
    SFX_SELECT();
    ui_message("Saved for the Media Player!", w_path + 4, C_GREEN);
    vTaskDelay(pdMS_TO_TICKS(1600));
}

static void edit(void)
{
    if (src && !short_code()) { too_long(); return; }
    char buf[160];
    snprintf(buf, sizeof(buf), "%.*s", (int)src_len, src ? src : "");
    ui_type_math = true;
    bool go = ui_type("Your formula (f(t) = math keys)", buf, sizeof(buf));
    ui_type_math = false;
    if (go && buf[0]) set_formula(buf, want_mode == M_FUNC ? M_AUTO : want_mode, want_rate);
}

static void leave(void)
{
    playing = false;
    sfx_set_render(NULL);
    sfx_set_rate(SFX_RATE);
    helper_do(W_FREE, NULL);
    free(src);
    src = NULL;
}

// MENU: more choices
static input_event_t mm_input(void)
{
    input_event_t ev = input_poll();
    if (ev == EV_EXIT) { leave(); exit_to_bootmenu(); }
    return ev;
}

static void remember_choice(void)
{
    if (edited) return;
    char k[16];
    choice_key(k);
    score_save(k, want_mode * 100000 + want_rate);
}

// MIDI / MP3 / WAV -> Math: pick a file on the SD card, it becomes a new song in /sd/mathmusic
static void convert_menu(void)
{
    if (!sd_mount()) { ui_message("No SD card", NULL, C_RED); vTaskDelay(pdMS_TO_TICKS(1500)); return; }
    mc_file_t *list = heap_caps_malloc(MC_MAX_FILES * sizeof(mc_file_t), MALLOC_CAP_SPIRAM);
    if (!list) return;
    ui_message("Looking on the SD card...", NULL, th.bright);
    int n = mc_find(list, MC_MAX_FILES), sel = 0, top = 0;
    const int ROWS = 6, RY = 50, RH = 28;
    int chosen = -1;
    while (n > 0)
    {
        gfx_clear(th.bg);
        gfx_rect(0, 0, SCREEN_W, 22, th.bar);
        gfx_text(8, 3, "MIDI / MP3 > MATH", F_BOLD_S, HEX(0xC08CFF), 0);
        gfx_text(10, 27, "Pick a file: it becomes a math song", F_SMALL, th.muted, 0);
        if (sel < top) top = sel;
        if (sel >= top + ROWS) top = sel - ROWS + 1;
        for (int r = 0; r < ROWS && top + r < n; r++)
        {
            int i = top + r, y = RY + r * RH;
            const char *dot = strrchr(list[i].name, '.');
            gfx_round_rect(8, y, SCREEN_W - 16, RH - 4, 8, i == sel ? th.accent : th.card);
            gfx_text(16, y + 4, list[i].name, F_SMALL, i == sel ? th.on_accent : th.bright, SCREEN_W - 90);
            char k[8];
            snprintf(k, sizeof(k), "%s", dot ? dot + 1 : "");
            for (char *c = k; *c; c++) *c = toupper((unsigned char)*c);
            gfx_text(SCREEN_W - 16 - gfx_text_width(k, F_SMALL), y + 4, k, F_SMALL, i == sel ? th.on_accent : th.accent, 0);
        }
        char pos[32];
        snprintf(pos, sizeof(pos), "%d / %d", sel + 1, n);
        gfx_text_center(SCREEN_W / 2, SCREEN_H - 20, pos, F_SMALL, th.dim);
        lcd_flush();
        input_event_t ev = mm_input();
        int tx, ty;
        if (touch_tap(&tx, &ty))
        {
            if (ty >= RY && ty < RY + ROWS * RH && top + (ty - RY) / RH < n) { chosen = top + (ty - RY) / RH; break; }
            if (ty < 22) break;
            if (ty >= RY + ROWS * RH) sel = sel + ROWS < n ? sel + ROWS : 0;      // tap below = next page
        }
        if (ev == EV_UP) sel = (sel + n - 1) % n;
        if (ev == EV_DOWN) sel = (sel + 1) % n;
        if (ev == EV_LEFT) sel = sel >= ROWS ? sel - ROWS : 0;
        if (ev == EV_RIGHT) sel = sel + ROWS < n ? sel + ROWS : n - 1;
        if (ev == EV_SELECT) { chosen = sel; break; }
        if (ev == EV_STOP || ev == EV_SELECT_LONG) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (n == 0)
    {
        ui_message("No MIDI, MP3 or WAV files", "Put them in /music on the SD card", th.bright);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    if (chosen < 0) { heap_caps_free(list); return; }
    snprintf(conv_in, sizeof(conv_in), "%s", list[chosen].path);
    static char what[64];
    snprintf(what, sizeof(what), "%s", list[chosen].name);
    heap_caps_free(list);
    playing = false;
    bool ok = helper_do(W_CONVERT, what);
    ok_formula = false;
    if (!ok)
    {
        ui_message("It didn't work", w_err, C_RED);
        vTaskDelay(pdMS_TO_TICKS(2200));
        open_song(cur, true);
        return;
    }
    SFX_SELECT();
    const char *nm = strrchr(conv_out, '/');
    ui_message("Done! A new song:", nm ? nm + 1 : conv_out, C_GREEN);
    vTaskDelay(pdMS_TO_TICKS(1300));
    load_songs();
    int found = -1;
    for (int i = 0; i < song_n; i++)
        if (songs[i].file >= 0 && !strcmp(files[songs[i].file], conv_out)) { found = i; break; }
    open_song(found >= 0 ? found : cur, true);
    score_save("mm_song", cur);
}

static void more_menu(void)
{
    static const char *const items[] = {"Speed of t", "Start again", "Picture / wave", "Kind", "Volume", "MIDI / MP3 > Math", "Close"};
    int n = 7, sel = 0;
    while (1)
    {
        bool func = (ok_formula ? st_mode : want_mode) == M_FUNC;
        gfx_round_rect(40, 6, 240, 30 + n * 30, 12, th.accent);
        gfx_round_rect(42, 8, 236, 26 + n * 30, 11, th.bar);
        gfx_text_center(SCREEN_W / 2, 12, "More", F_BOLD, th.accent);
        for (int i = 0; i < n; i++)
        {
            int y = 34 + i * 30;
            char t[48];
            if (i == 0 && func) snprintf(t, sizeof(t), "Samples per second: %d", (int)st_R);
            else if (i == 0) snprintf(t, sizeof(t), "Speed of t: %d", want_rate);
            else if (i == 4) snprintf(t, sizeof(t), "<  Volume: %d%%  >", (int)vol);
            else if (i == 3) snprintf(t, sizeof(t), "Kind: %s", ok_formula && st_mode >= 0 && st_mode < 4 ? KIND_NAME[st_mode] : want_mode < 4 ? KIND_NAME[want_mode] : "auto");
            else snprintf(t, sizeof(t), "%s", items[i]);
            gfx_round_rect(52, y, 216, 26, 8, i == sel ? th.accent : th.card);
            gfx_text_center(SCREEN_W / 2, y + 5, t, F_SMALL, i == sel ? th.on_accent : th.bright);
        }
        lcd_flush();
        input_event_t ev = mm_input();
        int tx, ty, act = -1;
        if (touch_tap(&tx, &ty) && tx >= 52 && tx < 268 && ty >= 34 && ty < 34 + n * 30) { sel = (ty - 34) / 30; act = sel; }
        if (ev == EV_UP) sel = (sel + n - 1) % n;
        if (ev == EV_DOWN) sel = (sel + 1) % n;
        if (ev == EV_SELECT) act = sel;
        if (ev == EV_STOP || ev == EV_SELECT_LONG) return;
        if (sel == 0 && (ev == EV_LEFT || ev == EV_RIGHT || act == 0))
        {
            static const int R[] = {4000, 6000, 8000, 11025, 16000, 22050, 32000, 44100, 48000};
            static const int FR[] = {8000, 12000, 16000, 24000, 32000, 48000};
            const int *list = func ? FR : R;
            int cnt = func ? 6 : 9, now = func ? st_R : want_rate, k = 0;
            for (int i = 0; i < cnt; i++) if (list[i] <= now) k = i;
            k = (k + (ev == EV_LEFT ? cnt - 1 : 1)) % cnt;
            w_rate = list[k];
            if (!func) want_rate = list[k];
            helper_do(W_RATE, NULL);
            if (!func) remember_choice();
            continue;
        }
        if (act == 1) { if (src) start_code(want_mode, want_rate); playing = ok_formula; return; }
        if (act == 2) { view ^= 1; return; }
        if (act == 3)
        {
            int m = ((ok_formula && st_mode >= 0 ? st_mode : want_mode == M_AUTO ? M_BYTE : want_mode) + 1) % 4;
            if (src) start_code(m, want_rate);
            want_mode = m;
            playing = ok_formula;
            remember_choice();
            return;
        }
        if (sel == 4 && (ev == EV_LEFT || ev == EV_RIGHT || act == 4))
        {
            if (act == 4) set_vol(tx < SCREEN_W / 2 ? vol - 10 : vol + 10);   // tap the left / right half
            else set_vol(vol + (ev == EV_LEFT ? -10 : 10));
            score_save("mm_vol", vol);
            continue;
        }
        if (act == 5) { convert_menu(); return; }
        if (act == 6) return;
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

void app_mathmusic(void)
{
    if (!songs) songs = heap_caps_calloc(MAX_SONGS, sizeof(song_t), MALLOC_CAP_SPIRAM);
    if (!files) files = heap_caps_calloc(MAX_FILES, sizeof(files[0]), MALLOC_CAP_SPIRAM);
    if (!pic) pic = heap_caps_calloc(320 * VIS_H, 2, MALLOC_CAP_SPIRAM);
    if (!songs || !files) return;
    if (!helper && xTaskCreatePinnedToCoreWithCaps(helper_task, "mathjs", 160 * 1024, NULL, 3, &helper, 1, MALLOC_CAP_SPIRAM) != pdPASS)
    {
        helper = NULL;
        ui_message("Not enough memory", NULL, C_RED);
        vTaskDelay(pdMS_TO_TICKS(1500));
        return;
    }
    playing = false;
    sfx_set_render(NULL);
    out_rate = sfx_set_rate(48000) ? 48000 : sfx_rate();   // the speaker at a browser's speed
    sfx_set_render(render);
    ui_message("Loading the songs...", NULL, th.bright);
    load_songs();
    if (!song_n) { leave(); return; }
    set_vol(score_load("mm_vol", 150));
    int crashed = score_load("mm_try", 0);           // a song that stopped the device the last time
    if (crashed > 0)
    {
        score_save("mm_try", 0);
        open_song(crashed - 1, false);
    }
    else open_song(score_load("mm_song", 0), true);

    static EXT_RAM_BSS_ATTR ui_t u;
    ui_clear(&u);
    for (int i = 0; i < B_COUNT; i++) ui_add(&u, 4 + i * 45, 204, 42, 30, i);
    ui_focus(&u, B_PLAY);
    int tx, ty;
    while (touch_tap(&tx, &ty)) {}
    const char *msg = NULL;
    int64_t msg_until = 0;
    while (1)
    {
        if (guard_until && st_ready >= 0) guard_until = millis() + 3000;   // (working out: wait for real playing)
        if (guard_until && millis() > guard_until) { guard_until = 0; score_save("mm_try", 0); }
        static bool tested;
        if (!tested && devtest_active())          // test mode (the PC sent something): the math tests, results in the log
        {
            tested = true;
            bool was = playing;
            playing = false;
            helper_do(W_TEST, "Testing the math...");
            playing = was;
        }
        // the joystick plays x and y in formulas that use them
        bool xy = ok_formula && st_xy;
        if (xy)
        {
            mj_x = (input_joy_x() + 100) * 255 / 200;
            mj_y = (input_stick_y() + 100) * 255 / 200;
        }
        draw(&u, millis() < msg_until ? msg : NULL, C_GREEN);
        input_event_t ev = mm_input();
        int act = -1;
        if (xy && ev >= EV_UP && ev <= EV_RIGHT) ev = EV_NONE;   // the stick is busy playing
        if (ev == EV_LEFT || ev == EV_RIGHT) { if (ui_nav(&u, ev)) SFX_MOVE(); }
        else if (ev == EV_UP) act = B_EDIT;
        else if (ev == EV_DOWN) act = B_MIX;
        else if (ev == EV_SELECT) act = ui_focus_id(&u);
        else if (ev == EV_SELECT_LONG) more_menu();
        else if (ev == EV_OPTION) view ^= 1;   // (MODE: also switches the game sounds; here = the view)
        else if (ev == EV_STOP) break;
        int vx, vy;
        static bool vol_drag;
        if (touch_read(&vx, &vy) && vx >= VB_X - 10 && vy >= VIS_Y && vy < VIS_Y + VIS_H)
        {
            set_vol((VB_Y + VB_H - vy) * VOL_MAX / VB_H);      // slide a finger on the bar
            vol_drag = true;
        }
        else if (vol_drag) { vol_drag = false; score_save("mm_vol", vol); }
        if (touch_tap(&tx, &ty))
        {
            if (tx >= VB_X - 10 && ty >= VIS_Y && ty < VIS_Y + VIS_H) continue;    // (that was the volume bar)
            if (tx >= MK_X && tx < MK_X + MK_W && ty >= MK_Y - 4 && ty < MK_Y + MK_H + 4) { convert_menu(); continue; }
            act = ui_hit(&u, tx, ty);
            if (act >= 0) ui_focus(&u, act);
            else if (ty >= 46 && ty < 94) act = B_EDIT;            // tap the formula = edit it
            else if (ty >= VIS_Y && ty < VIS_Y + VIS_H) view ^= 1;  // tap the picture = the other view
            else if (ty < 22) more_menu();
        }
        switch (act)
        {
        case B_PREV: open_song(cur - 1, true); score_save("mm_song", cur); break;
        case B_NEXT: open_song(cur + 1, true); score_save("mm_song", cur); break;
        case B_PLAY:
            if (!src) { open_song(cur, true); score_save("mm_song", cur); }
            else playing = !playing && ok_formula;
            break;
        case B_EDIT: edit(); break;
        case B_MIX: if (mutate()) { msg = "Mixed: a new song!"; msg_until = millis() + 900; } break;
        case B_SAVE: save_song(); break;
        case B_REC: record(); break;
        }
        vTaskDelay(pdMS_TO_TICKS(30));
    }
    if (guard_until) { guard_until = 0; score_save("mm_try", 0); }
    leave();
}
