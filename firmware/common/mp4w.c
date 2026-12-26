// MP4 writer: see mp4w.h.
//
// The file:  ftyp | mdat (all pictures and sound, in the order they come) | moov (the table of contents)
// The table of contents is written at the end, when all sizes and places are known. Every picture and every piece of
// sound is its own "chunk", so the tables stay simple: one place, one size, one duration per sample.
#include "mp4w.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_heap_caps.h"

typedef struct { uint32_t *v; int n, cap; } vec_t;

struct mp4w {
    FILE *f;
    int w, h, rate, ch;
    uint32_t pos;               // bytes written so far
    uint32_t mdat_at;
    uint8_t sps[64], pps[64];
    int sps_n, pps_n;
    vec_t v_size, v_off, v_time, v_key;   // pictures
    vec_t a_size, a_off;                   // sound
    uint8_t *tmp;
    int tmp_cap;
    bool bad;
};

static bool push(vec_t *v, uint32_t x)
{
    if (v->n == v->cap)
    {
        int c = v->cap ? v->cap * 2 : 1024;
        uint32_t *p = heap_caps_realloc(v->v, c * 4, MALLOC_CAP_SPIRAM);
        if (!p) return false;
        v->v = p;
        v->cap = c;
    }
    v->v[v->n++] = x;
    return true;
}

static void w32(uint8_t *p, uint32_t x) { p[0] = x >> 24; p[1] = x >> 16; p[2] = x >> 8; p[3] = x; }

static bool put(mp4w_t *m, const void *d, int n)
{
    if (m->bad) return false;
    if (fwrite(d, 1, n, m->f) != (size_t)n) { m->bad = true; return false; }
    m->pos += n;
    return true;
}

mp4w_t *mp4w_open(const char *path, int width, int height, int audio_rate, int channels)
{
    mp4w_t *m = heap_caps_calloc(1, sizeof(mp4w_t), MALLOC_CAP_SPIRAM);
    if (!m) return NULL;
    m->f = fopen(path, "wb");
    if (!m->f) { free(m); return NULL; }
    setvbuf(m->f, NULL, _IOFBF, 32 * 1024);
    m->w = width;
    m->h = height;
    m->rate = audio_rate;
    m->ch = channels < 1 ? 1 : channels > 2 ? 2 : channels;
    static const uint8_t ftyp[] = {0, 0, 0, 0x1C, 'f', 't', 'y', 'p', 'i', 's', 'o', 'm', 0, 0, 2, 0,
                                   'i', 's', 'o', 'm', 'i', 's', 'o', '2', 'a', 'v', 'c', '1', 'm', 'p', '4', '1'};
    put(m, ftyp, sizeof(ftyp));
    m->mdat_at = m->pos;
    static const uint8_t mdat[] = {0, 0, 0, 0, 'm', 'd', 'a', 't'};
    put(m, mdat, 8);
    return m->bad ? (fclose(m->f), free(m), NULL) : m;
}

bool mp4w_video(mp4w_t *m, const uint8_t *d, int len, uint32_t time_ms)
{
    if (!m || m->bad) return false;
    if (m->tmp_cap < len + 64)
    {
        free(m->tmp);
        m->tmp_cap = len + 16 * 1024;
        m->tmp = heap_caps_malloc(m->tmp_cap, MALLOC_CAP_SPIRAM);
        if (!m->tmp) { m->bad = true; return false; }
    }
    // Annex B (start codes) -> MP4 (each NAL with its length in front). SPS / PPS go into the table of contents.
    int out = 0, i = 0;
    bool key = false;
    while (i < len)
    {
        int s = i;
        while (s + 3 <= len && !(d[s] == 0 && d[s + 1] == 0 && d[s + 2] == 1)) s++;
        if (s + 3 > len) break;
        int start = s + 3, e = start;
        while (e + 3 <= len && !(d[e] == 0 && d[e + 1] == 0 && (d[e + 2] == 1 || (d[e + 2] == 0 && e + 3 < len && d[e + 3] == 1)))) e++;
        if (e + 3 > len) e = len;
        int n = e - start, type = d[start] & 31;
        if (type == 7 && n <= (int)sizeof(m->sps)) { memcpy(m->sps, d + start, n); m->sps_n = n; }
        else if (type == 8 && n <= (int)sizeof(m->pps)) { memcpy(m->pps, d + start, n); m->pps_n = n; }
        else if (n > 0 && type != 9)
        {
            if (type == 5) key = true;
            w32(m->tmp + out, n);
            memcpy(m->tmp + out + 4, d + start, n);
            out += 4 + n;
        }
        i = e;
    }
    if (!out) return true;              // only SPS / PPS
    uint32_t at = m->pos;
    if (!put(m, m->tmp, out)) return false;
    if (!push(&m->v_size, out) || !push(&m->v_off, at) || !push(&m->v_time, time_ms) || !push(&m->v_key, key)) { m->bad = true; return false; }
    return true;
}

bool mp4w_audio(mp4w_t *m, const uint8_t *aac, int len)
{
    if (!m || m->bad || !m->rate || len <= 0) return false;
    uint32_t at = m->pos;
    if (!put(m, aac, len)) return false;
    if (!push(&m->a_size, len) || !push(&m->a_off, at)) { m->bad = true; return false; }
    return true;
}

uint32_t mp4w_bytes(mp4w_t *m) { return m ? m->pos : 0; }
uint32_t mp4w_frames(mp4w_t *m) { return m ? m->v_size.n : 0; }

// ---------------------------------------------------------------- the table of contents (built in memory)
typedef struct { uint8_t *p; int n, cap; bool bad; } buf_t;
static void b_need(buf_t *b, int n)
{
    if (b->n + n <= b->cap) return;
    int c = b->cap ? b->cap * 2 : 64 * 1024;
    while (c < b->n + n) c *= 2;
    uint8_t *p = heap_caps_realloc(b->p, c, MALLOC_CAP_SPIRAM);
    if (!p) { b->bad = true; return; }
    b->p = p;
    b->cap = c;
}
static void b8(buf_t *b, uint8_t x) { b_need(b, 1); if (!b->bad) b->p[b->n++] = x; }
static void b16(buf_t *b, uint16_t x) { b8(b, x >> 8); b8(b, x); }
static void b32(buf_t *b, uint32_t x) { b_need(b, 4); if (!b->bad) { w32(b->p + b->n, x); b->n += 4; } }
static void bn(buf_t *b, const void *d, int n) { b_need(b, n); if (!b->bad) { memcpy(b->p + b->n, d, n); b->n += n; } }
static void bz(buf_t *b, int n) { while (n--) b8(b, 0); }
static int box(buf_t *b, const char *type) { int at = b->n; b32(b, 0); bn(b, type, 4); return at; }
static int fbox(buf_t *b, const char *type, int version, int flags) { int at = box(b, type); b32(b, (version << 24) | flags); return at; }
static void end(buf_t *b, int at) { if (!b->bad) w32(b->p + at, b->n - at); }
static void matrix(buf_t *b) { static const uint32_t mx[9] = {0x10000, 0, 0, 0, 0x10000, 0, 0, 0, 0x40000000}; for (int i = 0; i < 9; i++) b32(b, mx[i]); }

static uint32_t video_duration_ms(mp4w_t *m, uint32_t *last_dur)
{
    int n = m->v_time.n;
    uint32_t d = n >= 2 ? m->v_time.v[n - 1] - m->v_time.v[n - 2] : 40;
    if (d == 0 || d > 2000) d = 40;
    *last_dur = d;
    return n ? m->v_time.v[n - 1] - m->v_time.v[0] + d : 0;
}

static void stco(buf_t *b, vec_t *off)
{
    int s = fbox(b, "stco", 0, 0);
    b32(b, off->n);
    for (int i = 0; i < off->n; i++) b32(b, off->v[i]);
    end(b, s);
}
static void stsc_one(buf_t *b)
{
    int s = fbox(b, "stsc", 0, 0);
    b32(b, 1);
    b32(b, 1); b32(b, 1); b32(b, 1);   // from chunk 1 on: 1 sample per chunk, description 1
    end(b, s);
}
static void stsz(buf_t *b, vec_t *sz)
{
    int s = fbox(b, "stsz", 0, 0);
    b32(b, 0);
    b32(b, sz->n);
    for (int i = 0; i < sz->n; i++) b32(b, sz->v[i]);
    end(b, s);
}
static void dinf(buf_t *b)
{
    int d = box(b, "dinf");
    int r = fbox(b, "dref", 0, 0);
    b32(b, 1);
    int u = fbox(b, "url ", 0, 1);
    end(b, u);
    end(b, r);
    end(b, d);
}
static void tkhd(buf_t *b, int id, uint32_t dur_ms, int w, int h, bool audio)
{
    int s = fbox(b, "tkhd", 0, 3);
    b32(b, 0); b32(b, 0); b32(b, id); b32(b, 0); b32(b, dur_ms);
    bz(b, 8);
    b16(b, 0); b16(b, audio ? 1 : 0);
    b16(b, audio ? 0x0100 : 0); b16(b, 0);
    matrix(b);
    b32(b, w << 16); b32(b, h << 16);
    end(b, s);
}
static void mdhd_hdlr(buf_t *b, uint32_t scale, uint32_t dur, const char *type, const char *name)
{
    int s = fbox(b, "mdhd", 0, 0);
    b32(b, 0); b32(b, 0); b32(b, scale); b32(b, dur);
    b16(b, 0x55C4); b16(b, 0);         // language "und"
    end(b, s);
    s = fbox(b, "hdlr", 0, 0);
    b32(b, 0); bn(b, type, 4); bz(b, 12); bn(b, name, strlen(name) + 1);
    end(b, s);
}

static void video_trak(mp4w_t *m, buf_t *b)
{
    uint32_t last, dur = video_duration_ms(m, &last);
    int t = box(b, "trak");
    tkhd(b, 1, dur, m->w, m->h, false);
    int md = box(b, "mdia");
    mdhd_hdlr(b, 1000, dur, "vide", "Video");
    int mi = box(b, "minf");
    int v = fbox(b, "vmhd", 0, 1); bz(b, 8); end(b, v);
    dinf(b);
    int st = box(b, "stbl");
    // stsd: avc1 + avcC
    int sd = fbox(b, "stsd", 0, 0);
    b32(b, 1);
    int a = box(b, "avc1");
    bz(b, 6); b16(b, 1);
    bz(b, 16);
    b16(b, m->w); b16(b, m->h);
    b32(b, 0x00480000); b32(b, 0x00480000); b32(b, 0); b16(b, 1);
    bz(b, 32);
    b16(b, 0x18); b16(b, 0xFFFF);
    int c = box(b, "avcC");
    b8(b, 1); b8(b, m->sps_n > 3 ? m->sps[1] : 66); b8(b, m->sps_n > 3 ? m->sps[2] : 0); b8(b, m->sps_n > 3 ? m->sps[3] : 30);
    b8(b, 0xFF); b8(b, 0xE1); b16(b, m->sps_n); bn(b, m->sps, m->sps_n);
    b8(b, 1); b16(b, m->pps_n); bn(b, m->pps, m->pps_n);
    end(b, c);
    end(b, a);
    end(b, sd);
    // stts: how long each picture shows
    int s = fbox(b, "stts", 0, 0);
    int cnt_at = b->n;
    b32(b, 0);
    int entries = 0;
    for (int i = 0; i < m->v_time.n;)
    {
        uint32_t d = i + 1 < m->v_time.n ? m->v_time.v[i + 1] - m->v_time.v[i] : last;
        if (d == 0) d = 1;
        int j = i + 1;
        while (j < m->v_time.n)
        {
            uint32_t d2 = j + 1 < m->v_time.n ? m->v_time.v[j + 1] - m->v_time.v[j] : last;
            if (d2 == 0) d2 = 1;
            if (d2 != d) break;
            j++;
        }
        b32(b, j - i); b32(b, d);
        entries++;
        i = j;
    }
    if (!b->bad) w32(b->p + cnt_at, entries);
    end(b, s);
    // stss: which pictures are whole pictures (the others only hold changes)
    s = fbox(b, "stss", 0, 0);
    cnt_at = b->n;
    b32(b, 0);
    int keys = 0;
    for (int i = 0; i < m->v_key.n; i++) if (m->v_key.v[i]) { b32(b, i + 1); keys++; }
    if (!b->bad) w32(b->p + cnt_at, keys);
    end(b, s);
    stsc_one(b);
    stsz(b, &m->v_size);
    stco(b, &m->v_off);
    end(b, st);
    end(b, mi);
    end(b, md);
    end(b, t);
}

static int freq_index(int r)
{
    static const int f[] = {96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000};
    for (int i = 0; i < 12; i++) if (f[i] == r) return i;
    return 4;
}

static void audio_trak(mp4w_t *m, buf_t *b)
{
    uint32_t dur = m->a_size.n * 1024u, dur_ms = (uint32_t)((uint64_t)dur * 1000 / m->rate);
    int t = box(b, "trak");
    tkhd(b, 2, dur_ms, 0, 0, true);
    int md = box(b, "mdia");
    mdhd_hdlr(b, m->rate, dur, "soun", "Sound");
    int mi = box(b, "minf");
    int sm = fbox(b, "smhd", 0, 0); b32(b, 0); end(b, sm);
    dinf(b);
    int st = box(b, "stbl");
    int sd = fbox(b, "stsd", 0, 0);
    b32(b, 1);
    int a = box(b, "mp4a");
    bz(b, 6); b16(b, 1);
    bz(b, 8);
    b16(b, m->ch); b16(b, 16); b32(b, 0);
    b32(b, (m->rate < 65536 ? m->rate : 0) << 16);
    // esds: the decoder needs the 2-byte AudioSpecificConfig (AAC-LC, rate, channels)
    int e = fbox(b, "esds", 0, 0);
    uint16_t asc = (2 << 11) | (freq_index(m->rate) << 7) | (m->ch << 3);
    b8(b, 0x03); b8(b, 25); b16(b, 2); b8(b, 0);               // ES descriptor, ES id 2
    b8(b, 0x04); b8(b, 17); b8(b, 0x40); b8(b, 0x15);           // decoder config: MPEG-4 audio, audio stream
    b8(b, 0); b16(b, 0);                                         // buffer size
    b32(b, 64000); b32(b, 64000);                                 // bitrates
    b8(b, 0x05); b8(b, 2); b16(b, asc);                          // decoder specific info
    b8(b, 0x06); b8(b, 1); b8(b, 2);                             // SL config
    end(b, e);
    end(b, a);
    end(b, sd);
    int s = fbox(b, "stts", 0, 0);
    b32(b, 1); b32(b, m->a_size.n); b32(b, 1024);
    end(b, s);
    stsc_one(b);
    stsz(b, &m->a_size);
    stco(b, &m->a_off);
    end(b, st);
    end(b, mi);
    end(b, md);
    end(b, t);
}

bool mp4w_close(mp4w_t *m)
{
    if (!m) return false;
    bool ok = !m->bad && m->v_size.n > 0;
    if (ok)
    {
        // the size of the mdat box
        uint32_t mdat_size = m->pos - m->mdat_at;
        buf_t b = {0};
        uint32_t last, vdur = video_duration_ms(m, &last);
        int moov = box(&b, "moov");
        int mv = fbox(&b, "mvhd", 0, 0);
        b32(&b, 0); b32(&b, 0); b32(&b, 1000); b32(&b, vdur);
        b32(&b, 0x00010000); b16(&b, 0x0100); bz(&b, 10);
        matrix(&b);
        bz(&b, 24);
        b32(&b, m->rate && m->a_size.n ? 3 : 2);
        end(&b, mv);
        video_trak(m, &b);
        if (m->rate && m->a_size.n) audio_trak(m, &b);
        end(&b, moov);
        ok = !b.bad && put(m, b.p, b.n);
        free(b.p);
        if (ok)
        {
            uint8_t sz[4];
            w32(sz, mdat_size);
            fflush(m->f);
            ok = fseek(m->f, m->mdat_at, SEEK_SET) == 0 && fwrite(sz, 1, 4, m->f) == 4;
        }
    }
    if (fclose(m->f) != 0) ok = false;
    free(m->v_size.v); free(m->v_off.v); free(m->v_time.v); free(m->v_key.v);
    free(m->a_size.v); free(m->a_off.v); free(m->tmp);
    free(m);
    return ok;
}
