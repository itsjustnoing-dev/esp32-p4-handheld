// Math Music: MIDI / MP3 / WAV -> a math song, the same way Bytebeat Studio v7 does it (see mathconv.h).
//
// MIDI: the notes of every track become lists [note, start, end, loudness] (seconds), the drums (channel 10)
//       [drum, start, loudness]; then the same player code the Studio writes. Math Music recognises that code and
//       plays it with its fast C version.
// Sound: mixed to one channel, 8000 samples per second, every sample one letter (1..255, never " \ or a new line).
#include "mathconv.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <stdint.h>
#include <math.h>
#include <dirent.h>
#include <sys/stat.h>
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MINIMP3_IMPLEMENTATION
#define MINIMP3_NO_SIMD
#include "minimp3.h"

#define DIR_OUT "/sd/mathmusic"

static void *pmalloc(size_t n) { return heap_caps_malloc(n ? n : 1, MALLOC_CAP_SPIRAM); }
static void *prealloc(void *p, size_t n) { return heap_caps_realloc(p, n, MALLOC_CAP_SPIRAM); }

// ------------------------------------------------------------------ finding the files

static const char *kind_of(const char *name)
{
    const char *dot = strrchr(name, '.');
    if (!dot) return NULL;
    if (!strcasecmp(dot, ".mid") || !strcasecmp(dot, ".midi")) return "mid";
    if (!strcasecmp(dot, ".mp3")) return "mp3";
    if (!strcasecmp(dot, ".wav")) return "wav";
    return NULL;
}

static int by_name(const void *a, const void *b) { return strcasecmp(((const mc_file_t *)a)->name, ((const mc_file_t *)b)->name); }

int mc_find(mc_file_t *list, int max)
{
    static const char *const dirs[] = {"/sd", "/sd/music", "/sd/music", "/sd/midi", "/sd/mathmusic", "/sd/recordings", "/sd/recordings/voice", "/sd/sounds"};
    int n = 0;
    for (int d = 0; d < (int)(sizeof(dirs) / sizeof(dirs[0])) && n < max; d++)
    {
        DIR *dir = opendir(dirs[d]);
        if (!dir) continue;
        struct dirent *e;
        while ((e = readdir(dir)) && n < max)
        {
            if (e->d_name[0] == '.' || !kind_of(e->d_name)) continue;
            snprintf(list[n].path, sizeof(list[n].path), "%s/%s", dirs[d], e->d_name);
            snprintf(list[n].name, sizeof(list[n].name), "%s", e->d_name);
            n++;
        }
        closedir(dir);
    }
    qsort(list, n, sizeof(mc_file_t), by_name);
    return n;
}

// "/sd/music/My song.mid" -> "/sd/mathmusic/My song.js" (or "My song 2.js" when that is there already)
static void out_name(const char *path, const char *ext, char *out, int outlen)
{
    const char *b = strrchr(path, '/');
    b = b ? b + 1 : path;
    char base[64];
    snprintf(base, sizeof(base), "%s", b);
    char *dot = strrchr(base, '.');
    if (dot) *dot = 0;
    mkdir(DIR_OUT, 0777);
    struct stat st;
    for (int i = 1; i < 100; i++)
    {
        if (i == 1) snprintf(out, outlen, DIR_OUT "/%s.%s", base, ext);
        else snprintf(out, outlen, DIR_OUT "/%s %d.%s", base, i, ext);
        if (stat(out, &st) != 0) return;
    }
}

// ------------------------------------------------------------------ MIDI (like parseMidiFile in the Studio)

typedef struct { uint32_t tick; uint8_t on, ch, note, vel; } mev_t;
typedef struct { mev_t *e; int n, cap; } mtrack_t;
typedef struct { uint32_t tick, us; int order; } tempo_t;

static const uint8_t *mp, *mend;
static bool mbad;
static int rd8(void) { if (mp >= mend) { mbad = true; return 0; } return *mp++; }
static uint32_t rd_vlq(void)
{
    uint32_t v = 0;
    int b, k = 0;
    do { b = rd8(); v = (v << 7) | (b & 0x7F); } while ((b & 0x80) && !mbad && ++k < 5);
    return v;
}

static tempo_t *tempos;
static int ntempo;
static int ppq;

static int by_tick(const void *a, const void *b)
{
    const tempo_t *x = a, *y = b;
    if (x->tick != y->tick) return x->tick < y->tick ? -1 : 1;
    return x->order - y->order;                   // (a stable sort, like JavaScript's)
}

// +sec.toFixed(5), as text the way JSON.stringify writes it, and as a number
static double sec_text(uint32_t target, char *txt)
{
    double sec = 0;
    uint32_t prev = 0, cur = 500000;
    for (int i = 0; i < ntempo; i++)
    {
        if (tempos[i].tick >= target) break;
        sec += ((double)(tempos[i].tick - prev) / ppq) * (cur / 1e6);
        prev = tempos[i].tick;
        cur = tempos[i].us;
    }
    sec += ((double)(target - prev) / ppq) * (cur / 1e6);
    char b[40];
    snprintf(b, sizeof(b), "%.5f", sec);
    char *e = b + strlen(b);
    while (e > b && e[-1] == '0') *--e = 0;
    if (e > b && e[-1] == '.') *--e = 0;
    if (!strcmp(b, "-0")) strcpy(b, "0");
    strcpy(txt, b);
    return strtod(b, NULL);
}

static void vel_text(int d2, char *txt)                  // +(d2 / 127).toFixed(2)
{
    char b[16];
    snprintf(b, sizeof(b), "%.2f", d2 / 127.0);
    char *e = b + strlen(b);
    while (e > b && e[-1] == '0') *--e = 0;
    if (e > b && e[-1] == '.') *--e = 0;
    strcpy(txt, b);
}

static const char MIDI_TAIL[] =
    "var wav = [\n"
    "  (p, d) => ((p * 2 % 1) - 0.5) * 0.6 + sin(p * PI * 2) * 0.4,\n"
    "  (p, d) => ((p % 1) < 0.5 ? 0.5 : -0.5) * exp(-d * 3),\n"
    "  (p, d) => sin(p * PI * 2) * 0.8\n"
    "];\n"
    "var drm = {\n"
    "  36: t => sin(sqrt(t * 28000)) * exp(-t * 14),\n"
    "  38: t => (sin(t * 1100) * 0.5 + (random() - 0.5) * 0.6) * exp(-t * 18),\n"
    "  42: t => (random() - 0.5) * 0.45 * exp(-t * 45),\n"
    "  46: t => (random() - 0.5) * 0.45 * exp(-t * 10),\n"
    "  49: t => (random() - 0.5) * 0.6 * exp(-t * 3.5)\n"
    "};\n\n"
    "return function(time) {\n"
    "  var out = 0;\n"
    "  for (var i = 0; i < trM.length; i++) {\n"
    "    var tr = trM[i];\n"
    "    for (var j = 0; j < tr.length; j++) {\n"
    "      var n = tr[j];\n"
    "      if (time >= n[1] && time < n[2]) {\n"
    "        var dur = time - n[1];\n"
    "        var env = min(dur * 80, 1) * min((n[2] - time) * 60, 1);\n"
    "        var freq = 440 * (2 ** ((n[0] - 69) / 12));\n"
    "        out += wav[i % wav.length](dur * freq, dur) * env * (n[3] || 0.8) * 0.22;\n"
    "      }\n"
    "    }\n"
    "  }\n"
    "  for (var i = 0; i < trD.length; i++) {\n"
    "    var tr = trD[i];\n"
    "    for (var j = 0; j < tr.length; j++) {\n"
    "      var d = tr[j];\n"
    "      if (time >= d[1] && time < d[1] + 0.6) {\n"
    "        out += (drm[d[0]] || drm[42])(time - d[1]) * (d[2] || 0.8) * 0.35;\n"
    "      }\n"
    "    }\n"
    "  }\n"
    "  return tanh(out);\n"
    "};";

typedef struct { uint8_t ch, note, vel; uint32_t tick; } pend_t;

// one track: its notes (drums = false) or its drums, written as a JSON list. false = the track has none
static bool write_track(FILE *f, const mtrack_t *t, bool drums, bool first, int *count)
{
    static pend_t *pend;
    static int pcap;
    int np = 0, written = 0;
    char a[40], b[40], v[16];
    for (int i = 0; i < t->n; i++)
    {
        const mev_t *e = &t->e[i];
        if (e->on)
        {
            if (e->ch == 9)
            {
                if (!drums) continue;
                sec_text(e->tick, a);
                vel_text(e->vel, v);
                fprintf(f, "%s%s[%d,%s,%s]", written ? "," : first ? "[" : ",[", "", e->note, a, v);
                written++;
                continue;
            }
            if (drums) continue;
            if (np >= pcap)
            {
                int nc = pcap ? pcap * 2 : 256;
                pend_t *q = prealloc(pend, nc * sizeof(pend_t));
                if (!q) return written > 0;
                pend = q;
                pcap = nc;
            }
            pend[np++] = (pend_t){e->ch, e->note, e->vel, e->tick};
            continue;
        }
        if (drums) continue;
        int k = 0;
        while (k < np && (pend[k].ch != e->ch || pend[k].note != e->note)) k++;   // the oldest one of that key
        if (k == np) continue;
        pend_t s = pend[k];
        memmove(pend + k, pend + k + 1, (np - k - 1) * sizeof(pend_t));
        np--;
        double ss = sec_text(s.tick, a), es = sec_text(e->tick, b);
        if (!(es > ss)) continue;
        vel_text(s.vel, v);
        fprintf(f, "%s[%d,%s,%s,%s]", written ? "," : first ? "[" : ",[", s.note, a, b, v);
        written++;
    }
    if (written) fputc(']', f);
    *count += written;
    return written > 0;
}

static bool midi_convert(const char *path, volatile int *progress, char *out, int outlen, char *err, int errlen)
{
    FILE *f = fopen(path, "rb");
    if (!f) { snprintf(err, errlen, "Can't open the file"); return false; }
    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (size < 14 || size > 8 << 20) { fclose(f); snprintf(err, errlen, "This MIDI file is too big or empty"); return false; }
    uint8_t *data = pmalloc(size);
    if (!data) { fclose(f); snprintf(err, errlen, "Not enough memory"); return false; }
    size_t got = fread(data, 1, size, f);
    fclose(f);
    mp = data;
    mend = data + got;
    mbad = false;
    bool ok = false;
    mtrack_t *tr = NULL;
    int ntr = 0;
    tempos = NULL;
    ntempo = 0;
    if (memcmp(data, "MThd", 4)) { snprintf(err, errlen, "Not a valid MIDI file."); goto done; }
    mp += 4;
    uint32_t hl = (uint32_t)rd8() << 24 | rd8() << 16 | rd8() << 8 | rd8();
    mp += 2;
    int ntracks = rd8() << 8 | rd8();
    ppq = rd8() << 8 | rd8();
    if (hl > 6) mp += hl - 6;
    if (ppq <= 0 || ppq >= 0x8000) { snprintf(err, errlen, "This MIDI file counts time in a way that isn't supported"); goto done; }
    int tcap = 16;
    tempos = pmalloc(tcap * sizeof(tempo_t));
    tr = heap_caps_calloc(ntracks ? ntracks : 1, sizeof(mtrack_t), MALLOC_CAP_SPIRAM);
    if (!tempos || !tr) { snprintf(err, errlen, "Not enough memory"); goto done; }
    tempos[ntempo++] = (tempo_t){0, 500000, 0};
    for (int t = 0; t < ntracks && !mbad; t++)
    {
        if (mend - mp < 8 || memcmp(mp, "MTrk", 4)) break;
        mp += 4;
        uint32_t len = (uint32_t)rd8() << 24 | rd8() << 16 | rd8() << 8 | rd8();
        const uint8_t *end = mp + len > mend ? mend : mp + len;
        uint32_t tick = 0;
        int last = 0;
        mtrack_t *T = &tr[ntr++];
        while (mp < end && !mbad)
        {
            tick += rd_vlq();
            int status = mp < mend ? *mp : 0;
            if (status < 0x80) status = last;
            else { mp++; last = status; }
            if (status == 0xFF)
            {
                int type = rd8();
                uint32_t l = rd_vlq();
                if (type == 0x51 && l == 3 && mend - mp >= 3)
                {
                    if (ntempo >= tcap)
                    {
                        tempo_t *q = prealloc(tempos, tcap * 2 * sizeof(tempo_t));
                        if (!q) { snprintf(err, errlen, "Not enough memory"); goto done; }
                        tempos = q;
                        tcap *= 2;
                    }
                    tempos[ntempo] = (tempo_t){tick, (uint32_t)mp[0] << 16 | mp[1] << 8 | mp[2], ntempo};
                    ntempo++;
                }
                mp += l;
            }
            else if (status == 0xF0 || status == 0xF7) mp += rd_vlq();
            else
            {
                int cmd = status & 0xF0, ch = status & 0x0F;
                int d1 = rd8(), d2 = (cmd == 0xC0 || cmd == 0xD0) ? 0 : rd8();
                int on = (cmd == 0x90 && d2 > 0) ? 1 : (cmd == 0x80 || (cmd == 0x90 && d2 == 0)) ? 0 : -1;
                if (on < 0) continue;
                if (T->n >= T->cap)
                {
                    int nc = T->cap ? T->cap * 2 : 512;
                    mev_t *q = prealloc(T->e, nc * sizeof(mev_t));
                    if (!q) { snprintf(err, errlen, "Not enough memory"); goto done; }
                    T->e = q;
                    T->cap = nc;
                }
                T->e[T->n++] = (mev_t){tick, (uint8_t)on, (uint8_t)ch, (uint8_t)(d1 & 127), (uint8_t)(d2 & 127)};
            }
        }
        mp = end;
        mbad = false;
        if (progress) *progress = 10 + 30 * (t + 1) / (ntracks ? ntracks : 1);
    }
    qsort(tempos, ntempo, sizeof(tempo_t), by_tick);
    out_name(path, "js", out, outlen);
    FILE *o = fopen(out, "w");
    if (!o) { snprintf(err, errlen, "Can't write in " DIR_OUT); goto done; }
    setvbuf(o, NULL, _IOFBF, 16384);
    int notes = 0, drums = 0, tm = 0, td = 0;
    fputs("var trM = [", o);
    for (int t = 0; t < ntr; t++)
    {
        if (write_track(o, &tr[t], false, tm == 0, &notes)) tm++;
        if (progress) *progress = 40 + 30 * (t + 1) / ntr;
        vTaskDelay(1);
    }
    fputs("];\nvar trD = [", o);
    for (int t = 0; t < ntr; t++)
    {
        if (write_track(o, &tr[t], true, td == 0, &drums)) td++;
        if (progress) *progress = 70 + 29 * (t + 1) / ntr;
    }
    fputs("];\n", o);
    fputs(MIDI_TAIL, o);
    bool wr_ok = !ferror(o);
    fclose(o);
    if (!wr_ok) { remove(out); snprintf(err, errlen, "The SD card is full?"); goto done; }
    if (notes + drums == 0) { remove(out); snprintf(err, errlen, "No notes in this MIDI file"); goto done; }
    ok = true;
done:
    for (int t = 0; t < ntr; t++) heap_caps_free(tr[t].e);
    heap_caps_free(tr);
    heap_caps_free(tempos);
    heap_caps_free(data);
    tempos = NULL;
    return ok;
}

// ------------------------------------------------------------------ sound (like extractAudioToBytebeat)

#define OUT_RATE 8000
typedef struct
{
    uint8_t *b;
    uint32_t n, max;
    double src_rate, pos;                // the next 8000/s sample ends at source sample 'pos'
    double sum;
    int cnt;
    double last;
} snd_t;

static inline uint8_t to_byte(double x)
{
    if (x > 1) x = 1;
    if (x < -1) x = -1;
    int b = (int)floor((x + 1) * 127.5 + 0.5);       // Math.round
    if (b == 0) b = 1;
    if (b == 10 || b == 13) b = 11;
    if (b == 34 || b == 92) b++;
    return (uint8_t)b;
}

// one source sample (mono, -1..1) in; out at 8000 per second (the average of the samples in each piece of time)
static inline void snd_put(snd_t *s, double x, uint32_t *k)
{
    s->sum += x;
    s->cnt++;
    (*k)++;
    while (*k >= s->pos && s->n < s->max)
    {
        s->last = s->cnt ? s->sum / s->cnt : s->last;
        s->b[s->n++] = to_byte(s->last);
        s->sum = 0;
        s->cnt = 0;
        s->pos = (s->n + 1) * s->src_rate / OUT_RATE;
    }
}

static bool snd_start(snd_t *s, double rate)
{
    s->src_rate = rate;
    s->pos = rate / OUT_RATE;
    s->max = MC_MAX_SECONDS * OUT_RATE;
    s->b = pmalloc(s->max);
    return s->b != NULL;
}

static bool snd_save(snd_t *s, const char *path, char *out, int outlen, char *err, int errlen)
{
    if (s->n == 0) { snprintf(err, errlen, "No sound found in this file"); return false; }
    out_name(path, "txt", out, outlen);
    FILE *o = fopen(out, "w");
    if (!o) { snprintf(err, errlen, "Can't write in " DIR_OUT); return false; }
    setvbuf(o, NULL, _IOFBF, 32768);
    fputc('"', o);
    // the letters 128..255 the way a browser saves them (UTF-8: 2 bytes)
    static uint8_t buf[4096];
    int k = 0;
    for (uint32_t i = 0; i < s->n; i++)
    {
        uint8_t c = s->b[i];
        if (c < 128) buf[k++] = c;
        else { buf[k++] = 0xC0 | (c >> 6); buf[k++] = 0x80 | (c & 63); }
        if (k > (int)sizeof(buf) - 4) { fwrite(buf, 1, k, o); k = 0; }
    }
    fwrite(buf, 1, k, o);
    fprintf(o, "\".charCodeAt(t %% %u)", (unsigned)s->n);
    bool ok = !ferror(o);
    fclose(o);
    if (!ok) { remove(out); snprintf(err, errlen, "The SD card is full?"); }
    return ok;
}

static bool mp3_convert(const char *path, volatile int *progress, char *out, int outlen, char *err, int errlen)
{
    FILE *f = fopen(path, "rb");
    if (!f) { snprintf(err, errlen, "Can't open the file"); return false; }
    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    fseek(f, 0, SEEK_SET);
    const int INB = 32768;
    uint8_t *in = pmalloc(INB);
    mp3dec_t *dec = pmalloc(sizeof(mp3dec_t));
    int16_t *pcm = pmalloc(MINIMP3_MAX_SAMPLES_PER_FRAME * sizeof(int16_t));
    snd_t s = {0};
    bool ok = false, started = false;
    if (!in || !dec || !pcm) { snprintf(err, errlen, "Not enough memory"); goto done; }
    mp3dec_init(dec);
    int have = 0;
    long done_bytes = 0;
    uint32_t k = 0;
    bool eof = false;
    int frames = 0;
    while (1)
    {
        if (!eof && have < INB / 2)
        {
            int r = fread(in + have, 1, INB - have, f);
            if (r <= 0) eof = true;
            have += r > 0 ? r : 0;
        }
        if (have == 0) break;
        mp3dec_frame_info_t fi;
        int ns = mp3dec_decode_frame(dec, in, have, pcm, &fi);
        int used = fi.frame_bytes;
        if (used <= 0) { if (eof) break; used = have > 1 ? have - 1 : have; }   // nothing found in it: skip
        memmove(in, in + used, have - used);
        have -= used;
        done_bytes += used;
        if (ns <= 0) continue;
        if (!started)
        {
            if (!snd_start(&s, fi.hz)) { snprintf(err, errlen, "Not enough memory"); goto done; }
            started = true;
        }
        for (int i = 0; i < ns; i++)
        {
            double x = fi.channels == 2 ? (pcm[i * 2] + pcm[i * 2 + 1]) * (0.5 / 32768.0) : pcm[i] / 32768.0;
            snd_put(&s, x, &k);
        }
        if (s.n >= s.max) break;
        if (++frames % 40 == 0)
        {
            if (progress && size > 0) *progress = (int)(done_bytes * 95 / size);
            vTaskDelay(1);
        }
    }
    if (!started) { snprintf(err, errlen, "No sound found in this MP3"); goto done; }
    ok = snd_save(&s, path, out, outlen, err, errlen);
done:
    fclose(f);
    heap_caps_free(in);
    heap_caps_free(dec);
    heap_caps_free(pcm);
    heap_caps_free(s.b);
    return ok;
}

static uint32_t le32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

static bool wav_convert(const char *path, volatile int *progress, char *out, int outlen, char *err, int errlen)
{
    FILE *f = fopen(path, "rb");
    if (!f) { snprintf(err, errlen, "Can't open the file"); return false; }
    uint8_t h[12];
    int fmt = 0, ch = 0, bits = 0;
    uint32_t rate = 0, data_len = 0;
    bool ok = false;
    snd_t s = {0};
    uint8_t *buf = NULL;
    if (fread(h, 1, 12, f) != 12 || memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4)) { snprintf(err, errlen, "Not a WAV file"); goto done; }
    while (1)
    {
        uint8_t c[8];
        if (fread(c, 1, 8, f) != 8) { snprintf(err, errlen, "No sound found in this WAV"); goto done; }
        uint32_t len = le32(c + 4);
        if (!memcmp(c, "fmt ", 4))
        {
            uint8_t b[40] = {0};
            int r = len < sizeof(b) ? len : sizeof(b);
            if (fread(b, 1, r, f) != (size_t)r) goto done;
            if (len > (uint32_t)r) fseek(f, len - r, SEEK_CUR);
            fmt = b[0] | b[1] << 8;
            ch = b[2] | b[3] << 8;
            rate = le32(b + 4);
            bits = b[14] | b[15] << 8;
            if (fmt == 0xFFFE && len >= 26) fmt = b[24] | b[25] << 8;   // (extensible: the real kind is inside)
        }
        else if (!memcmp(c, "data", 4)) { data_len = len; break; }
        else fseek(f, len + (len & 1), SEEK_CUR);
    }
    int bps = bits / 8;
    if (!(fmt == 1 && (bits == 8 || bits == 16 || bits == 24 || bits == 32)) && !(fmt == 3 && bits == 32))
    { snprintf(err, errlen, "This kind of WAV isn't supported"); goto done; }
    if (ch < 1 || rate < 1000) { snprintf(err, errlen, "This WAV looks broken"); goto done; }
    if (!snd_start(&s, rate)) { snprintf(err, errlen, "Not enough memory"); goto done; }
    const int FR = 4096;
    buf = pmalloc(FR * ch * bps);
    if (!buf) { snprintf(err, errlen, "Not enough memory"); goto done; }
    uint32_t k = 0, left = data_len / (ch * bps), total = left ? left : 1;
    while (left && s.n < s.max)
    {
        int want = left < (uint32_t)FR ? left : FR;
        int got = fread(buf, ch * bps, want, f);
        if (got <= 0) break;
        left -= got;
        for (int i = 0; i < got; i++)
        {
            double x = 0;
            for (int c = 0; c < ch; c++)
            {
                const uint8_t *p = buf + (i * ch + c) * bps;
                double v;
                if (fmt == 3) { float fl; memcpy(&fl, p, 4); v = fl; }
                else if (bits == 8) v = (p[0] - 128) / 128.0;
                else if (bits == 16) v = (int16_t)(p[0] | p[1] << 8) / 32768.0;
                else if (bits == 24) v = ((int32_t)((uint32_t)p[0] << 8 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 24) >> 8) / 8388608.0;
                else v = (int32_t)le32(p) / 2147483648.0;
                x += v;
            }
            snd_put(&s, x / ch, &k);
        }
        if (progress) *progress = (int)((uint64_t)(total - left) * 95 / total);
        vTaskDelay(1);
    }
    ok = snd_save(&s, path, out, outlen, err, errlen);
done:
    fclose(f);
    heap_caps_free(buf);
    heap_caps_free(s.b);
    return ok;
}

bool mc_convert(const char *path, volatile int *progress, char *out, int outlen, char *err, int errlen)
{
    const char *k = kind_of(path);
    out[0] = err[0] = 0;
    if (progress) *progress = 0;
    bool ok = false;
    if (!k) snprintf(err, errlen, "Only MIDI, MP3 and WAV files");
    else if (!strcmp(k, "mid")) ok = midi_convert(path, progress, out, outlen, err, errlen);
    else if (!strcmp(k, "mp3")) ok = mp3_convert(path, progress, out, outlen, err, errlen);
    else ok = wav_convert(path, progress, out, outlen, err, errlen);
    if (progress) *progress = 100;
    return ok;
}
