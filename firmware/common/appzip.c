// App zips: see appzip.h. The squeezing (deflate) is the one built into the chip (ROM miniz).
#include "appzip.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>
#include <sys/stat.h>
#include "esp_partition.h"
#include "esp_ota_ops.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "miniz.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "appzip";
#define DIR_APPS "/sd/apps"
#define CHUNK 16384

void appzip_path(const char *name, char *out, int size)
{
    char safe[48];
    int j = 0;
    for (const char *p = name; *p && j < (int)sizeof(safe) - 1; p++)
        safe[j++] = (*p == '/' || *p == '\\' || *p == ':' || *p == '*' || *p == '?' || *p == '"' || *p == '<' || *p == '>' || *p == '|') ? '_' : *p;
    safe[j] = 0;
    snprintf(out, size, DIR_APPS "/%s.zip", safe);
}

bool appzip_have(const char *name)
{
    char p[80];
    appzip_path(name, p, sizeof(p));
    struct stat st;
    return stat(p, &st) == 0 && st.st_size > 30;
}

// ---------------------------------------------------------------- writing
static void le16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static void le32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static uint16_t rd16(const uint8_t *p) { return p[0] | p[1] << 8; }
static uint32_t rd32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

typedef struct { char name[40]; uint32_t crc, csize, usize, offset; uint16_t method, time, date; } entry_t;

static void dos_time(uint16_t *t, uint16_t *d)
{
    time_t now = time(NULL);
    struct tm tm;
    localtime_r(&now, &tm);
    if (tm.tm_year < 100) { *t = 0; *d = (1 << 5) | 1 | (45 << 9); return; }   // (no clock yet: 1 Jan 2025)
    *t = tm.tm_hour << 11 | tm.tm_min << 5 | tm.tm_sec / 2;
    *d = (tm.tm_year - 80) << 9 | (tm.tm_mon + 1) << 5 | tm.tm_mday;
}

static bool local_header(FILE *f, entry_t *e)
{
    uint8_t h[30];
    memset(h, 0, sizeof(h));
    le32(h, 0x04034b50); le16(h + 4, 20); le16(h + 8, e->method); le16(h + 10, e->time); le16(h + 12, e->date);
    le32(h + 14, e->crc); le32(h + 18, e->csize); le32(h + 22, e->usize); le16(h + 26, strlen(e->name));
    return fwrite(h, 1, 30, f) == 30 && fwrite(e->name, 1, strlen(e->name), f) == strlen(e->name);
}

static bool add_stored(FILE *f, entry_t *e, const void *data, uint32_t len)
{
    e->method = 0;
    e->crc = esp_rom_crc32_le(0, data, len);
    e->csize = e->usize = len;
    e->offset = ftell(f);
    return local_header(f, e) && fwrite(data, 1, len, f) == len;
}

typedef struct { FILE *f; uint32_t n; bool bad; } out_t;
static mz_bool put_out(const void *buf, int len, void *user)
{
    out_t *o = user;
    if (fwrite(buf, 1, len, o->f) != (size_t)len) { o->bad = true; return MZ_FALSE; }
    o->n += len;
    return MZ_TRUE;
}

// the program from the flash, squeezed
static bool add_partition(FILE *f, entry_t *e, const esp_partition_t *p, appzip_progress_t cb)
{
    e->method = 8;
    e->offset = ftell(f);
    if (!local_header(f, e)) return false;        // (sizes filled in afterwards)
    tdefl_compressor *c = heap_caps_malloc(sizeof(tdefl_compressor), MALLOC_CAP_SPIRAM);
    uint8_t *buf = heap_caps_malloc(CHUNK, MALLOC_CAP_SPIRAM);
    out_t o = {.f = f};
    bool ok = c && buf && tdefl_init(c, put_out, &o, 128 | TDEFL_GREEDY_PARSING_FLAG) == TDEFL_STATUS_OKAY;   // raw deflate
    uint32_t crc = 0;
    for (uint32_t at = 0; ok && at < p->size; at += CHUNK)
    {
        uint32_t n = p->size - at < CHUNK ? p->size - at : CHUNK;
        if (esp_partition_read(p, at, buf, n) != ESP_OK) { ok = false; break; }
        crc = esp_rom_crc32_le(crc, buf, n);
        ok = tdefl_compress_buffer(c, buf, n, at + n >= p->size ? TDEFL_FINISH : TDEFL_NO_FLUSH) >= TDEFL_STATUS_OKAY && !o.bad;
        if (cb && (at / CHUNK) % 8 == 0) cb(10 + 60 * (uint64_t)at / p->size, "Packing...");
        if ((at / CHUNK) % 16 == 0) vTaskDelay(1);
    }
    free(c);
    free(buf);
    if (!ok) return false;
    e->crc = crc;
    e->csize = o.n;
    e->usize = p->size;
    long end = ftell(f);
    uint8_t s[12];
    le32(s, e->crc); le32(s + 4, e->csize); le32(s + 8, e->usize);
    ok = fseek(f, e->offset + 14, SEEK_SET) == 0 && fwrite(s, 1, 12, f) == 12 && fseek(f, end, SEEK_SET) == 0;
    return ok;
}

static bool central(FILE *f, entry_t *es, int n)
{
    uint32_t start = ftell(f), size = 0;
    for (int i = 0; i < n; i++)
    {
        entry_t *e = &es[i];
        uint8_t h[46];
        memset(h, 0, sizeof(h));
        le32(h, 0x02014b50); le16(h + 4, 20); le16(h + 6, 20); le16(h + 10, e->method); le16(h + 12, e->time); le16(h + 14, e->date);
        le32(h + 16, e->crc); le32(h + 20, e->csize); le32(h + 24, e->usize); le16(h + 28, strlen(e->name)); le32(h + 42, e->offset);
        if (fwrite(h, 1, 46, f) != 46 || fwrite(e->name, 1, strlen(e->name), f) != strlen(e->name)) return false;
        size += 46 + strlen(e->name);
    }
    uint8_t z[22];
    memset(z, 0, sizeof(z));
    le32(z, 0x06054b50); le16(z + 8, n); le16(z + 10, n); le32(z + 12, size); le32(z + 16, start);
    return fwrite(z, 1, 22, f) == 22;
}

// ---------------------------------------------------------------- reading
// look for one file in the zip (the zips we write: local headers one after the other)
static bool find_entry(FILE *f, const char *want, entry_t *out)
{
    fseek(f, 0, SEEK_SET);
    uint8_t h[30];
    while (fread(h, 1, 30, f) == 30 && rd32(h) == 0x04034b50)
    {
        entry_t e = {0};
        int nl = rd16(h + 26), xl = rd16(h + 28);
        e.method = rd16(h + 8); e.crc = rd32(h + 14); e.csize = rd32(h + 18); e.usize = rd32(h + 22);
        char nm[64] = {0};
        if (nl >= (int)sizeof(nm) || fread(nm, 1, nl, f) != (size_t)nl) return false;
        fseek(f, xl, SEEK_CUR);
        e.offset = ftell(f);              // (here: where the data starts)
        snprintf(e.name, sizeof(e.name), "%s", nm);
        if (!strcmp(nm, want)) { *out = e; return true; }
        fseek(f, e.csize, SEEK_CUR);
    }
    return false;
}

// unsqueeze one entry; each piece goes to sink(). false = broken (crc wrong ...)
typedef bool (*sink_t)(const uint8_t *d, uint32_t n, uint32_t at, void *user);
static bool inflate_entry(FILE *f, const entry_t *e, sink_t sink, void *user, appzip_progress_t cb, int p0, int p1)
{
    fseek(f, e->offset, SEEK_SET);
    uint8_t *in = heap_caps_malloc(CHUNK, MALLOC_CAP_SPIRAM);
    uint8_t *dict = heap_caps_malloc(TINFL_LZ_DICT_SIZE, MALLOC_CAP_SPIRAM);
    tinfl_decompressor *d = heap_caps_malloc(sizeof(tinfl_decompressor), MALLOC_CAP_SPIRAM);
    bool ok = in && dict && d;
    uint32_t crc = 0, out_total = 0, left = e->csize;
    if (ok && e->method == 0)
    {
        while (ok && left)
        {
            uint32_t n = left < CHUNK ? left : CHUNK;
            ok = fread(in, 1, n, f) == n && sink(in, n, out_total, user);
            crc = esp_rom_crc32_le(crc, in, n);
            out_total += n;
            left -= n;
        }
    }
    else if (ok)
    {
        tinfl_init(d);
        size_t in_have = 0, in_pos = 0, dict_pos = 0;
        tinfl_status st = TINFL_STATUS_NEEDS_MORE_INPUT;
        while (ok)
        {
            if (in_pos == in_have && left)
            {
                in_have = left < CHUNK ? left : CHUNK;
                if (fread(in, 1, in_have, f) != in_have) { ok = false; break; }
                left -= in_have;
                in_pos = 0;
            }
            size_t ni = in_have - in_pos, no = TINFL_LZ_DICT_SIZE - dict_pos;
            st = tinfl_decompress(d, in + in_pos, &ni, dict, dict + dict_pos, &no, left ? TINFL_FLAG_HAS_MORE_INPUT : 0);
            in_pos += ni;
            if (no)
            {
                ok = sink(dict + dict_pos, no, out_total, user);
                crc = esp_rom_crc32_le(crc, dict + dict_pos, no);
                out_total += no;
                dict_pos = (dict_pos + no) & (TINFL_LZ_DICT_SIZE - 1);
                if (cb && e->usize && (out_total & 0x3FFFF) < no) cb(p0 + (p1 - p0) * (uint64_t)out_total / e->usize, NULL);
            }
            if (st <= TINFL_STATUS_DONE) break;
            if (st == TINFL_STATUS_NEEDS_MORE_INPUT && !left && in_pos == in_have) { ok = false; break; }
        }
        if (st != TINFL_STATUS_DONE) ok = false;
    }
    free(in); free(dict); free(d);
    if (ok && (crc != e->crc || out_total != e->usize)) { ESP_LOGW(TAG, "%s: crc / size wrong", e->name); ok = false; }
    return ok;
}

static bool sink_none(const uint8_t *d, uint32_t n, uint32_t at, void *user) { return true; }
static bool sink_flash(const uint8_t *d, uint32_t n, uint32_t at, void *user)
{
    const esp_partition_t *p = user;
    if (at + n > p->size) return false;
    // pieces of all-0xFF stay erased (faster, and kinder to the flash)
    bool blank = true;
    for (uint32_t i = 0; i < n && blank; i++) blank = d[i] == 0xFF;
    return blank || esp_partition_write(p, at, d, n) == ESP_OK;
}

// ---------------------------------------------------------------- the two jobs
bool appzip_pack(const char *name, const char *about, const char *part_label, appzip_progress_t cb)
{
    mkdir(DIR_APPS, 0777);
    char path[80], tmp[84];
    appzip_path(name, path, sizeof(path));
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    const esp_partition_t *p = NULL;
    esp_app_desc_t desc;
    bool image = false;
    if (part_label)
    {
        p = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, part_label);
        image = p && esp_ota_get_partition_description(p, &desc) == ESP_OK;
    }
    if (cb) cb(2, "Packing...");
    FILE *f = fopen(tmp, "wb");
    if (!f) return false;
    setvbuf(f, NULL, _IOFBF, 16 * 1024);
    entry_t es[2];
    memset(es, 0, sizeof(es));
    uint16_t t, d;
    dos_time(&t, &d);
    char txt[400];
    time_t now = time(NULL);
    struct tm tm;
    localtime_r(&now, &tm);
    int len = snprintf(txt, sizeof(txt),
                       "name=%s\r\nabout=%s\r\nprogram=%s\r\nversion=%s\r\npacked=%04d-%02d-%02d %02d:%02d\r\n"
                       "\r\nThis app was removed in the App Store. Install it there again: it comes back from this zip.\r\n",
                       name, about ? about : "", image ? part_label : "(part of a bigger program)", image ? desc.version : "-",
                       tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min);
    int n = 0;
    snprintf(es[0].name, sizeof(es[0].name), "app.txt");
    es[0].time = t; es[0].date = d;
    bool ok = add_stored(f, &es[0], txt, len);
    n++;
    if (ok && image)
    {
        snprintf(es[1].name, sizeof(es[1].name), "%s.bin", part_label);
        es[1].time = t; es[1].date = d;
        ok = add_partition(f, &es[1], p, cb);
        n++;
    }
    ok = ok && central(f, es, n);
    if (fclose(f) != 0) ok = false;
    if (!ok) { remove(tmp); ESP_LOGW(TAG, "packing %s failed (card full?)", name); return false; }
    // read it back before anything is wiped
    if (image)
    {
        if (cb) cb(72, "Checking...");
        f = fopen(tmp, "rb");
        entry_t e;
        ok = f && find_entry(f, es[1].name, &e) && inflate_entry(f, &e, sink_none, NULL, cb, 72, 90);
        if (f) fclose(f);
        if (!ok) { remove(tmp); ESP_LOGW(TAG, "%s: the zip didn't read back right", name); return false; }
    }
    remove(path);                       // (an older zip of the same app)
    if (rename(tmp, path) != 0) { remove(tmp); return false; }
    if (image)
    {
        if (cb) cb(92, "Freeing the flash...");
        esp_partition_erase_range(p, 0, p->size);
    }
    if (cb) cb(100, "Done");
    ESP_LOGI(TAG, "%s -> %s (%s)", name, path, image ? "with its program" : "description");
    return true;
}

int appzip_unpack(const char *name, const char *part_label, appzip_progress_t cb)
{
    char path[80];
    appzip_path(name, path, sizeof(path));
    FILE *f = fopen(path, "rb");
    if (!f) return -1;
    setvbuf(f, NULL, _IOFBF, 16 * 1024);
    char want[48];
    snprintf(want, sizeof(want), "%s.bin", part_label ? part_label : "-");
    entry_t e;
    if (!part_label || !find_entry(f, want, &e)) { fclose(f); return 0; }
    const esp_partition_t *p = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, part_label);
    if (!p || e.usize > p->size) { fclose(f); return -1; }
    if (cb) cb(2, "Making room...");
    esp_partition_erase_range(p, 0, p->size);
    if (cb) cb(10, "Unpacking...");
    bool ok = inflate_entry(f, &e, sink_flash, (void *)p, cb, 10, 95);
    fclose(f);
    esp_app_desc_t desc;
    if (ok) ok = esp_ota_get_partition_description(p, &desc) == ESP_OK;
    if (cb) cb(100, ok ? "Installed" : "Failed");
    // the zip stays on the card (it is the user's file; it can be deleted in Files)
    return ok ? 1 : -1;
}
