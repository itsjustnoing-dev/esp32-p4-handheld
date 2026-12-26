// The "inputs" folder: see inbox.h.
#include "inbox.h"
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <dirent.h>
#include <sys/stat.h>
#include "nvs.h"
#include "esp_log.h"

static const char *TAG = "inbox";

static bool ext_in(const char *name, const char *list)
{
    const char *dot = strrchr(name, '.');
    if (!dot || !dot[1] || strlen(dot) > 6) return false;
    char e[10];
    snprintf(e, sizeof(e), " %s ", dot + 1);
    for (char *p = e; *p; p++) if (*p >= 'A' && *p <= 'Z') *p += 32;
    return strstr(list, e) != NULL;
}

int inbox_kind(const char *name)
{
    if (name[0] == '.') return INBOX_OTHER;           // (hidden files of computers)
    if (ext_in(name, " mp3 wav mid midi flac m4a ogg aac opus ")) return INBOX_MUSIC;
    if (ext_in(name, " png jpg jpeg bmp gif webp ")) return INBOX_PICTURE;
    if (ext_in(name, " mp4 m4v mov ")) return INBOX_VIDEO;
    if (ext_in(name, " mjpeg mjpg ")) return INBOX_MJPEG;
    return INBOX_OTHER;
}

static bool is_file(const char *dir, const char *name)
{
    char p[300];
    snprintf(p, sizeof(p), "%s/%s", dir, name);
    struct stat st;
    return stat(p, &st) == 0 && S_ISREG(st.st_mode);
}

void inbox_count(inbox_count_t *c)
{
    memset(c, 0, sizeof(*c));
    mkdir(INBOX_DIR, 0777);
    DIR *d = opendir(INBOX_DIR);
    if (!d) return;
    struct dirent *e;
    while ((e = readdir(d)))
    {
        if (!is_file(INBOX_DIR, e->d_name)) continue;
        switch (inbox_kind(e->d_name))
        {
        case INBOX_MUSIC: c->music++; break;
        case INBOX_PICTURE: c->pictures++; break;
        case INBOX_VIDEO: case INBOX_MJPEG: c->videos++; break;
        default: c->other++;
        }
    }
    closedir(d);
}

bool inbox_move(const char *dir, const char *name, const char *to_dir, char *out, int out_size)
{
    char from[300], to[300];
    snprintf(from, sizeof(from), "%s/%s", dir, name);
    mkdir(to_dir, 0777);
    snprintf(to, sizeof(to), "%s/%s", to_dir, name);
    struct stat st;
    const char *dot = strrchr(name, '.');
    int base = dot ? (int)(dot - name) : (int)strlen(name);
    for (int k = 2; stat(to, &st) == 0 && k < 1000; k++)      // the name is taken: "song (2).mp3"
        snprintf(to, sizeof(to), "%s/%.*s (%d)%s", to_dir, base, name, k, dot ? dot : "");
    if (rename(from, to) != 0) { ESP_LOGW(TAG, "can't move %s", from); return false; }
    if (out) snprintf(out, out_size, "%s", to);
    ESP_LOGI(TAG, "%s -> %s", from, to);
    return true;
}

int inbox_sort_easy(void)
{
    DIR *d = opendir(INBOX_DIR);
    if (!d) return 0;
    // first the names (moving while reading the folder confuses FAT)
    static char names[64][256];
    int n = 0;
    struct dirent *e;
    while ((e = readdir(d)) && n < 64)
    {
        int k = inbox_kind(e->d_name);
        if ((k == INBOX_MUSIC || k == INBOX_PICTURE || k == INBOX_MJPEG) && is_file(INBOX_DIR, e->d_name))
            snprintf(names[n++], sizeof(names[0]), "%s", e->d_name);
    }
    closedir(d);
    int moved = 0;
    for (int i = 0; i < n; i++)
    {
        int k = inbox_kind(names[i]);
        const char *to = k == INBOX_MUSIC ? "/sd/music" : k == INBOX_PICTURE ? "/sd/pictures" : "/sd/videos";
        moved += inbox_move(INBOX_DIR, names[i], to, NULL, 0);
    }
    return moved;
}

int inbox_format(void)
{
    nvs_handle_t h;
    int32_t v = INBOX_H264;
    if (nvs_open("bootmenu", NVS_READONLY, &h) == ESP_OK) { nvs_get_i32(h, "vidfmt", &v); nvs_close(h); }
    return v == INBOX_MJPEG_FMT ? INBOX_MJPEG_FMT : INBOX_H264;
}

void inbox_set_format(int f)
{
    nvs_handle_t h;
    if (nvs_open("bootmenu", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "vidfmt", f);
    nvs_commit(h);
    nvs_close(h);
}
