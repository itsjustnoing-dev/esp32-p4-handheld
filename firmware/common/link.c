// The old "camera board link" functions (link.h), now on top of the hub link (hub.c, wiring v6).
// The apps keep calling link_cam_frame(), link_photo() ... as before. The SD card is the P4's own.
#include "link.h"
#include "hub.h"
#include "p4.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <strings.h>
#include <dirent.h>
#include <sys/stat.h>
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "link";

bool link_start(int wait_ms) { return hub_start(wait_ms); }
void link_stop(void) {}
bool link_alive(void) { return hub_ok(); }
bool link_mount_sd(const char *mount_point) { return p4_sd_mount(mount_point); }
bool link_sd(const char *mount_point, int wait_ms)
{
    (void)wait_ms;
    bool ok = p4_sd_mount(mount_point);   // the SD slot on the P4 board itself
    hub_start(0);                          // (and the hub: screen, camera)
    return ok;
}

bool link_ping(lk_info_t *out)
{
    const hub_info_t *i = hub_info();
    bool ok = hub_ok() && i;
    if (out)
    {
        memset(out, 0, sizeof(*out));
        snprintf(out->name, sizeof(out->name), "%s", i ? i->name : "-");
        out->version = i ? i->version : 0;
        out->cam_ok = i ? i->cam_ok : 0;
        snprintf(out->cam_name, sizeof(out->cam_name), "%s", i ? i->cam_name : "-");
        out->uptime_s = i ? i->uptime_s : 0;
        out->sd_ok = p4_sd_ok();
        uint32_t t = 0, f = 0;
        if (out->sd_ok) p4_sd_info(&t, &f);
        out->sd_total_mb = t;
        out->sd_free_mb = f;
    }
    return ok;
}

// ------------------------------------------------------------------ camera
// While an app shows the live picture, the hub streams it (320x240). It stops by itself 1.5 s after nobody asks.
static volatile int64_t cam_used;
static volatile bool streaming;
static esp_timer_handle_t idle_timer;
bool rec_running(void) __attribute__((weak));   // games/main/recorder.c

static void idle_check(void *arg)
{
    if (streaming && esp_timer_get_time() - cam_used > 1500000 && !(rec_running && rec_running()))
    {
        hub_cam_stream(-1);
        streaming = false;
    }
}

bool link_cam_live(void)
{
    if (!hub_ok() || !hub_cam_ok()) return false;
    cam_used = esp_timer_get_time();
    if (!streaming)
    {
        if (!idle_timer)
        {
            esp_timer_create_args_t a = {.callback = idle_check, .name = "camidle"};
            esp_timer_create(&a, &idle_timer);
            esp_timer_start_periodic(idle_timer, 500000);
        }
        streaming = hub_cam_stream(0);
    }
    return streaming;
}

int link_cam_frame(uint8_t *jpg, int max, uint32_t *number, lk_frame_t *info_out)
{
    if (!link_cam_live()) return -1;
    uint32_t n = number ? *number : 0;
    uint16_t w = 0, h = 0;
    int got = hub_cam_next(jpg, max, &w, &h, &n, 250);
    if (got <= 0) return 0;
    if (number) *number = n;
    if (info_out)
    {
        memset(info_out, 0, sizeof(*info_out));
        info_out->number = n;
        info_out->size = got;
        info_out->w = w;
        info_out->h = h;
        info_out->fps10 = 250;
    }
    return got;
}

bool link_cam_set(int what, int value)
{
    if (what == LKC_FLASH) return true;   // (no light: the hub's GPIO48 is the screen's DC wire now)
    return hub_cam_set(what, value);
}

// the next free number in a folder: IMG_0007.jpg -> 8
int link_next_number(const char *dir, const char *prefix)
{
    int top = 0, pl = strlen(prefix);
    DIR *d = opendir(dir);
    if (!d) return 1;
    struct dirent *e;
    while ((e = readdir(d)))
        if (strncasecmp(e->d_name, prefix, pl) == 0 && atoi(e->d_name + pl) > top) top = atoi(e->d_name + pl);
    closedir(d);
    return top + 1;
}

// size -1 = big (1600x1200)
bool link_photo_size(int size, char *path_out, int path_size)
{
    uint8_t *jpg = NULL;
    uint16_t w = 0, h = 0;
    int n = hub_cam_photo(size < 0 ? LKP_HD : size, &jpg, &w, &h, 8000);
    if (n <= 0 || !jpg) return false;
    char path[64];
    mkdir("/sd/pictures", 0777);
    mkdir("/sd/pictures/camera", 0777);
    snprintf(path, sizeof(path), "/sd/pictures/camera/IMG_%04d.jpg", link_next_number("/sd/pictures/camera", "IMG_"));
    bool ok = false;
    FILE *f = fopen(path, "wb");
    if (f)
    {
        ok = fwrite(jpg, 1, n, f) == (size_t)n;
        if (fclose(f) != 0) ok = false;
    }
    free(jpg);
    if (ok && path_out) snprintf(path_out, path_size, "%s", path);
    ESP_LOGI(TAG, "photo %dx%d, %d bytes -> %s", w, h, n, ok ? path : "failed");
    return ok;
}
bool link_photo(char *path_out, int path_size) { return link_photo_size(-1, path_out, path_size); }

// The face / hand AI of the old camera board is gone (the S3 is busy with the screen now).
// AI Vision uses the AI Brain on the PC instead.
bool link_ai_set(int mode) { (void)mode; return false; }
bool link_ai_result(lk_ai_t *out) { memset(out, 0, sizeof(*out)); return false; }

// Videos: games/main/recorder.c (H.264 MP4). Other programs don't record.
__attribute__((weak)) bool link_rec_start(int mode, int interval_ms, char *path_out, int path_size) { return false; }
__attribute__((weak)) bool link_rec_stop(lk_rec_t *out) { if (out) memset(out, 0, sizeof(*out)); return false; }
__attribute__((weak)) bool link_rec_status(lk_rec_t *out) { if (out) memset(out, 0, sizeof(*out)); return true; }

// The low level calls of the old camera board link don't exist any more: "no answer"
int link_call(uint8_t cmd, int32_t arg, const void *data, int len, void *out, int out_max,
              int *out_len, int32_t *out_arg, int timeout_ms)
{
    (void)cmd; (void)arg; (void)data; (void)len; (void)out; (void)out_max; (void)timeout_ms;
    if (out_len) *out_len = 0;
    if (out_arg) *out_arg = 0;
    return -1;
}
bool link_set_hz(int hz) { (void)hz; return true; }
int link_get_hz(void) { return (int)hub_baud(); }
