// MPU-6050 motion sensor: tilt, shake and quick pushes, 100 times per second in the background.
// Wiring v6: the sensor is on the S3 hub (SDA 42, SCL 3); the hub sends its raw numbers (hub.c).
#include "mpu.h"
#include "syscfg.h"
#include "board.h"
#include "hub.h"
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs.h"

static const char *TAG = "mpu";
static bool present, calibrated;
// active: a game uses the sensor now (mpu_on / mpu_off); only then the numbers are worked out
static volatile bool active;
static SemaphoreHandle_t lock;

// calibration: g = "up" when flat, ex = towards "right side down", ey = towards "near side down"
typedef struct { float g[3], ex[3], ey[3]; } cal_t;
static cal_t cal;
static float cap[3][3];                   // captured positions during the setup

static volatile float acc[3];             // smoothed accelerometer, in g
static volatile float tilt_x, tilt_y;
static volatile int shakes;               // counts up on every shake
static volatile float mot_x, mot_y;       // sum of the quick pushes since mpu_motion() was last read
static float gslow[3];                    // slow average = gravity
static int shakes_seen;

static float dot(const float *a, const float *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static float norm(float *v)
{
    float l = sqrtf(dot(v, v));
    if (l > 1e-6f) for (int i = 0; i < 3; i++) v[i] /= l;
    return l;
}

static void mpu_task(void *arg)
{
    float shake_level = 0;
    int64_t last_shake = 0;
    while (1)
    {
        int16_t ra[3], rg[3];
        if (!active || !hub_mpu(ra, rg)) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        float a[3], gy[3];
        for (int i = 0; i < 3; i++)
        {
            a[i] = ra[i] / 16384.0f;          // +-2 g range
            gy[i] = rg[i] / 65.5f;            // +-500 deg/s range
        }
        for (int i = 0; i < 3; i++) acc[i] = acc[i] * 0.75f + a[i] * 0.25f;   // smooth out the jitter
        // quick pushes = the reading minus the slow average (gravity), along the screen directions
        for (int i = 0; i < 3; i++) gslow[i] = gslow[i] * 0.96f + a[i] * 0.04f;
        if (calibrated)
        {
            float l[3] = {a[0] - gslow[0], a[1] - gslow[1], a[2] - gslow[2]};
            mot_x += dot(l, cal.ex);
            mot_y += dot(l, cal.ey);
        }
        // tilt relative to the calibration
        float u[3] = {acc[0], acc[1], acc[2]};
        norm(u);
        if (calibrated) { tilt_x = dot(u, cal.ex); tilt_y = dot(u, cal.ey); }
        // shake: strong pushes (far from 1 g) or fast spinning
        float mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        float spin = sqrtf(gy[0] * gy[0] + gy[1] * gy[1] + gy[2] * gy[2]);
        float hit = fabsf(mag - 1.0f) * 1.5f + (spin > 250 ? (spin - 250) / 300.0f : 0);
        shake_level = shake_level * 0.9f + hit;
        int64_t now = esp_timer_get_time() / 1000;
        if (shake_level > 3.0f && now - last_shake > 900) { shakes++; last_shake = now; shake_level = 0; }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void load_cal(void)
{
    nvs_handle_t h;
    size_t len = sizeof(cal);
    if (nvs_open("games", NVS_READONLY, &h) == ESP_OK)
    {
        calibrated = nvs_get_blob(h, "mpucal2", &cal, &len) == ESP_OK && len == sizeof(cal);
        nvs_close(h);
    }
    // 2026-12-02: the saved setup on this device had left / right the wrong way round (tilt right = went left).
    // Turn it around one time. (A new setup: Games > Spirit Level, hold the click.)
    if (calibrated && nvs_open("games", NVS_READWRITE, &h) == ESP_OK)
    {
        int32_t done = 0;
        nvs_get_i32(h, "mpufix1", &done);
        if (!done)
        {
            for (int i = 0; i < 3; i++) cal.ex[i] = -cal.ex[i];
            nvs_set_blob(h, "mpucal2", &cal, sizeof(cal));
            nvs_set_i32(h, "mpufix1", 1);
            nvs_commit(h);
            ESP_LOGI(TAG, "tilt setup: left / right turned around");
        }
        nvs_close(h);
    }
}

static void save_cal(void)
{
    nvs_handle_t h;
    if (nvs_open("games", NVS_READWRITE, &h) == ESP_OK)
    {
        nvs_set_blob(h, "mpucal2", &cal, sizeof(cal));   // "2": setups from the old (confusing) arrows are not used
        nvs_commit(h);
        nvs_close(h);
    }
}

// the first numbers: the smoothed values start there
static void start_values(void)
{
    int16_t ra[3], rg[3];
    if (hub_mpu(ra, rg)) for (int i = 0; i < 3; i++) gslow[i] = acc[i] = ra[i] / 16384.0f;
}

bool mpu_init(void)
{
    if (!sys_on(SYS_MPU)) return false;   // switched off in Settings
    if (present) return true;
    hub_start(1500);
    const hub_info_t *hi = hub_info();
    int16_t ra[3], rg[3];
    if (!(hi && hi->mpu_ok) && !hub_mpu(ra, rg))
    {
        ESP_LOGW(TAG, "No motion sensor on the hub (SDA 42 / SCL 3)");
        return false;
    }
    ESP_LOGI(TAG, "Motion sensor on the hub");
    present = true;
    load_cal();
    lock = xSemaphoreCreateMutex();
    xTaskCreatePinnedToCore(mpu_task, "mpu", 3072, NULL, 4, NULL, 1);
    return true;
}

void mpu_on(void)
{
    if (!present || active) return;
    start_values();
    active = true;
}

void mpu_off(void)
{
    active = false;
}

bool mpu_present(void) { return present; }
bool mpu_calibrated(void) { return calibrated; }
bool mpu_ready(void) { return present && calibrated; }

void mpu_tilt(float *x, float *y)
{
    *x = calibrated ? tilt_x : 0;
    *y = calibrated ? tilt_y : 0;
}

void mpu_motion(float *x, float *y)
{
    *x = mot_x; *y = mot_y;
    mot_x = mot_y = 0;
}

bool mpu_shaken(void)
{
    if (shakes == shakes_seen) return false;
    shakes_seen = shakes;
    return true;
}

bool mpu_cal_capture(int step)
{
    // average half a second of readings
    float s[3] = {0};
    for (int i = 0; i < 50; i++)
    {
        for (int k = 0; k < 3; k++) s[k] += acc[k];
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    norm(s);
    memcpy(cap[step], s, sizeof(s));
    if (step == 0) return true;
    // it must be tilted at least ~15 degrees away from flat
    return dot(cap[step], cap[0]) < 0.966f;
}

static void axis_from(float *out, const float *v, const float *g, const float *other)
{
    for (int i = 0; i < 3; i++) out[i] = v[i] - dot(v, g) * g[i];
    if (other)
    {
        float d = dot(out, other);
        for (int i = 0; i < 3; i++) out[i] -= d * other[i];
    }
    norm(out);
}

bool mpu_cal_finish(void)
{
    cal_t c;
    memcpy(c.g, cap[0], sizeof(c.g));
    axis_from(c.ex, cap[1], c.g, NULL);
    axis_from(c.ey, cap[2], c.g, c.ex);
    // "right" and "towards you" must be two really different directions
    float t[3];
    for (int i = 0; i < 3; i++) t[i] = cap[2][i] - dot(cap[2], c.g) * c.g[i];
    norm(t);
    if (fabsf(dot(t, c.ex)) > 0.7f) return false;
    cal = c;
    calibrated = true;
    save_cal();
    return true;
}

void mpu_flip(bool left_right, bool up_down)
{
    for (int i = 0; i < 3; i++)
    {
        if (left_right) cal.ex[i] = -cal.ex[i];
        if (up_down) cal.ey[i] = -cal.ey[i];
    }
    save_cal();
}

void mpu_set_flat(void)
{
    if (!calibrated) return;
    float s[3] = {0};
    for (int i = 0; i < 50; i++)
    {
        for (int k = 0; k < 3; k++) s[k] += acc[k];
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    norm(s);
    float ex[3], ey[3];
    memcpy(cal.g, s, sizeof(s));
    axis_from(ex, cal.ex, cal.g, NULL);
    axis_from(ey, cal.ey, cal.g, ex);
    memcpy(cal.ex, ex, sizeof(ex));
    memcpy(cal.ey, ey, sizeof(ey));
    save_cal();
}
