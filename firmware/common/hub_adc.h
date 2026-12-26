// The joystick sits on the S3 hub now. The programs' joystick code reads it like before, with the ESP's ADC
// functions; after this header those calls give the hub's numbers instead (and never touch a P4 pin).
#pragma once
#include "esp_adc/adc_oneshot.h"
#include "hub.h"

static inline esp_err_t hub_adc_new_unit(adc_oneshot_unit_handle_t *h) { *h = (adc_oneshot_unit_handle_t)1; return ESP_OK; }
static inline esp_err_t hub_adc_read(adc_channel_t ch, int *v) { *v = hub_joy_raw(ch == ADC_CHANNEL_5 ? 1 : 0); return ESP_OK; }

#define adc_oneshot_new_unit(cfg, h)            hub_adc_new_unit(h)
static inline esp_err_t hub_adc_config(void) { return ESP_OK; }
#define adc_oneshot_config_channel(h, ch, cfg)  ((void)(h), (void)(ch), (void)(cfg), hub_adc_config())
#define adc_oneshot_read(h, ch, v)              hub_adc_read((ch), (v))
