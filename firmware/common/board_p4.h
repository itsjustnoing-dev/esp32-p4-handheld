// Pin map of the Waveshare ESP32-P4-NANO, wiring v6 (2026-12-26). Wiring list: PINNING.txt
//
// The screen, the touch, the joystick, the motion sensor and the camera are on the ESP32-S3-CAM "hub" now. The P4
// talks to it over 2 wires (hub.c / hub_proto.h). On the P4 itself: the 4x4 keypad, the SD card, sound, WiFi.
//
// Pins with a second job on the board itself:
//   7 + 8    the sound chip's I2C           9..13 + 53 sound        54 WiFi chip reset       45 SD power
//   37 + 38  the board's USB chip (CH343): its TX drives GPIO38 all the time -> the hub link uses 32 / 33
//   6        the WiFi chip's GPIO2 (keypad column 1 shares it: that worked on the old wiring too)
#pragma once
#include "driver/gpio.h"

// sound: the ES8311 chip + amplifier on the board
#define PIN_I2S_MCLK    GPIO_NUM_13
#define PIN_I2S_BCLK    GPIO_NUM_12
#define PIN_I2S_LRCK    GPIO_NUM_10
#define PIN_I2S_DOUT    GPIO_NUM_9
#define PIN_I2S_DIN     GPIO_NUM_11         // the microphone
#define PIN_AMP_ON      GPIO_NUM_53

// I2C: only the sound chip now
#define PIN_I2C_SDA     GPIO_NUM_7
#define PIN_I2C_SCL     GPIO_NUM_8

// 4x4 keypad: rows 1..4 = GPIO 2 3 4 5, columns 1..4 = GPIO 6 20 21 22 (pad.c)
#define PAD_ROWS        {GPIO_NUM_2, GPIO_NUM_3, GPIO_NUM_4, GPIO_NUM_5}
#define PAD_COLS        {GPIO_NUM_6, GPIO_NUM_20, GPIO_NUM_21, GPIO_NUM_22}

// the link to the S3 hub (hub.c)
#define PIN_HUB_RX      GPIO_NUM_32         // <- S3 GPIO43
#define PIN_HUB_TX      GPIO_NUM_33         // -> S3 GPIO44

// The buttons and the joystick are not P4 pins any more: these numbers are "virtual pins" that pad_level() knows.
#define PIN_BTN_A       ((gpio_num_t)200)   // keypad "A": OK / play
#define PIN_BTN_B       ((gpio_num_t)201)   // keypad "B": back
#define PIN_BTN_STOP    ((gpio_num_t)202)   // keypad "C"
#define PIN_BTN_SELECT  ((gpio_num_t)203)   // keypad "D"
#define PIN_BTN_START   ((gpio_num_t)204)   // keypad "#": menu
#define PIN_JOY_SW      ((gpio_num_t)205)   // the joystick's click (on the hub)

// The joystick is on the hub. The programs still read it like an ADC (adc_oneshot_read on JOY_ADC_X / Y): hub_adc.h
// turns those calls into the hub's numbers, so the old joystick code works unchanged.
#define JOY_ADC_X       ADC_CHANNEL_4
#define JOY_ADC_Y       ADC_CHANNEL_5
#include "hub_adc.h"

// optional: a DHT11 temperature sensor (not in wiring v6). Nothing on the pin = the Weather app simply shows no room temperature
#define PIN_DHT         GPIO_NUM_47

#define SCREEN_W 320
#define SCREEN_H 240
#define SD_MOUNT  "/sd"
#define SONGS_DIR "/sd/music"
