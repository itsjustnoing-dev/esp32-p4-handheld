// The link between the two boards (wiring v6):
//
//   ESP32-P4-NANO  "brain"   apps, sound, SD card, WiFi, keypad
//   ESP32-S3-CAM   "hub"     screen + touch, joystick (the mouse cursor), motion sensor, camera
//
//   S3 GPIO43 (TX) ---------------> P4 GPIO32 (RX)    (wiring v6 said P4 GPIO38: that pin belongs to the P4's USB chip)
//   S3 GPIO44 (RX) <--------------- P4 GPIO33 (TX)    (wiring v6 said P4 GPIO37: same reason)
//   GND ----------------------------- GND
// Both boards also listen on the v6 pins (P4 38, S3 46), so the old wiring still works where it can.
//
// One serial line each way, 8N1. It starts at 2 Mbaud and the P4 then asks for more (up to 5 Mbaud) when the
// wires are good enough. Every message is a frame:
//
//   0xA5 0x5A  type  seq  len(2, little end)  data[len]  crc32(4)       crc32 = esp_rom_crc32_le(0, type..data)
//
// A frame with a bad checksum is thrown away; screen pieces that got lost are sent again (NAK or no ACK in time).
// This file is shared by both boards, so they always agree on the format.
#pragma once
#include <stdint.h>

#define HUB_SYNC0      0xA5
#define HUB_SYNC1      0x5A
#define HUB_HDR        6            // sync0 sync1 type seq len16
#define HUB_TAIL       4            // crc32
#define HUB_MAX_DATA   (24 * 1024)  // biggest data in one frame
#define HUB_VERSION    1
#define HUB_BAUD_START 2000000

// ---------------------------------------------------------------- message types
enum {
    // P4 -> S3
    HUB_HELLO = 1,        // data = hub_hello_t                  -> answer HUB_INFO
    HUB_BAUD,             // data = uint32 new baud: both switch after the ACK, then the P4 tests the line
    HUB_RECT,             // data = hub_rect_t + picture data    -> HUB_ACK / HUB_NAK (seq)
    HUB_SHOW,             // data = hub_show_t: rotation, backlight, cursor mode... (sent whenever one changes)
    HUB_CAM,              // data = hub_cam_t: camera request    -> HUB_CAMDATA frames
    HUB_PING,             // data = anything                    -> HUB_PONG with the same data (line test)
    HUB_TEXT,             // data = text: the S3 shows it on its own (the P4 is busy starting, or an error)
    HUB_RESTART,          // the S3 restarts itself (e.g. after a firmware update)
    // S3 -> P4
    HUB_INFO = 0x40,      // data = hub_info_t
    HUB_INPUT,            // data = hub_input_t, 100 times a second (and right away when something changes)
    HUB_ACK,              // data = uint8 seq of the RECT that is on the screen now
    HUB_NAK,              // data = uint8 seq of a RECT that got lost
    HUB_CAMDATA,          // data = hub_camdata_t + up to HUB_MAX_DATA - 16 bytes of a JPEG
    HUB_PONG,
    HUB_LOG,              // data = text: something the S3 wants in the P4's log
};

// ---------------------------------------------------------------- screen
// Pictures are 16-bit colors exactly like the P4's framebuffer: RGB565, high byte first.
enum {
    HUB_ENC_RAW = 0,      // w*h*2 bytes
    HUB_ENC_Q16,          // lossless, see q16.h
    HUB_ENC_JPEG,         // a JPEG of exactly w x h (photos, videos, camera, DOOM)
    HUB_ENC_FILL,         // 2 bytes: one color for the whole rectangle
};

typedef struct __attribute__((packed)) {
    uint16_t x, y, w, h;
    uint8_t enc;          // HUB_ENC_...
    uint8_t flags;        // bit 0: last piece of this screen update
} hub_rect_t;

enum { HUB_PTR_OFF = 0, HUB_PTR_CURSOR, HUB_PTR_HIDDEN };   // cursor mode
typedef struct __attribute__((packed)) {
    uint8_t rotation;     // 0 wide (320x240), 1 tall, 2 tall the other way, 3 wide upside down
    uint8_t backlight;    // 0..100
    uint8_t pointer;      // HUB_PTR_...: OFF = the joystick is a joystick (games), CURSOR = a mouse cursor
    uint8_t cursor_speed; // 1..10
    uint8_t cursor_style; // 0 arrow, 1 dot, 2 hand
    uint8_t joy_flip;     // bit 0 = swap left/right, bit 1 = swap up/down, bit 2 = swap x and y
    uint8_t touch_on;     // 0 = don't read the touch chip
    uint8_t rsv;          // the exact MADCTL byte of the screen chip (0 = from the rotation)
    int16_t cursor_x, cursor_y;   // -1 = leave where it is; otherwise move the cursor there
} hub_show_t;

typedef struct __attribute__((packed)) {
    uint8_t version;
    uint8_t rsv[3];
    uint32_t max_baud;    // the P4 would like this much
} hub_hello_t;

typedef struct __attribute__((packed)) {
    char name[16];        // "S3 hub"
    uint8_t version;      // HUB_VERSION
    uint8_t lcd_ok, touch_ok, mpu_ok, cam_ok, joy_ok, rx_pin, rsv;
    char cam_name[12];    // "OV2640", "OV3660"
    uint32_t uptime_s;
    uint32_t frames_bad;  // frames with a bad checksum since the start
    uint32_t build;       // date of the hub firmware, YYYYMMDD
} hub_info_t;

// what the S3 measures. Sent about 100x a second.
typedef struct __attribute__((packed)) {
    uint32_t n;           // counts up
    uint16_t joy_x, joy_y;   // joystick, raw 0..4095 (the P4 finds the middle itself)
    uint8_t joy_sw;       // 1 = the joystick is pushed in
    uint8_t touch;        // 1 = a finger on the screen (touch_rx / touch_ry = raw 0..4095, steady)
    uint16_t touch_rx, touch_ry;
    int16_t cur_x, cur_y; // the cursor, in screen pixels of the current rotation
    uint8_t cur_vis;      // 1 = the cursor is on the screen
    uint8_t cur_btn;      // 1 = the cursor's button (the joystick click) is down
    uint8_t mpu_ok;
    uint8_t rsv;
    int16_t acc[3];       // MPU-6050 raw: +-2 g = +-16384
    int16_t gyro[3];      // raw: +-500 deg/s = +-32768
    int16_t temp;         // MPU-6050 temperature raw
} hub_input_t;

// ---------------------------------------------------------------- camera
enum {
    HUB_CAM_STOP = 0,     // stop streaming
    HUB_CAM_FRAME,        // one live picture (320x240)
    HUB_CAM_STREAM,       // keep sending live pictures (value = size: 0 = 320x240, 1 = 640x480, 2 = 800x600)
    HUB_CAM_PHOTO,        // one big photo (value = size: 0 = 1600x1200, 1 = 320x240, 2 = 800x600, 3 = 2048x1536)
    HUB_CAM_SET,          // what = LKC_... setting (see link_proto.h), value
    HUB_CAM_FLASH,        // value 0/1: the white LED (if the board has one on GPIO48... it's the LCD DC now: ignored)
};
typedef struct __attribute__((packed)) {
    uint8_t op;           // HUB_CAM_...
    uint8_t what;
    uint8_t quality;      // JPEG quality 6 (best) .. 40, 0 = keep
    uint8_t rsv;
    int32_t value;
} hub_cam_t;

typedef struct __attribute__((packed)) {
    uint32_t number;      // which picture
    uint32_t total;       // bytes of the whole JPEG
    uint32_t offset;      // where this piece goes
    uint16_t w, h;
} hub_camdata_t;
