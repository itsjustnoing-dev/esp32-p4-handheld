# ESP32 All-in-One handheld (wiring v6)

Two boards work together:

- **Waveshare ESP32-P4-NANO** = the brain. It runs every app, plays the sound (ES8311 + speaker), records with its
  microphone, keeps everything on its SD card and goes online through its ESP32-C6.
- **GOOUUU ESP32-S3-CAM** = the "hub". It owns the ILI9341 screen, the touch, the joystick, the MPU-6050 motion
  sensor and the camera. The P4 sends it the screen picture over 2 wires (UART, up to 5 Mbaud: only what changed,
  packed); the hub sends back the joystick, touch and motion numbers 100 times a second.

Wiring: [PINNING.txt](PINNING.txt) (the v6 sheet, plus 2 fixes found in the schematics).

## What's new in this version

- **The joystick is a mouse.** In menus and Studio apps an arrow follows the stick (drawn by the hub, so it never
  lags); the click taps. In games the stick is a normal joystick again.
- **inputs folder**: put songs, pictures and videos into `inputs` on the SD card. The device sorts them at the next
  start; videos become **H.264 MP4** or **MJPEG** (it asks which). Nothing is deleted.
- **App Store uninstall = a zip**: a removed app is packed into `apps/<name>.zip` on the SD card (DOOM with its whole
  program, which then leaves the flash). Install brings it back from the zip.
- **Camera videos are H.264 .mp4** (P4 hardware encoder) with AAC sound.
- New apps: **Echo Pads**, **Steady Hand** (Games), **Air Draw**, **Sensor Lab** (Studio).
- More flash room for Games, Home and DOOM (`firmware/partitions.csv`).

## Folders

| Folder | What |
|---|---|
| `firmware/home` | **Home** (factory slot): home screen, App Store, Settings, tests, lock, inputs sorting |
| `firmware/games` | **Games + Studio**, the Camera and its H.264 recorder (`recorder.c`) |
| `firmware/station` | **Station**: Weather, Radio, World Clock, Money, AI chat, Timers, Files, Browser, Terminal, Calendar |
| `firmware/player` | **Media Player**: music, videos, pictures; converts the videos from `inputs` (`inbox_conv.c`) |
| `firmware/doom` | **DOOM** (retro-go prboom-go + a bridge to this board) |
| `firmware/hub` | the **S3 hub** firmware (screen, touch, joystick cursor, motion sensor, camera) |
| `firmware/common` | shared code: `hub.c` (P4 side of the link), `lcd.c`, `q16.h` (screen packing), `mp4w.c` (MP4 writer), `appzip.c`, `inbox.c`, look (`gfx.c`, `theme.c`), settings |
| `brain` | **AI Brain** on the PC (YOLO eyes + chat), see [brain/README.md](brain/README.md) |
| `pc` | PC tools: video converter, `Send to SD.bat`, Waveshare's original demo |
| `sd-card` | what goes on a fresh SD card (folders + examples) |

## Build and flash

ESP-IDF 5.5.6 lives in `esp-idf-p4` (both chips).

```powershell
.\make.ps1 build                      # everything (or: build home|games|station|player|doom|hub)
.\make.ps1 flash COM25                # everything on the P4 (its USB-C port)
.\make.ps1 flash COM25 games          # one program
.\make.ps1 flash COMxx hub            # the S3 hub (its port marked "USB")
.\make.ps1 restore COM25              # Waveshare's original demo back on the P4
```

Flash the hub once, then the P4. Without the hub the P4 still runs, but has no screen.
Everything is for Windows: `make.ps1` (PowerShell) and `make.bat` (double-click or cmd: `make flash COM25`).

The hub has its own tests (Colors, Touch, Stick, Tilt, Camera, Turn): buttons on its screen while the P4
is silent, or type `colors` / `touch` / `stick` / `tilt` / `camera` / `turn` into its USB port.

The old version (one P4 with the screen wired to it, the S3 as camera only) is in `C:\backup\esp-allinone`.
