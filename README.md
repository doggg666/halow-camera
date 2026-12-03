# HaLow Camera

Seeed XIAO ESP32-S3 Sense camera node with a Wio-WM6108 Wi-Fi HaLow module. Based on Seeed's [mm-iot-esp32](https://github.com/Seeed-Studio/mm-iot-esp32) `web_camera_serve` example, pinned to commit `b8b7452ddbe2cc9b7a4d94e22ae6f4653c596821`.

The OV3660 camera was confirmed on the test board by sensor PID `0x3660`. The page at `http://CAMERA-IP/` shows the live feed, received bitrate, peak bitrate, frame rate, and a selector for 320 × 240, 640 × 480, or 1024 × 768. The direct MJPEG endpoint is `http://CAMERA-IP:81/stream`; it also accepts `?size=qvga`, `?size=vga`, or `?size=xga`.

## Get the source

Run `sh setup.sh` from this repository. It clones Seeed's SDK at the pinned commit into `mm-iot-esp32/` and copies the files in `overlay/` over the matching upstream paths. The vendor SDK stays in its own Git checkout so its origin and local changes are visible.

## Configure and build

The Seeed SDK pins ESP-IDF 5.1.1. Use a complete ESP-IDF Git checkout with submodules and the matching ESP32-S3 compiler. Then:

```sh
cp mm-iot-esp32/examples/web_camera_serve/main/src/local_config.example.h \
   mm-iot-esp32/examples/web_camera_serve/main/src/local_config.h
# Edit local_config.h: set COUNTRY_CODE, HALOW_SSID and HALOW_PASSPHRASE.
# Set CAMERA_PROBE_ONLY to 0 for HaLow streaming, or leave it at 1 to identify the sensor.
export MMIOT_ROOT="$PWD/mm-iot-esp32"
cd mm-iot-esp32/examples/web_camera_serve
idf.py set-target esp32s3
idf.py build
idf.py -p PORT flash monitor
```

`local_config.h` is ignored by Git. It contains private network credentials. Streaming firmware binaries also contain those credentials, so keep them private. Use the regulatory country code appropriate to the module and deployment location; the tested unit used `US`.

The project does not yet implement automatic discovery or playback on the CrowPanel. Its current camera stream can be opened from a browser on a network that can reach the HaLow station.

## Stream tuning

The page offers a frame-rate limit, JPEG quality, and optional link adaptation.
Higher JPEG setting values produce smaller images. Adaptation adjusts compression
when frame sends consistently exceed the frame interval and slowly restores the
selected quality when sends are fast. The diagnostics show signal strength, last
frame size and send time, current JPEG setting, and cumulative radio packet totals.
Send time includes TCP and receiver effects. Compare results at the intended
camera location with representative lighting and motion.

Direct stream requests accept `fps=1..30`, `quality=10..40`, and
`adaptive=0` or `adaptive=1`, in addition to `size=qvga`, `size=vga`, or `size=xga`.
For example, use `http://CAMERA-IP:81/stream?size=qvga&fps=10&quality=15&adaptive=1`.
The default is 10 fps, quality 15, and adaptation disabled.

The page also includes a **Start audio** control for live microphone audio from
the XIAO ESP32-S3 Sense expansion board. Audio uses the onboard PDM microphone
on GPIO 41/42 and streams as 16 kHz, 16-bit mono PCM alongside the camera feed.
Browsers require a user click before playing audio. The microphone stream uses
port 82 and supports one listener at a time alongside video on port 81.

The portal prompts for a password before showing camera controls or starting
video/audio streams. Sign in with the initial password `halow123`; the first
login then requires registering a new password before opening the dashboard.
Later password changes are available in the portal's **Portal password**
section. The password is saved in NVS and survives reboots and firmware
updates. The portal currently uses HTTP, so use it only on a trusted network.

To compare radio power use and performance, optionally define
`HALOW_POWER_SAVE` as 0 or 1 in `local_config.h` and rebuild. When omitted,
the SDK default applies. Access-point channel width and antenna placement can be
compared separately using the displayed diagnostics.

OV5640 sensors with a compatible autofocus lens use continuous autofocus when detected. The page shows the detected sensor and autofocus initialization status. OV3660 continues to operate without autofocus. Camera module pinout and lens actuator power must match the board.
