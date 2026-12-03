# esp32_eyes

Two animated robot eyes on two 128x64 I2C OLEDs (SSD1306/SH1106), driven by an ESP32-DevKitC V4.
Each screen shows one eye with its own emotion. An MPU-6050 IMU makes the eyes react to how the
robot moves.

## Hardware

| Part | ESP32 pins | I2C address |
|---|---|---|
| Screen 1 (left eye) | SDA 21, SCL 22 | 0x3C |
| Screen 2 (right eye) | SDA 18, SCL 19 | 0x3C |
| MPU-6050 IMU | SDA **22**, SCL **21** (shares the wires with screen 1, roles swapped) | 0x68 |
| Motor PWM | 17, 4, 33, 2 - held LOW by this firmware, never used | - |

Both screens have the same address, so they are driven from one I2C controller that switches
between the two pin pairs every frame. The IMU and screen 1 share GPIO21/22 with SDA and SCL the
other way round; the firmware does an I2C bus recovery (9 clocks + STOP) on every pin switch so
neither device gets stuck on the other's traffic. Wiring the IMU SDA->21, SCL->22 also works
(it is found automatically).

The ESP32 is flashed through an FTDI FT232R adapter (`/dev/ttyUSB0`, RTS wired to EN).

## IMU reactions

Axes measured on the robot: forward = -X, right = +Y, up = +Z.

| Movement | Eyes |
|---|---|
| Speeding up forward | eager |
| Speeding up backward | worried |
| Pushed right / left | both eyes look that way |
| Sharp stop or bump | surprised |
| Shaken (3 bumps within 1.6 s) or lifted | dizzy (spirals) |
| Otherwise | automatic moods |

Tilting also counts: nose up reads as forward (eager), nose down as backward (worried).
Trigger levels are at the top of `oled_eyes/eyes.cpp` (`ACC_G`, `BUMP_G`, `LIFT_G`, `SHAKE_N`).

## Serial commands (115200 baud)

| Key | Action |
|---|---|
| `0`-`9` | both eyes: 0 neutral, 1 happy, 2 sad, 3 angry, 4 surprised, 5 sleepy, 6 suspicious, 7 love, 8 heart eyes, 9 X eyes |
| `e` / `w` / `z` | eager / worried / dizzy |
| `l<n>` / `r<n>` | set only the left / right eye |
| `a` | toggle automatic moods |
| `m` | toggle live IMU readout |
| `s` | swap which screen is left |
| `f` / `i` | rotate 180 deg / invert colours |
| `d` | re-detect screens |

Opening the serial port resets the board (RTS is wired to EN).

## Build and flash

Built with arduino-cli and the `esp32-bluepad32:esp32:esp32` core:

```bash
arduino-cli compile --fqbn esp32-bluepad32:esp32:esp32 --output-dir build oled_eyes
python3 -m esptool --chip esp32 --port /dev/ttyUSB0 --baud 115200 --no-stub write-flash 0x10000 build/oled_eyes.ino.bin
```

Or flash the prebuilt `oled_eyes_2026-12-04.bin` (latest version) at `0x10000`.
The serial link is noisy: use `--baud 115200 --no-stub`; faster uploads fail.

## Versions

Each version is a commit and a tag (`v1`...`v5`).

- **v5** - Sideways pushes only move the gaze: for 0.5 s after one, weak forward/backward readings
  are ignored, so a side push no longer also shows eager/worried. Logs `pushed left/right`.
- **v4** - Forward direction measured from tilt tests: forward = -X (was +X).
- **v3** - IMU actually works: I2C bus recovery on every pin switch, IMU set up before any screen
  traffic, motor PWM pins held LOW from boot and removed from the screen-2 pin search.
- **v2** - MPU-6050 IMU support: eager / worried / look sideways / surprised / dizzy reactions,
  `m` live readout. (IMU was never detected on the robot in this version.)
- **v1** - Two independent eyes with 10 emotions (incl. beating heart eyes and X eyes), auto mode,
  winks, serial control.
