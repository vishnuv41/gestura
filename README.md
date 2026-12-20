# Gestura — Offline Assistive Communication Band (C-DAC ARIES v3)

An offline, wearable assistive communication wristband built on the **C-DAC ARIES v3** (`THEJAS32` RISC-V `RV32IM` @ 100 MHz, 256 KB SRAM, no FPU). It translates personalised wrist/arm gestures into spoken phrases, multilingual OLED text/bitmaps (English, Tamil, Hindi), and haptic feedback—without cloud connectivity, smartphones, or cameras.

---

## Key Features

- **Zero-FPU Fixed-Point Gesture Recognition**:
  - 6-axis IMU (`MPU6500`) sampled at `100 Hz` over `I2C0`.
  - Hysteresis energy segmentation (`25`–`250` samples) with stationary baseline calibration.
  - Linear resampling & per-channel normalization to `64 x 6` `int16_t` frames (`768 B` per template).
  - Sakoe-Chiba banded Dynamic Time Warping (`r = 12`) using a rolling 2-row `uint32_t` DP buffer (`520 B` working SRAM, `~5.1 ms` execution on RV32IM).
  - Dual-gate unknown-gesture rejection: Leave-One-Out (LOO) per-class threshold (`d_best <= thr_c`) and `1.2x` second-best margin check (`d_second >= 1.2 * d_best`).
- **43-Identity Vocabulary & Dual Modes**:
  - **Direct-Phrase Mode** (`IDs 13–42`): 30 single-gesture phrases.
  - **Category-Phrase Mode** (`IDs 0–11`): 6 category gestures + 6 phrase-position gestures (`6 x 6 = 36` phrases).
  - **Emergency Alarm** (`ID 12` or 3-second `B1` hold): dedicated alarm audio + haptic alert (`B3` 1-second hold to stop).
- **Power-Loss-Safe External Flash Storage**:
  - Up to `5` templates per identity (`215` templates max) stored on `W25Q64` (8 MB SPI NOR flash) using dual-slot records with `CRC-32` verification.
  - On-device OLED Storage Dashboard showing trained classes, template count, and flash usage.
- **Robust I2C & Peripheral Architecture**:
  - Non-blocking `I2C0` register-level timeout and bus recovery (`i2c_safe.h`) to prevent lockups during motion.
  - Automatic `DFPlayer Mini` audio playback with a 20-second `B2` replay window and `B3` back navigation.

---

## Hardware Architecture & Pinout

All peripherals are powered from the **ARIES v3** on-board `3.3V` and `5V` rails (no external power bank).

| Subsystem | Interface / Pins | Configuration / Notes | Power |
| :--- | :--- | :--- | :--- |
| **MPU6500 6-Axis IMU** | `I2C0`: `SDA = J10_10`, `SCL = J10_12` | `0x68` (`WHO_AM_I = 0x70`), `100 Hz`, `100 kHz` I2C | `3.3V`, `GND` |
| **SSD1306 128x64 OLED** | `I2C0`: `SDA = J10_10`, `SCL = J10_12` | `0x3C` (shared `I2C0` bus) | `3.3V`, `GND` |
| **W25Q64 8 MB SPI Flash** | `SPI1`: `J7` (MISO/MOSI/CLK), `CS = GPIO10` | JEDEC `EF 40 17`, dual-slot CRC-32 | `3.3V`, `GND` |
| **DFPlayer Mini + Speaker** | `UART1`: `TX1 -> 1k -> RX`, `TX -> RX1`, `BUSY = GPIO5` | `9600` baud, `8-ohm` speaker on `SPK1/SPK2` | `5V` (ARIES v3) + `470 uF` cap |
| **Tactile Buttons (B1–B3)** | `B1 = GPIO0`, `B2 = GPIO1`, `B3 = GPIO2` | Internal `INPUT_PULLUP` to `GND` | `3.3V` logic |
| **Coin Vibration Motor** | `GPIO13 -> 1k -> 2N2222 NPN` (`10k` pull-down) | `1N4148` flyback diode across motor | `3.3V` motor+ |

---

## Repository Structure

```text
AssistiveBand/
├── AssistiveBand.ino         # Main state machine, UI, audio, and teach/recognize loop
├── board_config.h            # ARIES v3 pin mappings and hardware constants
├── gesture_engine.h          # Segmentation, 64x6 resampling, normalization, banded DTW
├── i2c_safe.h                # Timeout-safe I2C0 driver and MPU6500 burst acquisition
├── phrases.h                 # Category and phrase tables
├── phrase_bitmaps.h          # Pre-rendered Tamil & Hindi 128x64 OLED bitmaps
├── template_storage.h        # W25Q64 SPI flash driver with dual-slot CRC-32 storage
└── tools_gen_bitmaps.py.txt  # Helper script reference for generating OLED phrase bitmaps
```

---

## Build & Upload

1. Install **Arduino IDE 2.3.x** and the **VEGA ARIES Boards** package (`v1.1.3`).
2. Select **Board**: `ARIES v3` and the corresponding USB COM port (e.g., `COM12`).
3. Open `AssistiveBand/AssistiveBand.ino` and click **Upload**.
4. Open **Serial Monitor** at `115200` baud for startup diagnostics (`i` for I2C/status, `s` for flash storage, `d` for DTW self-test).

---

## Verified On-Chip Benchmarks (`COM12`)

- **Compiled Footprint (`riscv64-vega-elf-size`)**: `158,564 B` total (`~140,600 B` text+rodata including `55 KB` Tamil/Hindi bitmaps, `1,104 B` data, `16,860 B` bss) — `~103.5 KB` free out of `256 KB` SRAM.
- **Synthetic DTW Self-Test (`d` command)**: `dSelf = 0`, `dWarp = 1` (`50` vs `40` samples @ `0.7x` amplitude), `dDiff = 3070`, execution time = `5,108 us` (`5.1 ms`).
- **Live Recognition & Rejection Trials**:
  - **Trial 1 (Class 11 / P6)**: `197` samples -> `best = 11`, `d = 411`, `second = 1196`, `thr = 1602` -> **Accepted (`[SPEAK] P6`)**
  - **Trial 2 (Class 13 / P8)**: `162` samples -> `best = 13`, `d = 991`, `second = 2092`, `thr = 2756` -> **Accepted (`[SPEAK] P8`)**
  - **Trial 3 (Unknown Movement)**: `66` samples -> `best = 11`, `d = 2050 > thr = 1602` -> **Rejected (`[REJECT] abs thr`)**
