#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

// ============================================================================
//  ARIES v3 BOARD CONFIGURATION & CONSTANTS
// ============================================================================
#define ENABLE_MOTOR     1
#define ENABLE_AUDIO     1

#define PIN_BTN1         0     // NEXT / ARM / + (Hold 3s = Emergency)
#define PIN_BTN2         1     // SELECT / TEACH / REPLAY (Hold 2s = Settings)
#define PIN_BTN3         2     // BACK / CANCEL (Hold 1s = Stop Alarm)
#define PIN_MOTOR        13    // 2N2222 low-side driver (1k base, 10k pull-down, flyback diode)
#define PIN_BUSY         5     // DFPlayer BUSY (LOW = playing)
#define PIN_MARK         4     // Latency marker for logic analyser
#define PIN_FLASH_CS     10    // W25Q64 chip select (SPI1)

#define I2C_CLOCK        100000UL
#define OLED_ADDR        0x3C
#define MPU_ADDR         0x68
#define SCREEN_W         128
#define SCREEN_H         64

// ---- behaviour tuning -----------------------------------------------------
#define DEFAULT_VOLUME   18
#define MAX_VOLUME       30
#define ALARM_VOLUME     20
#define VOICE_FEMALE     0
#define DEBOUNCE_MS      30
#define HOLD_EMERGENCY   3000
#define HOLD_MENU        2000
#define HOLD_ALARM_STOP  1000
#define LANG_AUTO_MS     5000
#define PHRASE_TIMEOUT   5000
#define SPOKEN_ARMED_MS  20000
#define ARMED_IDLE_MS    30000

// ---- gesture segmentation (100 Hz) ----------------------------------------
#define PREROLL          10    // 100 ms pre-motion buffer
#define START_SAMPLES    3     // 30 ms sustained motion starts capture
#define END_STILL        12    // 120 ms stillness ends capture
#define TRAIL_KEEP       3
#define MIN_ACTIVE       15    // >= 150 ms active motion
#define MAX_ACTIVE       200   // <= 2.0 s active motion
#define CAP_MAX          (PREROLL + MAX_ACTIVE + END_STILL + 8)
#define CALIB_SAMPLES    40    // 0.4 s stillness check
#define CALIB_MAX_NOISE  600
#define MIN_START_THR    350
#define MIN_STOP_THR     180

// ---- 43-identity database -------------------------------------------------
//  0..5   : 6 Category gestures
//  6..41  : 36 Shared Phrase gestures (phrase id = 1..36 -> class = 5 + id)
//  42     : 1 Dedicated Emergency gesture
#define NUM_CATS         6
#define NUM_PHRASES      36
#define PHRASE_CLS_BASE  6
#define CLS_EMERGENCY    42
#define NUM_CLASSES      43

#endif
