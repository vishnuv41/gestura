// ============================================================================
//  ARIES v3  -  OFFLINE ASSISTIVE COMMUNICATION BAND  (v2: 43-Identity)
//
//  Modes        : 1) Direct Phrase Mode (1 gesture -> 1 of 36 phrases)
//                 2) Category Mode      (Category gesture -> Phrase gesture)
//  Shared DB    : 43 identities (0..5 categories, 6..41 phrases, 42 emergency)
//  Recognition  : Fixed-point 64x6 Sakoe-Chiba DTW + LOO threshold + margin
//  Storage      : W25Q64 dual-slot CRC32 at 0x030000 (streamed to save SRAM)
// ============================================================================
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "board_config.h"
#include "i2c_safe.h"
#include "gesture_engine.h"
#include "template_storage.h"
#include "phrases.h"

#define HAVE_BITMAPS 0
#if defined(__has_include)
  #if __has_include("phrase_bitmaps.h")
    #include "phrase_bitmaps.h"
    #undef  HAVE_BITMAPS
    #define HAVE_BITMAPS 1
  #endif
#endif

TwoWire Wire(0);          // I2C0 : SDA = J10_10, SCL = J10_12
SPIClass SPI(1);          // SPI1 : J7 (MISO 2, MOSI 3, SCLK 4), CS = GPIO10

// ============================================================================
//  STATE IDS
// ============================================================================
#define ST_LANG         0
#define ST_READY        1
#define ST_ARM_MODE     2
#define ST_CALIB        3
#define ST_ARMED_DIRECT 4
#define ST_ARMED_CAT    5
#define ST_ARMED_PHR    6
#define ST_SPOKEN       7
#define ST_SHOW         8
#define ST_VOLUME       9
#define ST_SETTINGS     10
#define ST_AUDIO_TEST   11
#define ST_STORAGE      12
#define ST_ERASE        13
#define ST_TEACH_MODE   14
#define ST_TEACH_CAT    15
#define ST_TEACH_PHR    16
#define ST_TEACH_CLS    17
#define ST_TEACH_WAIT   18
#define ST_TEACH_REV    19
#define ST_ALARM        20

#define SEG_IDLE 0
#define SEG_CAP  1
#define GS_OK    0
#define GS_SHORT 1
#define GS_LONG  2

// ============================================================================
//  GLOBALS
// ============================================================================
Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1, I2C_CLOCK, I2C_CLOCK);

bool displayOk = false, imuOk = false, flashOk = false;
volatile uint8_t dfLastError = 0;

uint8_t  state = ST_LANG;
uint32_t stateT = 0;
bool     needRedraw = true;
uint32_t lastDraw = 0;

// persisted settings
uint8_t setLang = 0;                 // 0 EN, 1 TA, 2 HI
uint8_t setVol  = DEFAULT_VOLUME;
uint8_t langSel = 0;

// UI indices
uint8_t armModeIdx   = 0;            // 0 = Direct Phrase, 1 = Category Mode
uint8_t settingsIdx  = 0;
uint8_t teachModeIdx = 0;            // 0 = Direct Phrase, 1 = Category, 2 = Emergency
uint8_t audioTestIdx = 0;            // 0 = Speaker Test, 1 = Alarm Test
uint8_t teachCatIdx  = 0;            // 0..5
uint8_t teachPhrIdx  = 0;            // 0..35
uint8_t teachClass   = 0;            // 0..42
uint8_t teachCount   = 0;
bool    teachFromCat = false;        // true if picking phrase inside a category

// transient message overlay
char     msg1[22], msg2[22];
uint32_t msgUntil = 0;
bool     msgShown = false;

// recognition context
int8_t   curCat     = -1;            // 0..5
uint8_t  curPhrase  = 0;             // 1..36
uint8_t  lastPhrase = 0;
uint8_t  spokenFrom = ST_ARMED_DIRECT;

uint32_t lastBest = 0, lastSecond = 0;
uint32_t tSeg = 0, tNorm = 0, tDtw = 0, tCmd = 0, tBusy = 0;
bool     latPending = false;
uint32_t latStartMs = 0;

void setState(uint8_t s);
void showMsg(const char *a, const char *b, uint16_t ms);

// ============================================================================
//  BUTTONS
// ============================================================================
static const uint8_t BTN_PIN[3] = {PIN_BTN1, PIN_BTN2, PIN_BTN3};
static bool     bRaw[3], bStable[3], bConsumed[3];
static uint32_t bChg[3], bPressT[3];
static bool     evPress[3], evRel[3];

void buttonsUpdate() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < 3; i++) {
    evPress[i] = false; evRel[i] = false;
    bool raw = (digitalRead(BTN_PIN[i]) == LOW);
    if (raw != bRaw[i]) { bRaw[i] = raw; bChg[i] = now; }
    if ((now - bChg[i]) >= DEBOUNCE_MS && raw != bStable[i]) {
      bStable[i] = raw;
      if (raw) { evPress[i] = true; bPressT[i] = now; bConsumed[i] = false; }
      else if (!bConsumed[i]) evRel[i] = true;
    }
  }
}
uint32_t btnHeld(uint8_t i) {
  return (bStable[i] && !bConsumed[i]) ? (millis() - bPressT[i]) : 0;
}
void btnConsume(uint8_t i) { bConsumed[i] = true; }

// ============================================================================
//  HAPTICS (non-blocking)
// ============================================================================
#define HP_CAT     0
#define HP_PHRASE  1
#define HP_REJECT  2
#define HP_GO      3
#define HP_SAVED   4
#define HP_EMERG   5
#define HP_CANCEL  6

static const uint16_t HP[7][6] = {
  {1,  90},
  {3,  90,  90,  90},
  {5,  80,  80,  80,  80,  80},
  {1, 250},
  {3, 150, 100, 150},
  {5, 600, 150, 600, 150, 600},
  {1,  60}
};
static bool     hpActive = false;
static uint8_t  hpPat = 0, hpStep = 0;
static uint32_t hpT = 0;
uint32_t imuBlankUntil = 0;

void hapticStart(uint8_t p) {
  hpPat = p; hpStep = 0; hpT = millis();
  uint32_t total = 0;
  for (uint8_t i = 0; i < HP[p][0]; i++) total += HP[p][1 + i];
  imuBlankUntil = millis() + total + 200;
#if ENABLE_MOTOR
  hpActive = true;
  digitalWrite(PIN_MOTOR, HIGH);
#else
  hpActive = false;
  digitalWrite(PIN_MOTOR, LOW);
#endif
}

void hapticService() {
#if ENABLE_MOTOR
  if (!hpActive) return;
  if (millis() - hpT >= HP[hpPat][1 + hpStep]) {
    hpStep++; hpT = millis();
    if (hpStep >= HP[hpPat][0]) { digitalWrite(PIN_MOTOR, LOW); hpActive = false; }
    else digitalWrite(PIN_MOTOR, (hpStep % 2 == 0) ? HIGH : LOW);
  }
#endif
}

// ============================================================================
//  DFPLAYER AUDIO (non-blocking command queue)
// ============================================================================
#define DF_GAP_MS 30
static uint8_t  qCmd[8]; static uint16_t qPar[8];
static uint8_t  qHead = 0, qTail = 0;
static uint32_t dfLastSend = 0;
static bool     lastBusyLow = false;
static bool     alarmActive = false;
static uint32_t alarmT = 0;

void dfFrameSend(uint8_t cmd, uint16_t param) {
#if ENABLE_AUDIO
  uint8_t f[10];
  f[0] = 0x7E; f[1] = 0xFF; f[2] = 0x06; f[3] = cmd; f[4] = 0x00;
  f[5] = param >> 8; f[6] = param & 0xFF;
  uint16_t sum = 0;
  for (int i = 1; i <= 6; i++) sum += f[i];
  uint16_t chk = (uint16_t)(0 - sum);
  f[7] = chk >> 8; f[8] = chk & 0xFF; f[9] = 0xEF;
  for (int i = 0; i < 10; i++) Serial1.write(f[i]);
  dfLastSend = millis();
#else
  (void)cmd; (void)param;
  dfLastSend = millis();
#endif
}

void dfPump() {
  if (qHead == qTail) return;
  if (millis() - dfLastSend < DF_GAP_MS) return;
  dfFrameSend(qCmd[qTail], qPar[qTail]);
  qTail = (qTail + 1) & 7;
}

void dfEnqueue(uint8_t cmd, uint16_t param) {
  uint8_t nh = (qHead + 1) & 7;
  if (nh == qTail) return;
  qCmd[qHead] = cmd; qPar[qHead] = param; qHead = nh;
  dfPump();
}

void audioVolume(uint8_t v) { if (v > MAX_VOLUME) v = MAX_VOLUME; dfEnqueue(0x06, v); }
void audioPlay(uint8_t folder, uint8_t file) { dfEnqueue(0x0F, ((uint16_t)folder << 8) | file); }
void audioPlayPhrase(uint8_t id) { audioPlay(setLang + 1, id); }
void audioStop() { dfEnqueue(0x16, 0); }
void audioBeep() { audioPlay(4, 2); }

void dfReadReplies() {
  static uint8_t buf[10];
  static uint8_t n = 0;
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    if (n == 0 && b != 0x7E) continue;
    buf[n++] = b;
    if (n == 10) {
      n = 0;
      if (buf[9] != 0xEF) continue;
      uint16_t p = ((uint16_t)buf[5] << 8) | buf[6];
      if (buf[3] == 0x40) {
        dfLastError = (uint8_t)p;
        Serial.print("[DF] error "); Serial.println(p);
      } else if (buf[3] == 0x3F) {
        Serial.println("[DF] init ok");
      }
    }
  }
}

void alarmStart() {
  if (alarmActive) return;
  alarmActive = true; alarmT = millis();
  dfEnqueue(0x06, ALARM_VOLUME);
  audioPlay(4, 1);
  hapticStart(HP_EMERG);
  Serial.println("ALARM ON");
  setState(ST_ALARM);
}

void alarmStop() {
  alarmActive = false;
  audioStop();
  audioVolume(setVol);
  digitalWrite(PIN_MOTOR, LOW); hpActive = false;
  Serial.println("ALARM OFF");
  setState(ST_READY);
}

void audioService() {
  dfPump();
  dfReadReplies();
  bool busyLow = (digitalRead(PIN_BUSY) == LOW);
  if (busyLow && !lastBusyLow) {
    tBusy = micros();
    digitalWrite(PIN_MARK, LOW);
    if (latPending) {
      latPending = false;
      Serial.print("LAT us seg>norm "); Serial.print(tNorm - tSeg);
      Serial.print(" dtw "); Serial.print(tDtw - tNorm);
      Serial.print(" cmd "); Serial.print(tCmd - tDtw);
      Serial.print(" seg>audio(BUSY) "); Serial.println(tBusy - tSeg);
    }
  }
  lastBusyLow = busyLow;
  if (latPending && millis() - latStartMs > 1500) {
    latPending = false; digitalWrite(PIN_MARK, LOW);
  }
  if (alarmActive) {
    uint32_t now = millis();
    if ((now - alarmT > 1500 && !busyLow) || now - alarmT > 8600) {
      audioPlay(4, 1);
      alarmT = now;
      hapticStart(HP_EMERG);
    }
  }
}

// ============================================================================
//  SETTINGS PERSISTENCE (dual-slot CRC32 in sectors 1 & 2)
// ============================================================================
bool settingsReadAt(uint32_t a, uint32_t *seq) {
  uint8_t b[16];
  flashRead(a, b, 16);
  if (get32(b) != SET_MAGIC) return false;
  if (crc32_update(0, b, 12) != get32(b + 12)) return false;
  *seq = get32(b + 4);
  return true;
}

void settingsLoad() {
  uint32_t sa = 0, sb = 0;
  bool va = settingsReadAt(SET_ADDR_A, &sa);
  bool vb = settingsReadAt(SET_ADDR_B, &sb);
  uint32_t use = 0; bool any = false;
  if (va && (!vb || sa >= sb)) { use = SET_ADDR_A; any = true; }
  else if (vb) { use = SET_ADDR_B; any = true; }
  if (!any) return;
  uint8_t b[16]; flashRead(use, b, 16);
  setLang = b[8]; setVol = b[9];
  if (setLang > 2) setLang = 0;
  if (setVol > MAX_VOLUME) setVol = DEFAULT_VOLUME;
}

void settingsSave() {
  if (!flashOk) return;
  uint32_t sa = 0, sb = 0;
  bool va = settingsReadAt(SET_ADDR_A, &sa), vb = settingsReadAt(SET_ADDR_B, &sb);
  uint32_t target, seq;
  if (!va) { target = SET_ADDR_A; seq = (vb ? sb : 0) + 1; }
  else if (!vb) { target = SET_ADDR_B; seq = sa + 1; }
  else if (sa <= sb) { target = SET_ADDR_A; seq = sb + 1; }
  else { target = SET_ADDR_B; seq = sa + 1; }
  uint8_t b[16];
  memset(b, 0, sizeof(b));
  put32(b, SET_MAGIC); put32(b + 4, seq);
  b[8] = setLang; b[9] = setVol; b[10] = 0; b[11] = 0;
  put32(b + 12, crc32_update(0, b, 12));
  if (flashEraseSector(target)) flashProgram(target, b, 16);
}

// ============================================================================
//  IMU (MPU6500 / MPU6050 direct 100 Hz register read via timeout-safe I2C)
// ============================================================================
#define REG_SMPLRT   0x19
#define REG_CONFIG   0x1A
#define REG_GYROCFG  0x1B
#define REG_ACCCFG   0x1C
#define REG_ACCCFG2  0x1D
#define REG_FIFO_EN  0x23
#define REG_USERCTRL 0x6A
#define REG_PWR1     0x6B
#define REG_WHOAMI   0x75

static uint8_t imuWhoAmI = 0;

bool imuInit() {
  i2cRecover();
  if (!i2cSafePing(MPU_ADDR)) { Serial.println("[IMU] ping 0x68 failed"); return false; }
  if (!i2cSafeReadBytes(MPU_ADDR, REG_WHOAMI, &imuWhoAmI, 1)) { Serial.println("[IMU] WHO_AM_I read failed"); return false; }
  Serial.print("[IMU] WHO_AM_I=0x"); Serial.println(imuWhoAmI, HEX);
  if (imuWhoAmI != 0x70 && imuWhoAmI != 0x68 && imuWhoAmI != 0x71) {
    Serial.println("[IMU] Invalid WHO_AM_I");
    return false;
  }

  if (i2cSafeWriteReg(MPU_ADDR, REG_PWR1, 0x80) != 0) return false;
  delay(100);
  if (i2cSafeWriteReg(MPU_ADDR, REG_PWR1, 0x01) != 0) return false;
  delay(50);

  bool ok = true;
  ok &= (i2cSafeWriteReg(MPU_ADDR, REG_CONFIG, 0x03) == 0);
  ok &= (i2cSafeWriteReg(MPU_ADDR, REG_SMPLRT, 9) == 0);       // 100 Hz
  ok &= (i2cSafeWriteReg(MPU_ADDR, REG_GYROCFG, 0x08) == 0);   // +-500 deg/s
  ok &= (i2cSafeWriteReg(MPU_ADDR, REG_ACCCFG, 0x08) == 0);    // +-4 g
  if (imuWhoAmI == 0x70 || imuWhoAmI == 0x71) {
    ok &= (i2cSafeWriteReg(MPU_ADDR, REG_ACCCFG2, 0x03) == 0); // MPU6500 accel DLPF
  }
  ok &= (i2cSafeWriteReg(MPU_ADDR, REG_FIFO_EN, 0x00) == 0);
  ok &= (i2cSafeWriteReg(MPU_ADDR, REG_USERCTRL, 0x00) == 0);
  if (!ok) { Serial.println("[IMU] config write failed"); return false; }

  uint8_t raw[14];
  if (!i2cSafeReadBytes(MPU_ADDR, 0x3B, raw, 14)) { Serial.println("[IMU] sample read failed"); return false; }
  Serial.println("[IMU] Initial 14-byte sample read OK");
  return true;
}

// ============================================================================
//  SEGMENTATION & CALIBRATION
// ============================================================================
static int16_t  preBuf[PREROLL][6];
static uint8_t  preHead = 0, preCount = 0, preUsed = 0;
static int16_t  capBuf[CAP_MAX][6];
static uint16_t capLen = 0, lastActive = 0, stillRun = 0, startRun = 0;
static uint8_t  segState = SEG_IDLE;
static int32_t  energy = 0;
static int16_t  prevAcc[3];
static bool     prevValid = false;
static int32_t  gBias[3] = {0, 0, 0};
static int32_t  thrStart = MIN_START_THR, thrStop = MIN_STOP_THR;

volatile bool gestureReady = false;
uint8_t  gestureStatus = GS_OK;
uint16_t segLen = 0;

static uint16_t calibN = 0;
static uint8_t  calibFails = 0;
static uint8_t  calibNext = ST_ARMED_DIRECT;
static uint32_t imuErr = 0;

static inline int32_t absI(int32_t v) { return v < 0 ? -v : v; }

void segReset() {
  segState = SEG_IDLE; preHead = 0; preCount = 0; capLen = 0;
  energy = 0; prevValid = false; startRun = 0; stillRun = 0;
}

int32_t motionMetric(const int16_t *s) {
  int32_t m = 0;
  if (prevValid) m += absI(s[0] - prevAcc[0]) + absI(s[1] - prevAcc[1]) + absI(s[2] - prevAcc[2]);
  m += (absI(s[3] - gBias[0]) + absI(s[4] - gBias[1]) + absI(s[5] - gBias[2])) >> 2;
  prevAcc[0] = s[0]; prevAcc[1] = s[1]; prevAcc[2] = s[2]; prevValid = true;
  return m;
}

void segFinish() {
  tSeg = micros();
  digitalWrite(PIN_MARK, HIGH);
  uint16_t total = lastActive + 1 + TRAIL_KEEP;
  if (total > capLen) total = capLen;
  segLen = total;
  uint16_t active = (lastActive + 1 > preUsed) ? (lastActive + 1 - preUsed) : 0;
  if (active < MIN_ACTIVE) gestureStatus = GS_SHORT;
  else if (active > MAX_ACTIVE) gestureStatus = GS_LONG;
  else gestureStatus = GS_OK;
  segState = SEG_IDLE;
  gestureReady = true;
}

void segPush(const int16_t *s) {
  int32_t m = motionMetric(s);
  energy += (m - energy) / 2;
  if (segState == SEG_IDLE) {
    memcpy(preBuf[preHead], s, 12);
    preHead = (preHead + 1) % PREROLL;
    if (preCount < PREROLL) preCount++;
    if (energy > thrStart) startRun++; else startRun = 0;
    if (startRun >= START_SAMPLES) {
      uint8_t idx = (preCount < PREROLL) ? 0 : preHead;
      for (uint8_t i = 0; i < preCount; i++) {
        memcpy(capBuf[i], preBuf[(idx + i) % PREROLL], 12);
      }
      capLen = preCount; preUsed = preCount;
      lastActive = capLen - 1; stillRun = 0; segState = SEG_CAP;
      if (state == ST_TEACH_WAIT) Serial.println("[TEACH] Motion detected -> Segmentation started");
    }
  } else {
    if (capLen >= CAP_MAX) {
      lastActive = capLen - 1; gestureStatus = GS_LONG;
      tSeg = micros(); segLen = capLen; segState = SEG_IDLE; gestureReady = true;
      return;
    }
    memcpy(capBuf[capLen], s, 12); capLen++;
    if (energy > thrStop) { lastActive = capLen - 1; stillRun = 0; }
    else stillRun++;
    if (stillRun >= END_STILL) segFinish();
  }
}

void calibFinish() {
  int32_t sum[3] = {0, 0, 0};
  for (uint16_t i = 0; i < CALIB_SAMPLES; i++)
    for (uint8_t k = 0; k < 3; k++) sum[k] += capBuf[i][3 + k];
  for (uint8_t k = 0; k < 3; k++) gBias[k] = sum[k] / CALIB_SAMPLES;

  int32_t noise = 0;
  for (uint16_t i = 1; i < CALIB_SAMPLES; i++) {
    noise += absI(capBuf[i][0] - capBuf[i - 1][0]) + absI(capBuf[i][1] - capBuf[i - 1][1]) +
             absI(capBuf[i][2] - capBuf[i - 1][2]);
    noise += (absI(capBuf[i][3] - gBias[0]) + absI(capBuf[i][4] - gBias[1]) +
              absI(capBuf[i][5] - gBias[2])) >> 2;
  }
  noise /= (CALIB_SAMPLES - 1);
  Serial.print("CALIB noise "); Serial.println(noise);

  if (noise > CALIB_MAX_NOISE) {
    calibN = 0;
    if (++calibFails >= 5) {
      showMsg("TOO MUCH MOTION", "rest arm, try again", 2000);
      hapticStart(HP_REJECT);
      setState(calibNext == ST_TEACH_WAIT ? ST_TEACH_CLS : ST_READY);
      return;
    }
    showMsg("HOLD STILL", "retrying...", 700);
    return;
  }

  thrStart = noise * 4; if (thrStart < MIN_START_THR) thrStart = MIN_START_THR;
  if (thrStart > 800) thrStart = 800;
  thrStop  = noise * 2; if (thrStop  < MIN_STOP_THR)  thrStop  = MIN_STOP_THR;
  if (thrStop > thrStart / 2) thrStop = thrStart / 2;

  segReset();
  hapticStart(HP_GO);
  setState(calibNext);
  if (calibNext == ST_TEACH_WAIT) {
    Serial.println("[TEACH] Calibration completed");
    Serial.println(">>> DO IT: move now, then stop");
  }
}

void onSample(const int16_t *s) {
  if (millis() < imuBlankUntil) { segReset(); calibN = 0; return; }
  if (state == ST_CALIB) {
    if (millis() - stateT < 800) return;
    if (calibN < CALIB_SAMPLES) { memcpy(capBuf[calibN], s, 12); calibN++; }
    if (calibN >= CALIB_SAMPLES) calibFinish();
    return;
  }
  if (gestureReady) return;
  segPush(s);
}

bool imuNeeded(uint8_t st) {
  return st == ST_CALIB || st == ST_ARMED_DIRECT || st == ST_ARMED_CAT ||
         st == ST_ARMED_PHR || st == ST_TEACH_WAIT;
}

static uint32_t lastImuPoll = 0;
void imuService() {
  uint32_t now = millis();
  if (now - lastImuPoll < 10) return;
  lastImuPoll = now;
  uint8_t raw[14];
  if (!i2cSafeReadBytes(MPU_ADDR, 0x3B, raw, 14)) {
    i2cRecover();
    if (!i2cSafeReadBytes(MPU_ADDR, 0x3B, raw, 14)) {
      imuErr++;
      if (imuErr == 50) {
        Serial.println("[IMU] Read error/NACK: check SDA/SCL/VCC wiring");
        showMsg("SENSOR ERROR", "check MPU wiring", 1500);
      } else if (imuErr > 50 && (imuErr % 200 == 0)) {
        i2cRecover();
        if (imuInit()) {
          imuErr = 0;
          msgShown = false; msgUntil = 0; needRedraw = true;
          Serial.println("[IMU] Recovered!");
        }
      }
      return;
    }
  }
  if (imuErr >= 50) { msgShown = false; msgUntil = 0; needRedraw = true; }
  imuErr = 0;
  int16_t r[7];
  for (uint8_t k = 0; k < 7; k++) {
    r[k] = (int16_t)(((uint16_t)raw[2 * k] << 8) | raw[2 * k + 1]);
  }
  int16_t s[6] = {r[0], r[1], r[2], r[4], r[5], r[6]};
  onSample(s);
}

// ============================================================================
//  NORMALISE + STREAMED 43-IDENTITY RECOGNITION
// ============================================================================
void normaliseSegment() {
  uint8_t np = (preUsed >= 5) ? 5 : (preUsed >= 3 ? preUsed : 3);
  if (np > segLen) np = segLen;
  if (np == 0) return;
  int32_t pose[3] = {0, 0, 0};
  for (uint8_t i = 0; i < np; i++) for (uint8_t k = 0; k < 3; k++) pose[k] += capBuf[i][k];
  for (uint8_t k = 0; k < 3; k++) pose[k] /= np;
  for (uint16_t i = 0; i < segLen; i++) {
    for (uint8_t k = 0; k < 3; k++) {
      int32_t v = capBuf[i][k] - pose[k];
      capBuf[i][k] = (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
    }
    for (uint8_t k = 3; k < 6; k++) {
      int32_t v = capBuf[i][k] - gBias[k - 3];
      capBuf[i][k] = (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
    }
  }
  ge_resample(&capBuf[0][0], segLen, candidate);

  // Fixed-point L1 energy normalisation (makes DTW invariant to gesture strength)
  uint32_t sumAbs = 0;
  for (uint16_t i = 0; i < GE_TPL_WORDS; i++) {
    int32_t v = candidate[i];
    sumAbs += (uint32_t)(v < 0 ? -v : v);
  }
  if (sumAbs > 0) {
    // Target mean |sample| per axis = 512 -> total = 384 * 512 = 196608
    const uint32_t TARGET_L1 = (uint32_t)GE_TPL_WORDS * 512UL;
    for (uint16_t i = 0; i < GE_TPL_WORDS; i++) {
      int32_t scaled = (int32_t)(((int64_t)candidate[i] * (int64_t)TARGET_L1) / (int64_t)sumAbs);
      if (scaled > 32767) scaled = 32767;
      if (scaled < -32768) scaled = -32768;
      candidate[i] = (int16_t)scaled;
    }
  }
}

// Stream each trained class in [startCls..endCls] (plus optional CLS_EMERGENCY)
// from W25Q64 into teachBuf (3.8 KB), compute DTW, and apply strict rejection.
int16_t recogniseRange(uint8_t startCls, uint8_t endCls, bool includeEmergency) {
  uint32_t best = GE_INF, second = GE_INF;
  int16_t bc = -1;
  uint8_t trainedInSet = 0;

  for (uint16_t idx = startCls; idx <= (uint16_t)endCls + (includeEmergency ? 1 : 0); idx++) {
    uint8_t c = (idx <= endCls) ? (uint8_t)idx : CLS_EMERGENCY;
    if (c == CLS_EMERGENCY && startCls <= CLS_EMERGENCY && endCls >= CLS_EMERGENCY && idx > endCls) continue;
    if (tplCount[c] == 0) continue;
    if (!templatesLoadClass(c, &teachBuf[0][0])) continue;
    trainedInSet++;
    uint32_t d = ge_class_dist(candidate, &teachBuf[0][0], tplCount[c], GE_INF);
    Serial.print("  c"); Serial.print(c); Serial.print("="); Serial.println(d);
    if (d < best) { second = best; best = d; bc = (int16_t)c; }
    else if (d < second) second = d;
  }

  lastBest = best; lastSecond = second;
  Serial.print("[MATCH] best="); Serial.print(bc);
  Serial.print(" d="); Serial.print(best);
  Serial.print(" second="); Serial.print(second);
  if (bc >= 0) { Serial.print(" thr="); Serial.print(tplThr[bc]); }
  Serial.println();

  if (bc < 0 || best == GE_INF) return -1;
  if (bc == CLS_EMERGENCY) {
    // Stricter emergency threshold (85% of class threshold) + margin
    if (best > (tplThr[bc] * 85UL) / 100UL) { Serial.println("[REJECT] emerg thr"); return -1; }
  } else {
    if (best > tplThr[bc]) { Serial.println("[REJECT] abs thr"); return -1; }
    if (trainedInSet == 1 && best > (tplThr[bc] * 70UL) / 100UL) {
      Serial.println("[REJECT] single-class strict thr"); return -1;
    }
  }
  if (second != GE_INF && (uint64_t)second * 10ULL < (uint64_t)best * 12ULL) {
    Serial.println("[REJECT] margin < 1.2x");
    return -1;
  }
  return bc;
}

// ============================================================================
//  DISPLAY
// ============================================================================
const char *const LANG_NAMES[3] = {"ENGLISH", "TAMIL", "HINDI"};
const char *const LANG_TAG[3]   = {"EN", "TA", "HI"};

void showMsg(const char *a, const char *b, uint16_t ms) {
  strncpy(msg1, a, 21); msg1[21] = 0;
  strncpy(msg2, b, 21); msg2[21] = 0;
  msgUntil = millis() + ms; msgShown = true; needRedraw = true;
}

void setState(uint8_t s) {
  state = s; stateT = millis(); needRedraw = true;
  segReset(); gestureReady = false;
  if (s == ST_CALIB) {
    calibFails = 0; calibN = 0;
    if (calibNext == ST_TEACH_WAIT) Serial.println("[TEACH] Calibration started");
  }
}

static char wrapLines[6][22];
uint8_t wrapText(const char *t, uint8_t cols, uint8_t maxLines) {
  uint8_t n = 0; const char *p = t;
  while (*p) {
    while (*p == ' ') p++;
    if (!*p) break;
    if (n >= maxLines) return 255;
    uint8_t len = 0; int lastSpace = -1; const char *q = p;
    while (*q && len < cols) { if (*q == ' ') lastSpace = len; q++; len++; }
    uint8_t take;
    if (!*q || *q == ' ') take = len;
    else if (lastSpace > 0) take = (uint8_t)lastSpace;
    else take = len;
    memcpy(wrapLines[n], p, take); wrapLines[n][take] = 0; n++;
    p += take;
  }
  return n;
}

void dHeader(const char *t) {
  display.setTextSize(1); display.setCursor(0, 0); display.print(t);
  display.drawLine(0, 9, 127, 9, SSD1306_WHITE);
}
void dFooter(const char *t) {
  display.setTextSize(1); display.setCursor(0, 56); display.print(t);
}
void dLine(uint8_t y, const char *t) { display.setTextSize(1); display.setCursor(0, y); display.print(t); }
void dBig(uint8_t y, const char *t) { display.setTextSize(2); display.setCursor(0, y); display.print(t); display.setTextSize(1); }

void drawClassName(uint8_t y, uint8_t c) {
  display.setTextSize(1); display.setCursor(0, y);
  if (c < NUM_CATS) {
    display.print("CAT: "); display.print(CAT_NAMES[c]);
  } else if (c < CLS_EMERGENCY) {
    uint8_t pid = (c - PHRASE_CLS_BASE) + 1;
    display.print("P"); display.print(pid); display.print(": ");
    char shortBuf[17]; strncpy(shortBuf, PHRASES_EN[pid - 1], 16); shortBuf[16] = 0;
    display.print(shortBuf);
  } else {
    display.print("EMERGENCY GESTURE");
  }
}

void drawPhrase(uint8_t id, bool speaking) {
  uint8_t cat = (id - 1) / 6;
  display.setTextSize(1); display.setCursor(0, 0);
  display.print(CAT_NAMES[cat]); display.print(" P"); display.print(id);
  display.setCursor(110, 0); display.print(LANG_TAG[setLang]);
  display.drawLine(0, 9, 127, 9, SSD1306_WHITE);
#if HAVE_BITMAPS
  if (setLang > 0) {
    const uint8_t *bmp = PHRASE_BMP[setLang - 1][id - 1];
    if (VOICE_FEMALE && setLang == 2 && id == 33) bmp = BMP_HI_33_FEMALE;
    display.drawBitmap(0, 14, bmp, BMP_W, BMP_H, SSD1306_WHITE);
    return;
  }
#endif
  const char *txt = PHRASES_EN[id - 1];
  uint8_t n = wrapText(txt, 10, 3);
  if (n != 255) {
    display.setTextSize(2);
    for (uint8_t i = 0; i < n; i++) { display.setCursor(0, 14 + i * 16); display.print(wrapLines[i]); }
  } else {
    n = wrapText(txt, 21, 5);
    display.setTextSize(1);
    for (uint8_t i = 0; i < n && i < 5; i++) { display.setCursor(0, 14 + i * 9); display.print(wrapLines[i]); }
  }
  display.setTextSize(1);
  if (speaking) dFooter("SPEAKING... B3:Back");
  else dFooter("B2:Replay  B3:Back");
}

void oledFlush() {
  if (!displayOk) return;
  static const uint8_t hdr[7] = { 0x00, 0x21, 0x00, 127, 0x22, 0x00, 0x07 };
  if (i2cSafeWriteBuf(OLED_ADDR, hdr, 7) != 0) {
    i2cRecover();
    if (i2cSafeWriteBuf(OLED_ADDR, hdr, 7) != 0) return;
  }
  const uint8_t *fb = display.getBuffer();
  uint8_t pkt[17];
  pkt[0] = 0x40;
  for (uint16_t off = 0; off < 1024; off += 16) {
    memcpy(pkt + 1, fb + off, 16);
    if (i2cSafeWriteBuf(OLED_ADDR, pkt, 17) != 0) {
      i2cRecover();
      return;
    }
  }
}

void drawScreen() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  if (millis() < msgUntil) {
    display.setTextSize(1);
    display.setCursor(0, 18); display.print(msg1);
    display.setCursor(0, 34); display.print(msg2);
    oledFlush();
    return;
  }

  switch (state) {
    case ST_LANG:
      dHeader("SELECT LANGUAGE");
      for (uint8_t i = 0; i < 3; i++) {
        display.setTextSize(1); display.setCursor(0, 14 + i * 12);
        display.print(i == langSel ? "> " : "  "); display.print(LANG_NAMES[i]);
      }
      dFooter("B1:Next  B2:Select");
      break;

    case ST_READY:
      dHeader("ASSISTIVE BAND");
      display.setCursor(104, 0); display.print(LANG_TAG[setLang]);
      dBig(14, "READY");
      if (countTrained() == 0) { dLine(34, "No gestures yet!"); dLine(44, "Hold B2: Teach/Menu"); }
      else {
        display.setCursor(0, 34); display.print("Phrases:"); display.print(countTrainedPhrases());
        display.print(" Cat:"); display.print(countTrainedCats());
        dLine(44, "B1:ARM B2:Rep Hold:Set");
      }
      dFooter("Hold B1 3s = ALARM");
      break;

    case ST_ARM_MODE:
      dHeader("SELECT ARM MODE");
      dLine(16, armModeIdx == 0 ? "> Direct Phrase" : "  Direct Phrase");
      dLine(28, armModeIdx == 1 ? "> Category Mode" : "  Category Mode");
      dFooter("B1:Next B2:Go B3:Back");
      break;

    case ST_CALIB:
      dHeader(calibNext == ST_TEACH_WAIT ? "TEACH" : "ARMING");
      dBig(18, "HOLD");
      dBig(36, "STILL");
      dFooter("B3: Cancel");
      break;

    case ST_ARMED_DIRECT:
      dHeader("DIRECT PHRASE MODE");
      dBig(18, "PERFORM");
      dLine(40, "Do trained gesture");
      dFooter("B3: Back");
      break;

    case ST_ARMED_CAT:
      dHeader("CATEGORY MODE");
      dLine(16, "Do CATEGORY gesture");
      dLine(28, "Needs Feelings People");
      dLine(38, "Medical Social Emerg.");
      dFooter("B3: Back");
      break;

    case ST_ARMED_PHR:
      dHeader("CATEGORY SELECTED");
      dBig(16, CAT_NAMES[curCat]);
      dLine(40, "Now do PHRASE gesture");
      dFooter("B3: Back to Cat");
      break;

    case ST_SPOKEN:
      drawPhrase(curPhrase, digitalRead(PIN_BUSY) == LOW);
      break;

    case ST_SHOW:
      drawPhrase(curPhrase, false);
      break;

    case ST_VOLUME: {
      dHeader("VOLUME");
      display.setTextSize(2); display.setCursor(0, 14);
      display.print(setVol); display.print("/"); display.print(MAX_VOLUME);
      display.setTextSize(1);
      display.drawRect(0, 36, 128, 10, SSD1306_WHITE);
      display.fillRect(2, 38, (124 * setVol) / MAX_VOLUME, 6, SSD1306_WHITE);
      dFooter("B1:+  B2:-  B3:Back");
      break;
    }

    case ST_SETTINGS: {
      dHeader("SETTINGS");
      const char *items[6] = {"Teach gestures", "Audio test", "Storage info",
                              "Volume", "Language", "Erase templates"};
      uint8_t first = (settingsIdx > 4) ? settingsIdx - 4 : 0;
      for (uint8_t r = 0; r < 5; r++) {
        uint8_t i = first + r; if (i > 5) break;
        display.setCursor(0, 12 + r * 9);
        display.print(i == settingsIdx ? "> " : "  "); display.print(items[i]);
        if (i == 4) { display.print(": "); display.print(LANG_TAG[setLang]); }
      }
      dFooter("B1:Next B2:OK B3:Back");
      break;
    }

    case ST_AUDIO_TEST:
      dHeader("AUDIO TEST");
      dLine(16, audioTestIdx == 0 ? "> Speaker Test (04/02)" : "  Speaker Test (04/02)");
      dLine(28, audioTestIdx == 1 ? "> Alarm Test   (04/01)" : "  Alarm Test   (04/01)");
      dFooter("B1:Next B2:Play B3:Bk");
      break;

    case ST_STORAGE: {
      StorageStats st = getStorageStats();
      dHeader("TEMPLATE STORAGE");
      display.setCursor(0, 12); display.print("Classes: "); display.print(st.trainedIdentities); display.print("/43");
      display.setCursor(0, 22); display.print("Templates: "); display.print(st.totalTemplates);
      display.setCursor(0, 32); display.print("Used: "); display.print((st.payloadBytes + st.metadataBytes + 1023) / 1024);
      display.print(" KB / 8 MB");
      display.setCursor(0, 42); display.print("P:"); display.print(st.phraseTemplates);
      display.print(" C:"); display.print(st.catTemplates);
      display.print(" E:"); display.print(st.emergTemplates);
      dFooter("B3: Back");
      break;
    }

    case ST_ERASE:
      dHeader("ERASE ALL GESTURES");
      dLine(16, "Deletes all 43-ID");
      dLine(26, "taught templates.");
      dLine(40, "HOLD B2 for 2 s");
      dFooter("B3: Cancel");
      break;

    case ST_TEACH_MODE:
      dHeader("TEACH: CHOOSE MODE");
      dLine(14, teachModeIdx == 0 ? "> Direct Phrase (36)" : "  Direct Phrase (36)");
      dLine(26, teachModeIdx == 1 ? "> Category Mode (6)"  : "  Category Mode (6)");
      dLine(38, teachModeIdx == 2 ? "> Emergency Gesture"   : "  Emergency Gesture");
      dFooter("B1:Next B2:OK B3:Back");
      break;

    case ST_TEACH_CAT:
      dHeader("PICK CATEGORY");
      display.setTextSize(2); display.setCursor(0, 14); display.print(CAT_NAMES[teachCatIdx]);
      display.setTextSize(1);
      display.setCursor(0, 34);
      if (tplCount[teachCatIdx]) { display.print("Cat saved: "); display.print(tplCount[teachCatIdx]); display.print("/5"); }
      else display.print("Cat not taught yet");
      dLine(44, "B1:Next B2:Teach Cat");
      dFooter("Hold B2:Phrases B3:Bk");
      break;

    case ST_TEACH_PHR: {
      dHeader(teachFromCat ? CAT_NAMES[teachCatIdx] : "PICK PHRASE (1-36)");
      uint8_t pid = teachPhrIdx + 1;
      uint8_t cls = PHRASE_CLS_BASE + teachPhrIdx;
      display.setCursor(0, 12); display.print("P"); display.print(pid);
      display.print(" ("); display.print(tplCount[cls]); display.print("/5 saved)");
      uint8_t n = wrapText(PHRASES_EN[teachPhrIdx], 21, 3);
      for (uint8_t i = 0; i < n && i < 3; i++) {
        display.setCursor(0, 23 + i * 9); display.print(wrapLines[i]);
      }
      dFooter("B1:Next B2:Rec B3:Bk");
      break;
    }

    case ST_TEACH_CLS:
      dHeader("TEACH");
      drawClassName(14, teachClass);
      display.setTextSize(2); display.setCursor(0, 28);
      display.print(teachCount); display.print("/"); display.print(GE_MAX_TPL);
      display.setTextSize(1);
      display.setCursor(0, 46); display.print("need 3 to 5 recordings");
      dFooter("B2:Rec B1:Save B3:Bk");
      break;

    case ST_TEACH_WAIT:
      dHeader("TEACH");
      drawClassName(14, teachClass);
      dBig(30, "DO IT");
      dFooter("B3: Cancel");
      break;

    case ST_TEACH_REV:
      dHeader("RECORDED!");
      drawClassName(14, teachClass);
      display.setTextSize(2); display.setCursor(0, 28);
      display.print(teachCount + 1); display.print("/"); display.print(GE_MAX_TPL);
      display.setTextSize(1);
      dLine(46, "Saving automatically");
      dFooter("B3: Discard");
      break;

    case ST_ALARM:
      dHeader("!! EMERGENCY !!");
      dBig(20, "ALARM ON");
      dFooter("Hold B3 1s to stop");
      break;
  }
  oledFlush();
}

void displayService(uint32_t now) {
  if (!displayOk) { needRedraw = false; return; }
  if (msgShown && now >= msgUntil) { msgShown = false; needRedraw = true; }
  if (!needRedraw) return;
  if (segState == SEG_CAP) return;
  if (now - lastDraw < 60) return;
  needRedraw = false;
  drawScreen();
  lastDraw = millis();
}

// ============================================================================
//  ACTIONS
// ============================================================================
void speakPhrase(uint8_t id, bool fromGesture) {
  audioPlayPhrase(id);
  tCmd = micros();
  if (fromGesture) { latPending = true; latStartMs = millis(); }
  lastPhrase = id; curPhrase = id;
  hapticStart(((id - 1) / 6 == 5) ? HP_EMERG : HP_PHRASE);
  Serial.print("[SPEAK] P"); Serial.print(id); Serial.print(" lang="); Serial.println(setLang + 1);
  if (fromGesture) setState(ST_SPOKEN);
  else setState(ST_SHOW);
}

void rejectGesture(const char *why) {
  hapticStart(HP_REJECT);
  digitalWrite(PIN_MARK, LOW);
  showMsg("NOT SURE", why, 1000);
  Serial.print("[REJECT] "); Serial.println(why);
}

void doErase() {
  showMsg("ERASING...", "please wait", 4000);
  needRedraw = true; displayService(millis() + 100);
  bool ok = flashOk && templatesEraseAll();
  showMsg(ok ? "ERASED" : "FLASH ERROR", ok ? "all 43 IDs cleared" : "erase failed", 1500);
  hapticStart(ok ? HP_SAVED : HP_REJECT);
  setState(ST_SETTINGS);
}

void teachSave() {
  uint32_t thr = ge_threshold(ge_loo_max(&teachBuf[0][0], teachCount));
  Serial.println("[TEACH] Flash save started");
  showMsg("SAVING...", "", 3000);
  displayService(millis() + 100);
  bool ok = flashOk && templatesSave(teachClass, &teachBuf[0][0], teachCount, thr);
  Serial.print("[TEACH] Flash save "); Serial.print(ok ? "verified" : "FAILED");
  Serial.print(" class="); Serial.print(teachClass);
  Serial.print(" n="); Serial.print(teachCount); Serial.print(" thr="); Serial.println(thr);
  if (ok) { showMsg("SAVED", "gesture stored", 1200); hapticStart(HP_SAVED); }
  else    { showMsg("FLASH ERROR", "not saved", 1500); hapticStart(HP_REJECT); }
  teachCount = 0;
  if (teachClass < NUM_CATS) setState(ST_TEACH_CAT);
  else if (teachClass < CLS_EMERGENCY) setState(ST_TEACH_PHR);
  else setState(ST_TEACH_MODE);
}

void handleGesture() {
  gestureReady = false;
  Serial.print("[SEG] samples="); Serial.print(segLen);
  Serial.println(gestureStatus == GS_OK ? " OK" : gestureStatus == GS_SHORT ? " TOO SHORT" : " TOO LONG");
  if (gestureStatus != GS_OK) {
    rejectGesture(gestureStatus == GS_SHORT ? "too short" : "too long");
    segReset();
    if (state == ST_TEACH_WAIT) stateT = millis();
    return;
  }
  normaliseSegment(); tNorm = micros();

  if (state == ST_TEACH_WAIT) {
    tDtw = micros();
    bool poor = false;
    if (teachCount >= 3) {
      uint32_t ref = ge_loo_max(&teachBuf[0][0], teachCount);
      if (ref < 300) ref = 300;
      uint32_t dmin = ge_class_dist(candidate, &teachBuf[0][0], teachCount, GE_INF);
      Serial.print("[TEACH] dmin="); Serial.print(dmin); Serial.print(" ref="); Serial.println(ref);
      if (dmin != GE_INF && dmin > ref * 3) poor = true;
    }
    digitalWrite(PIN_MARK, LOW);
    segReset();
    if (poor) {
      hapticStart(HP_REJECT); showMsg("DIFFERENT FROM", "earlier ones. Retry", 1200);
      stateT = millis();
      return;
    }
    hapticStart(HP_CAT);
    setState(ST_TEACH_REV);
    return;
  }

  if (state == ST_ARMED_DIRECT) {
    int16_t c = recogniseRange(PHRASE_CLS_BASE, CLS_EMERGENCY - 1, true); tDtw = micros();
    segReset();
    if (c < 0) { rejectGesture("try again"); return; }
    if (c == CLS_EMERGENCY) { digitalWrite(PIN_MARK, LOW); alarmStart(); return; }
    uint8_t id = (uint8_t)(c - PHRASE_CLS_BASE + 1);
    spokenFrom = ST_ARMED_DIRECT;
    speakPhrase(id, true);
    return;
  }

  if (state == ST_ARMED_CAT) {
    int16_t c = recogniseRange(0, NUM_CATS - 1, true); tDtw = micros();
    segReset();
    if (c < 0) { rejectGesture("try again"); return; }
    if (c == CLS_EMERGENCY) { digitalWrite(PIN_MARK, LOW); alarmStart(); return; }
    curCat = (int8_t)c;
    hapticStart(HP_CAT);
    setState(ST_ARMED_PHR);
    return;
  }

  if (state == ST_ARMED_PHR) {
    uint8_t base = PHRASE_CLS_BASE + (uint8_t)curCat * 6;
    int16_t c = recogniseRange(base, base + 5, true); tDtw = micros();
    segReset();
    if (c < 0) { rejectGesture("try again"); return; }
    if (c == CLS_EMERGENCY) { digitalWrite(PIN_MARK, LOW); alarmStart(); return; }
    uint8_t id = (uint8_t)(c - PHRASE_CLS_BASE + 1);
    spokenFrom = ST_ARMED_CAT;
    speakPhrase(id, true);
    return;
  }
  segReset();
}

// ============================================================================
//  STATE MACHINE
// ============================================================================
bool emergencyEligible() {
  return state == ST_READY || state == ST_ARMED_DIRECT || state == ST_ARMED_CAT ||
         state == ST_ARMED_PHR || state == ST_SPOKEN || state == ST_SHOW;
}

void stateMachine(uint32_t now) {
  static bool holdWarned = false;
  if (emergencyEligible()) {
    uint32_t h = btnHeld(0);
    if (h == 0) holdWarned = false;
    else if (h >= 1500 && !holdWarned) {
      holdWarned = true;
      hapticStart(HP_CAT);
      showMsg("KEEP HOLDING", "for EMERGENCY ALARM", 1600);
    }
    if (h >= HOLD_EMERGENCY) { btnConsume(0); holdWarned = false; alarmStart(); return; }
  }

  // Back button (B3) always takes priority over pending gesture recognition
  if (evRel[2]) {
    msgShown = false; msgUntil = 0; needRedraw = true;
    if (state == ST_ARMED_DIRECT || state == ST_ARMED_CAT) {
      gestureReady = false; segReset();
      hapticStart(HP_CANCEL); setState(ST_READY);
      return;
    }
    if (state == ST_ARMED_PHR) {
      gestureReady = false; segReset();
      hapticStart(HP_CANCEL); setState(ST_ARMED_CAT);
      return;
    }
  }

  if (gestureReady) {
    if (state == ST_ARMED_DIRECT || state == ST_ARMED_CAT || state == ST_ARMED_PHR ||
        state == ST_TEACH_WAIT) {
      handleGesture();
    } else {
      gestureReady = false; segReset();
    }
  }

  now = millis();
  switch (state) {
    case ST_LANG:
      if (evRel[0]) { langSel = (langSel + 1) % 3; stateT = now; needRedraw = true; }
      if (evRel[1] || now - stateT >= LANG_AUTO_MS) {
        setLang = langSel; settingsSave(); setState(ST_READY);
      }
      break;

    case ST_READY:
      if (btnHeld(1) >= HOLD_MENU) { btnConsume(1); settingsIdx = 0; setState(ST_SETTINGS); }
      else if (evRel[0]) {
        if (countTrained() == 0) { showMsg("NO GESTURES YET", "Hold B2 > Teach", 1500); hapticStart(HP_REJECT); }
        else setState(ST_ARM_MODE);
      }
      else if (evRel[1]) {
        if (lastPhrase) speakPhrase(lastPhrase, false);
        else showMsg("NOTHING TO REPEAT", "", 800);
      }
      else if (evRel[2]) setState(ST_VOLUME);
      break;

    case ST_ARM_MODE:
      if (evRel[0]) { armModeIdx ^= 1; needRedraw = true; }
      else if (evRel[2]) setState(ST_READY);
      else if (evRel[1]) {
        if (armModeIdx == 0) {
          if (countTrainedPhrases() == 0) { showMsg("NO DIRECT PHRASES", "Teach phrases first", 1500); hapticStart(HP_REJECT); }
          else { calibNext = ST_ARMED_DIRECT; setState(ST_CALIB); }
        } else {
          if (countTrainedCats() == 0) { showMsg("NO CATEGORIES", "Teach categories", 1500); hapticStart(HP_REJECT); }
          else { calibNext = ST_ARMED_CAT; setState(ST_CALIB); }
        }
      }
      break;

    case ST_CALIB:
      if (imuErr >= 20) {
        showMsg("SENSOR ERROR", "check MPU wiring", 2000);
        hapticStart(HP_REJECT);
        setState(calibNext == ST_TEACH_WAIT ? ST_TEACH_CLS : ST_READY);
      } else if (evRel[2] || now - stateT > 15000) {
        hapticStart(HP_CANCEL);
        setState(calibNext == ST_TEACH_WAIT ? ST_TEACH_CLS : ST_READY);
      }
      break;

    case ST_ARMED_DIRECT:
    case ST_ARMED_CAT:
      if (evRel[2]) { hapticStart(HP_CANCEL); setState(ST_READY); }
      else if (now - stateT > ARMED_IDLE_MS) setState(ST_READY);
      break;

    case ST_ARMED_PHR:
      if (evRel[2]) { hapticStart(HP_CANCEL); setState(ST_ARMED_CAT); }
      else if (now - stateT > PHRASE_TIMEOUT) {
        showMsg("TIMEOUT", "back to category", 800);
        setState(ST_ARMED_CAT);
      }
      break;

    case ST_SPOKEN:
      if (evRel[1] && curPhrase) { audioPlayPhrase(curPhrase); stateT = now; needRedraw = true; }
      else if (evRel[2]) {
        hapticStart(HP_CANCEL); audioStop();
        setState(spokenFrom);
        imuBlankUntil = millis() + 1200;
      }
      else if (now - stateT > SPOKEN_ARMED_MS) {
        setState(spokenFrom);
        imuBlankUntil = millis() + 800;
      }
      break;

    case ST_SHOW:
      if (evRel[1] && curPhrase) { audioPlayPhrase(curPhrase); stateT = now; needRedraw = true; }
      else if (evRel[2] || now - stateT > 4000) setState(ST_READY);
      break;

    case ST_VOLUME:
      if (evPress[0] && setVol < MAX_VOLUME) { setVol = (setVol + 2 > MAX_VOLUME) ? MAX_VOLUME : setVol + 2; audioVolume(setVol); audioBeep(); needRedraw = true; }
      if (evPress[1] && setVol > 0)          { setVol = (setVol < 2) ? 0 : setVol - 2; audioVolume(setVol); audioBeep(); needRedraw = true; }
      if (evRel[2]) { settingsSave(); setState(ST_READY); }
      break;

    case ST_SETTINGS:
      if (evRel[0]) { settingsIdx = (settingsIdx + 1) % 6; needRedraw = true; }
      else if (evRel[2]) setState(ST_READY);
      else if (evRel[1]) {
        switch (settingsIdx) {
          case 0: teachModeIdx = 0; setState(ST_TEACH_MODE); break;
          case 1: audioTestIdx = 0; setState(ST_AUDIO_TEST); break;
          case 2: setState(ST_STORAGE); break;
          case 3: setState(ST_VOLUME); break;
          case 4: setLang = (setLang + 1) % 3; settingsSave(); needRedraw = true; break;
          case 5: setState(ST_ERASE); break;
        }
      }
      break;

    case ST_AUDIO_TEST:
      if (evRel[0]) { audioTestIdx ^= 1; needRedraw = true; }
      else if (evRel[2]) setState(ST_SETTINGS);
      else if (evRel[1]) {
        if (audioTestIdx == 0) { Serial.println("[AUDIO_TEST] Speaker 04/02"); audioBeep(); showMsg("SPEAKER TEST", "Playing 04/02", 1200); }
        else { Serial.println("[AUDIO_TEST] Alarm 04/01"); alarmStart(); }
      }
      break;

    case ST_STORAGE:
      if (evRel[2] || evRel[1]) setState(ST_SETTINGS);
      break;

    case ST_ERASE:
      if (btnHeld(1) >= 2000) { btnConsume(1); doErase(); }
      else if (evRel[2]) setState(ST_SETTINGS);
      break;

    case ST_TEACH_MODE:
      if (evRel[0]) { teachModeIdx = (teachModeIdx + 1) % 3; needRedraw = true; }
      else if (evRel[2]) setState(ST_SETTINGS);
      else if (evRel[1]) {
        if (teachModeIdx == 0) { teachFromCat = false; teachPhrIdx = 0; setState(ST_TEACH_PHR); }
        else if (teachModeIdx == 1) { teachCatIdx = 0; setState(ST_TEACH_CAT); }
        else { teachClass = CLS_EMERGENCY; teachCount = 0; setState(ST_TEACH_CLS); }
      }
      break;

    case ST_TEACH_CAT:
      if (btnHeld(1) >= 1200) {
        btnConsume(1);
        teachFromCat = true;
        teachPhrIdx = teachCatIdx * 6;
        setState(ST_TEACH_PHR);
      } else if (evRel[0]) { teachCatIdx = (teachCatIdx + 1) % NUM_CATS; needRedraw = true; }
      else if (evRel[1]) { teachClass = teachCatIdx; teachCount = 0; setState(ST_TEACH_CLS); }
      else if (evRel[2]) setState(ST_TEACH_MODE);
      break;

    case ST_TEACH_PHR:
      if (evRel[0]) {
        if (teachFromCat) {
          uint8_t base = teachCatIdx * 6;
          teachPhrIdx = base + ((teachPhrIdx - base + 1) % 6);
        } else {
          teachPhrIdx = (teachPhrIdx + 1) % NUM_PHRASES;
        }
        needRedraw = true;
      } else if (evRel[1]) {
        teachClass = PHRASE_CLS_BASE + teachPhrIdx;
        teachCount = 0;
        setState(ST_TEACH_CLS);
      } else if (evRel[2]) {
        setState(teachFromCat ? ST_TEACH_CAT : ST_TEACH_MODE);
      }
      break;

    case ST_TEACH_CLS:
      if (evRel[1]) {
        if (teachCount >= GE_MAX_TPL) teachSave();
        else { calibNext = ST_TEACH_WAIT; setState(ST_CALIB); }
      } else if (evRel[0]) {
        if (teachCount >= GE_MIN_TPL) teachSave();
        else showMsg("NEED AT LEAST 3", "recordings first", 1200);
      } else if (evRel[2]) {
        teachCount = 0;
        if (teachClass < NUM_CATS) setState(ST_TEACH_CAT);
        else if (teachClass < CLS_EMERGENCY) setState(ST_TEACH_PHR);
        else setState(ST_TEACH_MODE);
      }
      break;

    case ST_TEACH_WAIT:
      {
        static uint32_t beat = 0;
        if (now - beat >= 1000) {
          beat = now;
          Serial.print("alive move="); Serial.print(energy);
          Serial.print(" need="); Serial.print(thrStart);
          Serial.print(" seg="); Serial.print(segState);
          Serial.print(" cap="); Serial.print(capLen);
          Serial.print(" imuErr="); Serial.print(imuErr);
          Serial.print(" i2cTo="); Serial.print(i2cTimeoutCount);
          Serial.print(" i2cNack="); Serial.println(i2cNackCount);
        }
      }
      if (evRel[2] || (segState == SEG_IDLE && now - stateT > 15000)) {
        Serial.println("[TEACH] no gesture / cancelled");
        hapticStart(HP_CANCEL); setState(ST_TEACH_CLS);
      }
      break;

    case ST_TEACH_REV:
      if (evRel[1] || (!evRel[2] && now - stateT > 1500)) {
        memcpy(teachBuf[teachCount], candidate, TPL_BYTES);
        teachCount++;
        Serial.print("[TEACH] Template accepted count="); Serial.println(teachCount);
        hapticStart(HP_CAT);
        if (teachCount >= GE_MAX_TPL) teachSave(); else setState(ST_TEACH_CLS);
      } else if (evRel[2]) {
        Serial.println("[TEACH] Template discarded by B3");
        hapticStart(HP_CANCEL); setState(ST_TEACH_CLS);
      }
      break;

    case ST_ALARM:
      if (btnHeld(2) >= HOLD_ALARM_STOP) { btnConsume(2); alarmStop(); }
      break;
  }
}

// ============================================================================
//  SERIAL DIAGNOSTICS
// ============================================================================
void serialDiagService() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == 'i' || ch == 'I') {
      Serial.print("[DIAG] state="); Serial.print(state);
      Serial.print(" oled="); Serial.print(displayOk);
      Serial.print(" imu="); Serial.print(imuOk);
      Serial.print(" who=0x"); Serial.print(imuWhoAmI, HEX);
      Serial.print(" flash="); Serial.print(flashOk);
      Serial.print(" trained="); Serial.print(countTrained());
      Serial.print("/43 i2cTo="); Serial.print(i2cTimeoutCount);
      Serial.print(" i2cNack="); Serial.println(i2cNackCount);
      if (imuOk) {
        uint8_t raw[14];
        if (i2cSafeReadBytes(MPU_ADDR, 0x3B, raw, 14)) {
          int16_t ax = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
          int16_t ay = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);
          int16_t az = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);
          int16_t gx = (int16_t)(((uint16_t)raw[8] << 8) | raw[9]);
          int16_t gy = (int16_t)(((uint16_t)raw[10] << 8) | raw[11]);
          int16_t gz = (int16_t)(((uint16_t)raw[12] << 8) | raw[13]);
          Serial.print("[DIAG] IMU ax="); Serial.print(ax);
          Serial.print(" ay="); Serial.print(ay);
          Serial.print(" az="); Serial.print(az);
          Serial.print(" gx="); Serial.print(gx);
          Serial.print(" gy="); Serial.print(gy);
          Serial.print(" gz="); Serial.println(gz);
        } else Serial.println("[DIAG] IMU read failed");
      }
      Serial.print("[DIAG] BTN1="); Serial.print(digitalRead(BTN_PIN[0]));
      Serial.print(" BTN2="); Serial.print(digitalRead(BTN_PIN[1]));
      Serial.print(" BTN3="); Serial.print(digitalRead(BTN_PIN[2]));
      Serial.print(" BUSY="); Serial.print(digitalRead(PIN_BUSY));
      Serial.print(" dfErr="); Serial.println(dfLastError);
    } else if (ch == 'p' || ch == 'P') {
      Serial.print("[I2C_SCAN] ");
      bool any = false;
      for (uint8_t a = 0x08; a <= 0x77; a++) {
        if (i2cSafePing(a)) { Serial.print("0x"); Serial.print(a, HEX); Serial.print(" "); any = true; }
      }
      if (!any) Serial.print("NONE");
      Serial.println();
    } else if (ch == 'f' || ch == 'F') {
      flashReadJEDEC();
      Serial.print("[FLASH] status=0x"); Serial.println(flashReadStatus(), HEX);
      uint32_t sa = 0, sb = 0;
      bool va = settingsReadAt(SET_ADDR_A, &sa), vb = settingsReadAt(SET_ADDR_B, &sb);
      Serial.print("[FLASH] settings A="); Serial.print(va); Serial.print(" seq="); Serial.print(sa);
      Serial.print(" B="); Serial.print(vb); Serial.print(" seq="); Serial.println(sb);
    } else if (ch == 's' || ch == 'S') {
      StorageStats st = getStorageStats();
      Serial.print("[STORAGE] ids="); Serial.print(st.trainedIdentities);
      Serial.print("/43 tpls="); Serial.print(st.totalTemplates);
      Serial.print(" (C:"); Serial.print(st.catTemplates);
      Serial.print(" P:"); Serial.print(st.phraseTemplates);
      Serial.print(" E:"); Serial.print(st.emergTemplates);
      Serial.print(") payload="); Serial.print(st.payloadBytes);
      Serial.print("B meta="); Serial.print(st.metadataBytes);
      Serial.print("B reserved="); Serial.print(st.reservedBytes);
      Serial.print("B free="); Serial.print(st.freeBytes);
      Serial.print("B flashCap="); Serial.println(FLASH_CAP_BYTES);
    } else if (ch == 'd' || ch == 'D') {
      static int16_t synA[40][6], synB[50][6], synC[40][6];
      static int16_t outA[GE_TPL_WORDS], outB[GE_TPL_WORDS], outC[GE_TPL_WORDS];
      for (int i = 0; i < 40; i++) {
        int16_t v = (i < 20) ? (i * 200) : ((39 - i) * 200);
        synA[i][0] = v; synA[i][1] = 0; synA[i][2] = 0;
        synA[i][3] = v >> 1; synA[i][4] = 0; synA[i][5] = 0;
        synC[i][0] = -v; synC[i][1] = v; synC[i][2] = 0;
        synC[i][3] = 0; synC[i][4] = v; synC[i][5] = 0;
      }
      for (int i = 0; i < 50; i++) {
        int16_t v = (i < 25) ? (i * 110) : ((49 - i) * 110); // different speed AND 0.7x amplitude
        synB[i][0] = v; synB[i][1] = 0; synB[i][2] = 0;
        synB[i][3] = v >> 1; synB[i][4] = 0; synB[i][5] = 0;
      }
      uint32_t t0 = micros();
      ge_resample(&synA[0][0], 40, outA);
      ge_resample(&synB[0][0], 50, outB);
      ge_resample(&synC[0][0], 40, outC);
      int16_t *arrs[3] = {outA, outB, outC};
      for (int m = 0; m < 3; m++) {
        uint32_t s = 0;
        for (int i = 0; i < GE_TPL_WORDS; i++) s += (uint32_t)(arrs[m][i] < 0 ? -arrs[m][i] : arrs[m][i]);
        if (s > 0) for (int i = 0; i < GE_TPL_WORDS; i++) arrs[m][i] = (int16_t)(((int64_t)arrs[m][i] * 196608LL) / (int64_t)s);
      }
      uint32_t dSelf = ge_dtw_norm(outA, outA, GE_INF);
      uint32_t dWarp = ge_dtw_norm(outA, outB, GE_INF);
      uint32_t dDiff = ge_dtw_norm(outA, outC, GE_INF);
      uint32_t dt = micros() - t0;
      bool pass = (dSelf == 0) && (dWarp < 200) && (dDiff > dWarp * 4);
      Serial.print("[DTW_TEST] dSelf="); Serial.print(dSelf);
      Serial.print(" dWarp="); Serial.print(dWarp);
      Serial.print(" dDiff="); Serial.print(dDiff);
      Serial.print(" us="); Serial.print(dt);
      Serial.println(pass ? " PASS" : " FAIL");
    } else if (ch == 'a' || ch == 'A') {
      Serial.print("[AUDIO_TEST] Sending 04/02 + vol="); Serial.print(setVol);
      Serial.print(" BUSY="); Serial.println(digitalRead(PIN_BUSY));
      audioVolume(setVol);
      audioBeep();
    } else if (ch == 'e' || ch == 'E') {
      bool ok = flashOk && templatesEraseAll();
      Serial.print("[FLASH] Erase v2 templates: "); Serial.println(ok ? "OK (0/43)" : "FAIL");
      needRedraw = true;
    }
  }
}

// ============================================================================
//  SETUP / LOOP
// ============================================================================
void bootScreen(const char *l1, const char *l2) {
  if (!displayOk) return;
  display.clearDisplay(); display.setTextColor(SSD1306_WHITE);
  dHeader("ASSISTIVE BAND");
  dLine(16, l1); dLine(30, l2);
  oledFlush();
}

void setup() {
  Serial.begin(115200);
  delay(1000); Serial.println("BUILD v2_43id");
  pinMode(BTN_PIN[0], INPUT_PULLUP);
  pinMode(BTN_PIN[1], INPUT_PULLUP);
  pinMode(BTN_PIN[2], INPUT_PULLUP);
  pinMode(PIN_MOTOR, OUTPUT);  digitalWrite(PIN_MOTOR, LOW);
  pinMode(PIN_MARK, OUTPUT);   digitalWrite(PIN_MARK, LOW);
  pinMode(PIN_BUSY, INPUT);
  pinMode(PIN_FLASH_CS, OUTPUT); flashDeselect();
  delay(500);
  Serial.println("\nARIES v3 ASSISTIVE BAND v2 - booting");

  i2cSafeInit(I2C_CLOCK);
  displayOk = i2cSafePing(OLED_ADDR) && display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  Serial.println(displayOk ? "OLED ok" : "OLED NOT FOUND");
  bootScreen("Starting...", "");

  imuOk = imuInit();
  if (!imuOk) { delay(100); imuOk = imuInit(); }
  Serial.println(imuOk ? "IMU ok" : "IMU NOT FOUND");

  SPI.begin();
  uint8_t mfr = flashReadJEDEC();
  flashOk = (mfr != 0x00 && mfr != 0xFF);
  Serial.println(flashOk ? "FLASH ok" : "FLASH NOT FOUND");
  templatesClearRam();
  if (flashOk) { settingsLoad(); templatesLoadAll(); }
  langSel = setLang;
  Serial.print("Identities taught: "); Serial.print(countTrained()); Serial.println("/43");

  bootScreen("Audio module...", "");
  Serial1.begin(9600);
  delay(1000);
  dfFrameSend(0x0C, 0); delay(2000);
  dfFrameSend(0x09, 2); delay(500);
  dfFrameSend(0x06, setVol); delay(200);
  dfReadReplies();

  if (displayOk) {
    display.clearDisplay(); dHeader("SELF TEST");
    dLine(14, imuOk ? "IMU    OK" : "IMU    FAIL");
    dLine(24, flashOk ? "FLASH  OK" : "FLASH  FAIL");
    dLine(34, "AUDIO  ready");
    display.setCursor(0, 44); display.print("TRAINED "); display.print(countTrained()); display.print("/43");
    oledFlush();
  }
  delay(1200);

  segReset();
  setState(ST_LANG);
  Serial.println("READY");
}

void loop() {
  uint32_t now = millis();
  serialDiagService();
  buttonsUpdate();
  hapticService();
  audioService();
  if (!displayOk) {
    static uint32_t lastOledRetry = 0;
    if (now - lastOledRetry >= 2000) {
      lastOledRetry = now;
      if (i2cSafePing(OLED_ADDR)) {
        displayOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
        if (displayOk) { needRedraw = true; Serial.println("[OLED] Recovered!"); }
      }
    }
  }
  if (imuNeeded(state)) {
    if (imuOk) imuService();
    else {
      static uint32_t lastReinit = 0;
      if (now - lastReinit >= 2000) {
        lastReinit = now;
        i2cRecover();
        imuOk = imuInit();
        if (imuOk) Serial.println("[IMU] Initialized after retry!");
      }
    }
  }
  stateMachine(millis());
  displayService(millis());
}
