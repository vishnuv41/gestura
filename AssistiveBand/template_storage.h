#ifndef TEMPLATE_STORAGE_H
#define TEMPLATE_STORAGE_H

#include <Arduino.h>
#include <SPI.h>
#include "board_config.h"
#include "gesture_engine.h"

// ============================================================================
//  W25Q64 SPI FLASH DRIVER & VERSIONED 43-IDENTITY TEMPLATE STORAGE
//  - Sector 0 (0x000000) : NEVER TOUCHED
//  - 0x001000 / 0x002000 : Dual-slot settings A/B (CRC32)
//  - 0x010000..0x029FFF  : Legacy v1 13-class area (preserved untouched)
//  - 0x030000..0x085FFF  : v2 43-identity dual-slot area (344 KB of 8 MB)
// ============================================================================

#define CMD_WRITE_ENABLE 0x06
#define CMD_READ_STATUS  0x05
#define CMD_SECTOR_ERASE 0x20
#define CMD_PAGE_PROGRAM 0x02
#define CMD_READ_DATA    0x03
#define CMD_JEDEC_ID     0x9F

#define SET_ADDR_A       0x001000UL
#define SET_ADDR_B       0x002000UL
#define TPL_BASE_V2      0x030000UL
#define SLOT_MAGIC_V2    0x41534232UL  // "ASB2"
#define SET_MAGIC        0x41534E53UL  // "ASNS"
#define SLOT_HDR         20
#define TPL_BYTES        (GE_TPL_WORDS * 2) // 768 bytes per template
#define FLASH_CAP_BYTES  8388608UL     // 8 MB (W25Q64)
#define TPL_RESERVED_B   ((uint32_t)NUM_CLASSES * 2UL * 4096UL)

static uint8_t  slotBuf[4096];
static uint32_t rdSeq = 0, rdThr = 0;
static uint8_t  rdCount = 0;

// In-SRAM metadata for all 43 identities (~516 bytes total)
static uint8_t  tplCount[NUM_CLASSES];
static uint32_t tplThr[NUM_CLASSES];
static uint32_t classSeq[NUM_CLASSES];
static uint8_t  slotActive[NUM_CLASSES];

// Shared 1-class RAM buffer (3,840 bytes) for Teach & streaming DTW
static int16_t  teachBuf[GE_MAX_TPL][GE_TPL_WORDS];
static int16_t  candidate[GE_TPL_WORDS];

static inline void flashSelect()   { digitalWrite(PIN_FLASH_CS, LOW); }
static inline void flashDeselect() { digitalWrite(PIN_FLASH_CS, HIGH); }
static inline void flashBegin()    { SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0)); }
static inline void flashEnd()      { SPI.endTransaction(); }

static uint8_t flashReadJEDEC() {
  flashBegin(); flashSelect();
  SPI.transfer(CMD_JEDEC_ID);
  uint8_t mfr = SPI.transfer(0x00);
  uint8_t typ = SPI.transfer(0x00);
  uint8_t cap = SPI.transfer(0x00);
  flashDeselect(); flashEnd();
  Serial.print("FLASH ID: "); Serial.print(mfr, HEX); Serial.print(" ");
  Serial.print(typ, HEX); Serial.print(" "); Serial.println(cap, HEX);
  return mfr;
}

static void flashWriteEnable() {
  flashBegin(); flashSelect();
  SPI.transfer(CMD_WRITE_ENABLE);
  flashDeselect(); flashEnd();
}

static uint8_t flashReadStatus() {
  flashBegin(); flashSelect();
  SPI.transfer(CMD_READ_STATUS);
  uint8_t s = SPI.transfer(0x00);
  flashDeselect(); flashEnd();
  return s;
}

static bool flashWait(uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if ((flashReadStatus() & 0x01) == 0) return true;
    delay(1);
  }
  return false;
}

static bool flashEraseSector(uint32_t address) {
  if (address < 0x001000UL) return false; // Protect sector 0!
  flashWriteEnable();
  flashBegin(); flashSelect();
  SPI.transfer(CMD_SECTOR_ERASE);
  SPI.transfer((address >> 16) & 0xFF);
  SPI.transfer((address >> 8) & 0xFF);
  SPI.transfer(address & 0xFF);
  flashDeselect(); flashEnd();
  return flashWait(1000);
}

static bool flashWritePage(uint32_t address, const uint8_t *data, uint32_t length) {
  if (address < 0x001000UL) return false;
  if (length == 0 || length > 256) return false;
  if ((address % 256) + length > 256) return false;
  flashWriteEnable();
  flashBegin(); flashSelect();
  SPI.transfer(CMD_PAGE_PROGRAM);
  SPI.transfer((address >> 16) & 0xFF);
  SPI.transfer((address >> 8) & 0xFF);
  SPI.transfer(address & 0xFF);
  for (uint32_t i = 0; i < length; i++) SPI.transfer(data[i]);
  flashDeselect(); flashEnd();
  return flashWait(50);
}

static bool flashProgram(uint32_t address, const uint8_t *data, uint32_t length) {
  while (length) {
    uint32_t room = 256 - (address & 0xFF);
    uint32_t chunk = (length < room) ? length : room;
    if (!flashWritePage(address, data, chunk)) return false;
    address += chunk; data += chunk; length -= chunk;
  }
  return true;
}

static void flashRead(uint32_t address, uint8_t *buffer, uint32_t length) {
  flashBegin(); flashSelect();
  SPI.transfer(CMD_READ_DATA);
  SPI.transfer((address >> 16) & 0xFF);
  SPI.transfer((address >> 8) & 0xFF);
  SPI.transfer(address & 0xFF);
  for (uint32_t i = 0; i < length; i++) buffer[i] = SPI.transfer(0x00);
  flashDeselect(); flashEnd();
}

static uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n) {
  crc = ~crc;
  while (n--) {
    crc ^= *p++;
    for (uint8_t k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1)));
  }
  return ~crc;
}

static inline void put32(uint8_t *b, uint32_t v) {
  b[0] = v; b[1] = v >> 8; b[2] = v >> 16; b[3] = v >> 24;
}
static inline uint32_t get32(const uint8_t *b) {
  return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}
static inline uint32_t slotAddr(uint8_t c, uint8_t s) {
  return TPL_BASE_V2 + ((uint32_t)c * 2UL + s) * 0x1000UL;
}

// Read + validate one v2 template slot into slotBuf.
static bool slotRead(uint8_t c, uint8_t s) {
  if (c >= NUM_CLASSES || s > 1) return false;
  uint32_t a = slotAddr(c, s);
  flashRead(a, slotBuf, SLOT_HDR);
  if (get32(slotBuf) != SLOT_MAGIC_V2) return false;
  if (slotBuf[13] != c || slotBuf[14] != 2) return false; // class + version=2
  uint8_t cnt = slotBuf[12];
  if (cnt < 1 || cnt > GE_MAX_TPL) return false;
  uint32_t dataLen = (uint32_t)cnt * TPL_BYTES;
  flashRead(a + SLOT_HDR, slotBuf + SLOT_HDR, dataLen);
  uint32_t crc = crc32_update(0, slotBuf, 16);
  crc = crc32_update(crc, slotBuf + SLOT_HDR, dataLen);
  if (crc != get32(slotBuf + 16)) return false;
  rdSeq = get32(slotBuf + 4); rdThr = get32(slotBuf + 8); rdCount = cnt;
  return true;
}

static void templatesClearRam() {
  for (uint8_t c = 0; c < NUM_CLASSES; c++) {
    tplCount[c] = 0; tplThr[c] = 0; classSeq[c] = 0; slotActive[c] = 0xFF;
  }
}

// Index all 43 classes from flash at boot (no huge SRAM array needed)
static void templatesLoadAll() {
  templatesClearRam();
  for (uint8_t c = 0; c < NUM_CLASSES; c++) {
    for (uint8_t s = 0; s < 2; s++) {
      if (slotRead(c, s) && (slotActive[c] == 0xFF || rdSeq > classSeq[c])) {
        classSeq[c] = rdSeq; slotActive[c] = s;
        tplCount[c] = rdCount; tplThr[c] = rdThr;
      }
    }
  }
}

// Stream one class's templates from active slot into `dst` (up to GE_MAX_TPL)
static bool templatesLoadClass(uint8_t c, int16_t *dst) {
  if (c >= NUM_CLASSES || tplCount[c] == 0 || slotActive[c] > 1) return false;
  if (!slotRead(c, slotActive[c])) return false;
  memcpy(dst, slotBuf + SLOT_HDR, (uint32_t)rdCount * TPL_BYTES);
  return true;
}

static bool templatesSave(uint8_t c, const int16_t *src, uint8_t count, uint32_t thr) {
  if (c >= NUM_CLASSES || count < 1 || count > GE_MAX_TPL) return false;
  uint8_t target = (slotActive[c] == 0) ? 1 : 0;
  uint32_t seq = classSeq[c] + 1;
  uint32_t dataLen = (uint32_t)count * TPL_BYTES;
  memset(slotBuf, 0xFF, sizeof(slotBuf));
  put32(slotBuf, SLOT_MAGIC_V2); put32(slotBuf + 4, seq); put32(slotBuf + 8, thr);
  slotBuf[12] = count; slotBuf[13] = c; slotBuf[14] = 2; slotBuf[15] = 0;
  memcpy(slotBuf + SLOT_HDR, src, dataLen);
  uint32_t crc = crc32_update(0, slotBuf, 16);
  crc = crc32_update(crc, slotBuf + SLOT_HDR, dataLen);
  put32(slotBuf + 16, crc);

  uint32_t a = slotAddr(c, target);
  if (!flashEraseSector(a)) return false;
  if (!flashProgram(a, slotBuf, SLOT_HDR + dataLen)) return false;
  if (!slotRead(c, target) || rdSeq != seq || rdCount != count) return false;

  classSeq[c] = seq; slotActive[c] = target;
  tplCount[c] = count; tplThr[c] = thr;
  return true;
}

static bool templatesEraseAll() {
  bool ok = true;
  for (uint8_t c = 0; c < NUM_CLASSES; c++) {
    for (uint8_t s = 0; s < 2; s++) ok &= flashEraseSector(slotAddr(c, s));
  }
  templatesClearRam();
  return ok;
}

// ---- Storage Dashboard stats ----------------------------------------------
struct StorageStats {
  uint8_t  trainedIdentities;
  uint16_t totalTemplates;
  uint16_t catTemplates;
  uint16_t phraseTemplates;
  uint16_t emergTemplates;
  uint32_t payloadBytes;
  uint32_t metadataBytes;
  uint32_t reservedBytes;
  uint32_t freeBytes;
};

static StorageStats getStorageStats() {
  StorageStats st = {0, 0, 0, 0, 0, 0, 0, TPL_RESERVED_B, 0};
  for (uint8_t c = 0; c < NUM_CLASSES; c++) {
    if (tplCount[c] > 0) {
      st.trainedIdentities++;
      st.totalTemplates += tplCount[c];
      if (c < NUM_CATS) st.catTemplates += tplCount[c];
      else if (c < CLS_EMERGENCY) st.phraseTemplates += tplCount[c];
      else st.emergTemplates += tplCount[c];
    }
  }
  st.payloadBytes = (uint32_t)st.totalTemplates * TPL_BYTES;
  st.metadataBytes = (uint32_t)st.trainedIdentities * SLOT_HDR;
  st.freeBytes = (TPL_RESERVED_B > (st.payloadBytes + st.metadataBytes))
                 ? (TPL_RESERVED_B - st.payloadBytes - st.metadataBytes) : 0;
  return st;
}

static uint8_t countTrained() {
  uint8_t n = 0;
  for (uint8_t c = 0; c < NUM_CLASSES; c++) if (tplCount[c]) n++;
  return n;
}
static uint8_t countTrainedPhrases() {
  uint8_t n = 0;
  for (uint8_t c = PHRASE_CLS_BASE; c < CLS_EMERGENCY; c++) if (tplCount[c]) n++;
  return n;
}
static uint8_t countTrainedCats() {
  uint8_t n = 0;
  for (uint8_t c = 0; c < NUM_CATS; c++) if (tplCount[c]) n++;
  return n;
}

#endif
