#ifndef I2C_SAFE_H
#define I2C_SAFE_H

#include <Arduino.h>
#include <Wire.h>

// Timeout-bounded I2C0 helper for VEGA ARIES v3 (THEJAS32).
// Prevents permanent CPU hangs caused by unbounded polling loops in Wire.cpp
// when loose wires or bus noise occur during sensor motion.

#define I2C_TIMEOUT_US 3000UL

static uint32_t i2cClockHz = 100000UL;
static uint32_t i2cTimeoutCount = 0;
static uint32_t i2cNackCount = 0;

static inline bool i2cWaitSet(uint8_t reg, uint32_t mask, uint32_t timeoutUs) {
  uint32_t t0 = micros();
  while ((IIC_REG(0, reg) & mask) != mask) {
    if ((uint32_t)(micros() - t0) >= timeoutUs) return false;
  }
  return true;
}

static inline bool i2cWaitClr(uint8_t reg, uint32_t mask, uint32_t timeoutUs) {
  uint32_t t0 = micros();
  while ((IIC_REG(0, reg) & mask) == mask) {
    if ((uint32_t)(micros() - t0) >= timeoutUs) return false;
  }
  return true;
}

static inline void i2cRecover() {
  IIC_REG(0, IIC_REG_TxCLR) = 0xFF;
  IIC_REG(0, IIC_REG_CR) = 0x02; // attempt STOP
  __asm__ __volatile__ ("fence");
  delayMicroseconds(50);
  Wire.begin();
  Wire.setClock(i2cClockHz);
}

static inline void i2cSafeInit(uint32_t clockHz) {
  i2cClockHz = clockHz;
  Wire.begin();
  Wire.setClock(clockHz);
}

// Returns 0 on success, 1 = timeout, 2 = NACK addr, 3 = NACK data
static uint8_t i2cSafeWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
  IIC_REG(0, IIC_REG_TxCLR) = 0xFF;
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_TxFFE | IIC_SR0_TxC, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return 1;
  }

  IIC_REG(0, IIC_REG_CR) = 0x01; // START for write
  __asm__ __volatile__ ("fence");
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_STAS, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return 1;
  }

  IIC_REG(0, IIC_REG_TxFF) = (uint8_t)((addr << 1) | IIC_WRITE);
  __asm__ __volatile__ ("fence");
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_TxC, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return 1;
  }
  if (IIC_REG(0, IIC_REG_SR1) & IIC_SR1_NACK) {
    i2cNackCount++;
    i2cWaitSet(IIC_REG_SR0, IIC_SR0_STPS, I2C_TIMEOUT_US);
    return 2;
  }

  const uint8_t payload[2] = { reg, val };
  for (uint8_t i = 0; i < 2; i++) {
    if (!i2cWaitClr(IIC_REG_SR0, IIC_SR0_TxFFF, I2C_TIMEOUT_US)) {
      i2cTimeoutCount++;
      i2cRecover();
      return 1;
    }
    IIC_REG(0, IIC_REG_TxFF) = payload[i];
    __asm__ __volatile__ ("fence");
    if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_TxC, I2C_TIMEOUT_US)) {
      i2cTimeoutCount++;
      i2cRecover();
      return 1;
    }
    if (IIC_REG(0, IIC_REG_SR1) & IIC_SR1_NACK) {
      i2cNackCount++;
      i2cWaitSet(IIC_REG_SR0, IIC_SR0_STPS, I2C_TIMEOUT_US);
      return 3;
    }
  }

  IIC_REG(0, IIC_REG_CR) = 0x02; // STOP
  __asm__ __volatile__ ("fence");
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_STPS, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return 1;
  }
  return 0;
}

// Write an arbitrary buffer (up to 32 bytes) to an I2C device with timeout & recovery.
// Returns 0 on success, 1 = timeout, 2 = NACK addr, 3 = NACK data.
static uint8_t i2cSafeWriteBuf(uint8_t addr, const uint8_t *data, uint8_t len) {
  IIC_REG(0, IIC_REG_TxCLR) = 0xFF;
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_TxFFE | IIC_SR0_TxC, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return 1;
  }
  IIC_REG(0, IIC_REG_CR) = 0x01;
  __asm__ __volatile__ ("fence");
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_STAS, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return 1;
  }
  IIC_REG(0, IIC_REG_TxFF) = (uint8_t)((addr << 1) | IIC_WRITE);
  __asm__ __volatile__ ("fence");
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_TxC, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return 1;
  }
  if (IIC_REG(0, IIC_REG_SR1) & IIC_SR1_NACK) {
    i2cNackCount++;
    i2cWaitSet(IIC_REG_SR0, IIC_SR0_STPS, I2C_TIMEOUT_US);
    return 2;
  }
  for (uint8_t i = 0; i < len; i++) {
    if (!i2cWaitClr(IIC_REG_SR0, IIC_SR0_TxFFF, I2C_TIMEOUT_US)) {
      i2cTimeoutCount++;
      i2cRecover();
      return 1;
    }
    IIC_REG(0, IIC_REG_TxFF) = data[i];
    __asm__ __volatile__ ("fence");
    if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_TxC, I2C_TIMEOUT_US)) {
      i2cTimeoutCount++;
      i2cRecover();
      return 1;
    }
    if (IIC_REG(0, IIC_REG_SR1) & IIC_SR1_NACK) {
      i2cNackCount++;
      i2cWaitSet(IIC_REG_SR0, IIC_SR0_STPS, I2C_TIMEOUT_US);
      return 3;
    }
  }
  IIC_REG(0, IIC_REG_CR) = 0x02;
  __asm__ __volatile__ ("fence");
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_STPS, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return 1;
  }
  return 0;
}

// Returns true on success (len bytes read into buf), false on NACK/timeout.
static bool i2cSafeReadBytes(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
  if (len == 0 || len > 31) return false;

  // Phase 1: write register pointer + STOP
  IIC_REG(0, IIC_REG_TxCLR) = 0xFF;
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_TxFFE | IIC_SR0_TxC, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return false;
  }

  IIC_REG(0, IIC_REG_CR) = 0x01; // START
  __asm__ __volatile__ ("fence");
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_STAS, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return false;
  }

  IIC_REG(0, IIC_REG_TxFF) = (uint8_t)((addr << 1) | IIC_WRITE);
  __asm__ __volatile__ ("fence");
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_TxC, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return false;
  }
  if (IIC_REG(0, IIC_REG_SR1) & IIC_SR1_NACK) {
    i2cNackCount++;
    i2cWaitSet(IIC_REG_SR0, IIC_SR0_STPS, I2C_TIMEOUT_US);
    return false;
  }

  IIC_REG(0, IIC_REG_TxFF) = reg;
  __asm__ __volatile__ ("fence");
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_TxC, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return false;
  }
  if (IIC_REG(0, IIC_REG_SR1) & IIC_SR1_NACK) {
    i2cNackCount++;
    i2cWaitSet(IIC_REG_SR0, IIC_SR0_STPS, I2C_TIMEOUT_US);
    return false;
  }

  IIC_REG(0, IIC_REG_CR) = 0x02; // STOP
  __asm__ __volatile__ ("fence");
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_STPS, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return false;
  }

  // Phase 2: read `len` bytes
  IIC_REG(0, IIC_REG_CR) = (uint32_t)(((uint32_t)len << 2) | 0x01); // START + read length
  __asm__ __volatile__ ("fence");
  if (!i2cWaitClr(IIC_REG_SR0, IIC_SR0_TxFFF, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return false;
  }

  IIC_REG(0, IIC_REG_TxFF) = (uint8_t)((addr << 1) | IIC_READ);
  __asm__ __volatile__ ("fence");
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_TxC, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return false;
  }
  if (IIC_REG(0, IIC_REG_SR1) & IIC_SR1_NACK) {
    i2cNackCount++;
    i2cWaitSet(IIC_REG_SR0, IIC_SR0_STPS, I2C_TIMEOUT_US);
    return false;
  }

  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_RxC, I2C_TIMEOUT_US * 2UL)) {
    i2cTimeoutCount++;
    i2cRecover();
    return false;
  }

  for (uint8_t i = 0; i < len; i++) {
    if (!i2cWaitClr(IIC_REG_SR0, IIC_SR0_RxFFE, I2C_TIMEOUT_US)) {
      i2cTimeoutCount++;
      i2cRecover();
      return false;
    }
    buf[i] = (uint8_t)(IIC_REG(0, IIC_REG_RxFF) & 0xFF);
  }

  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_STPS, I2C_TIMEOUT_US)) {
    i2cTimeoutCount++;
    i2cRecover();
    return false;
  }

  IIC_REG(0, IIC_REG_CR) = 0x02; // STOP
  __asm__ __volatile__ ("fence");
  i2cWaitSet(IIC_REG_SR0, IIC_SR0_STPS, I2C_TIMEOUT_US);
  return true;
}

static inline bool i2cSafePing(uint8_t addr) {
  uint8_t dummy = 0;
  // Probe by reading 1 byte from reg 0x00 or just address write
  IIC_REG(0, IIC_REG_TxCLR) = 0xFF;
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_TxFFE | IIC_SR0_TxC, I2C_TIMEOUT_US)) {
    i2cRecover();
    return false;
  }
  IIC_REG(0, IIC_REG_CR) = 0x01;
  __asm__ __volatile__ ("fence");
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_STAS, I2C_TIMEOUT_US)) {
    i2cRecover();
    return false;
  }
  IIC_REG(0, IIC_REG_TxFF) = (uint8_t)((addr << 1) | IIC_WRITE);
  __asm__ __volatile__ ("fence");
  if (!i2cWaitSet(IIC_REG_SR0, IIC_SR0_TxC, I2C_TIMEOUT_US)) {
    i2cRecover();
    return false;
  }
  bool nack = (IIC_REG(0, IIC_REG_SR1) & IIC_SR1_NACK) != 0;
  if (nack) {
    i2cWaitSet(IIC_REG_SR0, IIC_SR0_STPS, I2C_TIMEOUT_US);
    return false;
  }
  IIC_REG(0, IIC_REG_CR) = 0x02;
  __asm__ __volatile__ ("fence");
  i2cWaitSet(IIC_REG_SR0, IIC_SR0_STPS, I2C_TIMEOUT_US);
  (void)dummy;
  return true;
}

#endif
