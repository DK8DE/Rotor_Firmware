#include "HH12.h"

// Statusbits (AS5045, untere 6 Bits nach dem 12-Bit-Winkel):
// bit0 unused/parity-related, bit1 DECn, bit2 INCn, bit3 LIN, bit4 COF, bit5 OCF
static constexpr uint8_t HH12_ST_DECn = 0x02;
static constexpr uint8_t HH12_ST_INCn = 0x04;
static constexpr uint8_t HH12_ST_COF  = 0x10;
static constexpr uint8_t HH12_ST_OCF  = 0x20;

HH12::HH12() {}

void HH12::initialize(int clockPin, int csPin, int dataPin, uint16_t halfPeriodUs) {
  _clockPin = clockPin;
  _csPin = csPin;
  _dataPin = dataPin;
  _halfPeriodUs = (halfPeriodUs > 0) ? halfPeriodUs : HH12_DELAY_US_DEFAULT;

  if (_clockPin < 0 || _csPin < 0 || _dataPin < 0) return;

  pinMode(_clockPin, OUTPUT);
  pinMode(_csPin, OUTPUT);
  pinMode(_dataPin, INPUT);

  digitalWrite(_csPin, HIGH);
  digitalWrite(_clockPin, HIGH);
}

bool HH12::statusOk(uint8_t st) {
  // OCF muss 1 sein (Startup fertig), COF 0 (kein Cordic-Overflow).
  if ((st & HH12_ST_OCF) == 0) return false;
  if ((st & HH12_ST_COF) != 0) return false;
  // DECn und INCn gleichzeitig = Magnet außer Reichweite
  if ((st & HH12_ST_DECn) && (st & HH12_ST_INCn)) return false;
  return true;
}

bool HH12::readRaw(uint16_t& raw12, uint8_t& status) {
  if (_clockPin < 0 || _csPin < 0 || _dataPin < 0) {
    raw12 = 0;
    status = 0;
    return false;
  }

  const uint16_t dly = _halfPeriodUs;
  uint32_t packed = 0;

  digitalWrite(_csPin, HIGH);
  digitalWrite(_clockPin, HIGH);
  digitalWrite(_csPin, LOW); // Start Transfer
  delayMicroseconds(dly);
  digitalWrite(_clockPin, LOW);
  delayMicroseconds(dly);

  // 18 Takte: 12 Winkelbits + 6 Statusbits
  for (int x = 0; x < 18; x++) {
    digitalWrite(_clockPin, HIGH);
    delayMicroseconds(dly);
    const int bit = digitalRead(_dataPin);
    packed = (packed << 1) | (uint32_t)(bit ? 1u : 0u);
    digitalWrite(_clockPin, LOW);
    delayMicroseconds(dly);
  }

  digitalWrite(_csPin, HIGH);
  digitalWrite(_clockPin, HIGH);

  // Bits 17..6 = Winkel (12 Bit), Bits 5..0 = Status
  raw12 = (uint16_t)((packed >> 6) & 0x0FFFu);
  status = (uint8_t)(packed & 0x3Fu);
  return true;
}

float HH12::heading() {
  uint16_t raw = 0;
  uint8_t st = 0;
  if (!readRaw(raw, st)) return 0.0f;
  // 360/4096 ≈ 0.087890625
  return (float)raw * (360.0f / (float)CPR);
}
