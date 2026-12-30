#pragma once

#include <Arduino.h>

// HH12 / AS5045 magnetischer Absolutgeber (12 Bit SSI-ähnlich per Bitbang).
// Code adaptiert von: http://www.madscientisthut.com/forum_php/viewtopic.php?f=11&t=7
// Updated 2015-02-07 for 12 bit readings - Thanks Johan PA3FPQ

#ifndef HH12_DELAY_US_DEFAULT
#define HH12_DELAY_US_DEFAULT 100
#endif

class HH12 {
public:
  HH12();

  // Pins: CLK Ausgang, CS Ausgang, DATA Eingang. halfPeriodUs = Halbe Taktperiode.
  void initialize(int clockPin, int csPin, int dataPin,
                  uint16_t halfPeriodUs = HH12_DELAY_US_DEFAULT);

  // 12-Bit Rohwinkel (0..4095) und 6-Bit Status. true bei erfolgreichem Bitbang.
  bool readRaw(uint16_t& raw12, uint8_t& status);

  // Winkel in Grad (0..360), nur bei statusOk; sonst letzter Rohwert * Skala.
  float heading();

  // OCF=1, COF=0, und nicht (DECn&&INCn) = Magnet außer Reichweite.
  static bool statusOk(uint8_t st);

  static constexpr uint16_t CPR = 4096;

private:
  int _clockPin = -1;
  int _csPin = -1;
  int _dataPin = -1;
  uint16_t _halfPeriodUs = HH12_DELAY_US_DEFAULT;
};
