#pragma once

#include <Arduino.h>
#include "UltraEncoderPCNT.h"

/*
  EncoderAxis
  ----------
  Kapselt UltraEncoderPCNT (Typ 1/2), TWK_KBE58_SSI (Typ 3), Inklinometer (Typ 4)
  oder HH12/AS5045 (Typ 5):
  - Raw Counts (Steps) und korrigierte Counts (Steps) (bei Z-Korrektur)
  - Grad-Umrechnung auf Basis countsPerRevActual
    - Typ 1/2: logisch 0..axisMaxDeg01 (Default 360°); die beim Homing gelernten
      Counts (Endschalter zu Endschalter) werden auf axisMaxDeg01 verteilt, nicht
      fest auf 360° — ein per SETMAXDG auf z.B. 180° begrenzter Rotor (Elevation)
      nutzt so seinen realen mechanischen Hub vollstaendig aus.
    - Typ 3 (SSI): logisch 0..axisMaxDeg01 (Default 360°, bis 720° mit Turn-Zähler 0/1);
      liefert einen echten Absolutwert, axisMaxDeg01 wirkt hier nur als Clamp.
    - Typ 4 (Inklinometer): Absolutwinkel vom Sensor am Wind-RS485; Default 0..90°.
    - Typ 5 (HH12): Absolutwinkel magnetisch (CLK/DATA/CS); Default 0..90°, Soft-Zero.
  - Z-Statistik (Pulse count, dz_steps, dz_us, z_error, offset)
  - Konfiguration fuer Ringencoder (OUTPUT), Motorencoder (MOTOR), SSI, Inklinometer, HH12
*/

// WICHTIG (RS485-Protokoll):
// - ENCTYPE_MOTOR_AXIS     = 1
// - ENCTYPE_RING_OUTPUT    = 2
// - ENCTYPE_ABSOLUTE_SSI   = 3
// - ENCTYPE_INCLINOMETER   = 4  (Inklinometer am Wind-RS485, Elevation)
// - ENCTYPE_HH12           = 5  (HH12/AS5045 magnetisch, Elevation)
// Hintergrund:
// - Der EncoderType ist per RS485/EEPROM konfigurierbar.
// - Die Mapping-Werte sind absichtlich NICHT 0/1, damit ein alter/ungesetzter
//   Wert (0) im EEPROM/NVS eindeutig erkannt werden kann.
enum EncoderType : uint8_t {
  ENCTYPE_MOTOR_AXIS    = 1,  // Encoder auf Motorachse
  ENCTYPE_RING_OUTPUT   = 2,  // Encoder auf Abtrieb/Ring
  ENCTYPE_ABSOLUTE_SSI  = 3,  // TWK KBE58 SSI-Absolutencoder (kein A/B/Z)
  ENCTYPE_INCLINOMETER  = 4,  // Inklinometer IIS2ICLX (Serial2 / Wind-Bus)
  ENCTYPE_HH12          = 5   // HH12 / AS5045 (CLK/DATA/CS Bitbang)
};

struct EncoderAxisConfig {
  // Pins A/B (nur PCNT Typ 1/2)
  int pinA = -1;
  int pinB = -1;

  // UltraEncoder Mode
  UltraEncoderMode mode = ULTRA_MODE_SINGLE;

  // PCNT / Task
  uint8_t cpuCore = 0;
  uint32_t serviceIntervalUs = 1000;
  uint32_t glitchNs = 200;

  // Z (optional, nur Typ 2)
  bool zEnabled = false;
  uint8_t zPin = 255;
  bool zActiveHigh = true;

  // Z Filter
  uint32_t zMinIntervalUs = 2000;
  long zMinAbsStepsBetween = 50;

  // Z-Korrektur (optional)
  bool zCorrEnabled = false;
  long zExpectedStepsBetweenZ = 500;
  long zMaxAbsErrorSteps = 20;
  float zCorrGain = 1.0f;

  // SSI (nur Typ 3) — Defaults RD130-Verdrahtung
  int ssiClockPin = 8;
  int ssiDataPin = 9;
  int ssiZeroPin = 4;
  uint32_t ssiSpiFreqHz = 100000;
  uint32_t ssiBgIntervalMs = 10;
  uint32_t ssiZeroPulseMs = 200;
  bool ssiInvertDirection = false; // Raw-SSI nicht spiegeln: positive Bewegung muss Position erhoehen

  // SSI: logischer Abtriebswinkel = Encoder-Winkel * num / den.
  // RD130: Encoder-Welle und Abtriebsachse laufen 1:1.
  uint16_t ssiAngleScaleNum = 1;
  uint16_t ssiAngleScaleDen = 1;

  // HH12 (nur Typ 5) — Defaults: CLK 10, DATA 11, CS 5
  int hh12ClkPin = 10;
  int hh12DataPin = 11;
  int hh12CsPin = 5;
  uint16_t hh12ZeroRaw = 0;      // Soft-Zero (0..4095)
  uint16_t hh12MountDeg = 0;     // SETINCMOUNT: 0/90/180/270
  int32_t hh12CalDeg01 = 0;      // SETINCCAL Feinoffset (−18000..18000)
  bool hh12Lim180 = false;       // SETINCLIM180 Soft-Limit 0..180
  uint32_t hh12IntervalMs = 10;  // Poll-Intervall Hintergrund-Task
  uint16_t hh12HalfPeriodUs = 100;

  // Umrechnung (wird durch Homing gelernt bei Typ 1/2; bei Typ 3 fest 4096;
  // Typ 4/5: synthetisch 1 Count = 0,01°)
  int32_t countsPerRevActual = 0;

  // Typ 4: HalBoard fuer Inklinometer-Cache (nicht owned)
  class HalBoard* inclinoBoard = nullptr;

  // Bereichs-Offset (Deg01) — nur Typ 1/2 (Endschalter-Versatz)
  int32_t rangeDegOffsetDeg01 = 0;

  // Logisches Achsmaximum (Deg01). Typ 1/2: typisch 36000.
  // Typ 3: bis 72000 (zwei Umdrehungen via Turn-Zähler 0/1).
  // Typ 4/5: Default 9000 (Elevation 0..90°).
  int32_t axisMaxDeg01 = 36000;

  EncoderType encType = ENCTYPE_MOTOR_AXIS;
};

struct EncoderZStats {
  bool enabled = false;
  uint32_t zCount = 0;
  long dzSteps = 0;
  uint32_t dzUs = 0;
  long zErrSteps = 0;
  long corrOffsetSteps = 0;
};

class EncoderAxis {
public:
  EncoderAxis();
  ~EncoderAxis();

  bool begin(const EncoderAxisConfig& cfg);
  void stop();

  void update();

  bool isAbsoluteSsi() const { return _cfg.encType == ENCTYPE_ABSOLUTE_SSI; }
  bool isInclinometer() const { return _cfg.encType == ENCTYPE_INCLINOMETER; }
  bool isHh12() const { return _cfg.encType == ENCTYPE_HH12; }
  bool isAbsoluteType() const {
    return _cfg.encType == ENCTYPE_ABSOLUTE_SSI ||
           _cfg.encType == ENCTYPE_INCLINOMETER ||
           _cfg.encType == ENCTYPE_HH12;
  }
  bool isSsiValid() const { return _ssiValid; }
  // Typ 4: frischer Inklinometer-Winkel (HalBoard-Cache)
  bool isInclinoValid() const;
  // Typ 5: letzte gültige HH12-Messung < 200 ms
  bool isHh12Valid() const;

  EncoderAxisConfig getConfig() const { return _cfg; }
  void setCountsPerRevActual(int32_t cpr);
  int32_t getCountsPerRevActual() const { return _cfg.countsPerRevActual; }

  int32_t getCountsPerRevEffective() const;

  void setRangeDegOffsetDeg01(int32_t offDeg01);
  int32_t getRangeDegOffsetDeg01() const { return _cfg.rangeDegOffsetDeg01; }

  void setAxisMaxDeg01(int32_t maxDeg01);
  int32_t getAxisMaxDeg01() const { return _cfg.axisMaxDeg01; }

  void setEncoderType(EncoderType t);
  EncoderType getEncoderType() const { return _cfg.encType; }

  // Encoder-Richtung invertieren (Typ 1/2: Vorzeichen Counts/Deg01;
  // Typ 3: ssiInvertDirection; Typ 4: ignoriert — SETINCINVROT am Sensor;
  // Typ 5: Soft-Invert um Zero).
  void setInvertDirection(bool invert);
  bool getInvertDirection() const { return _invertDirection; }

  long getCountsRaw() const;
  long getCountsCorrected() const;
  long getCountsDefault() const;

  // SSI: fortlaufende Counts über die Wrap-Grenze (turn * cpr + position)
  long getCountsExtended() const;

  void setCountsZero();
  void setCounts(long newCounts);

  // SSI-Hardware-Zero (SET0-Pin); Typ 5: Soft-Zero aus aktueller Rohposition
  bool setEncZero();

  // Typ 5 Soft-Zero / Diagnose / INC-Pipeline
  void setHh12ZeroRaw(uint16_t zeroRaw);
  uint16_t getHh12ZeroRaw() const { return _cfg.hh12ZeroRaw; }
  void setHh12MountDeg(uint16_t mountDeg);
  uint16_t getHh12MountDeg() const { return _cfg.hh12MountDeg; }
  void setHh12CalDeg01(int32_t calDeg01);
  int32_t getHh12CalDeg01() const { return _cfg.hh12CalDeg01; }
  void setHh12Lim180(bool en);
  bool getHh12Lim180() const { return _cfg.hh12Lim180; }
  bool getHh12Raw(uint16_t& raw12, uint8_t& status) const;
  uint32_t getHh12ErrCount() const;

  // SSI-Turn-Zähler (0/1) für logischen Bereich > 360°
  // Sicherheitskritisch: nach Wrap sofort NVS-persistieren (sonst Reboot → Rohwinkel).
  uint8_t getSsiTurn() const { return _ssiTurn; }
  void setSsiTurn(uint8_t turn);           // Laufzeit / RS485 — markiert Dirty
  void loadSsiTurn(uint8_t turn);          // Boot aus NVS — ohne Dirty
  // Dirty nach kurzer Entprellung (~50 ms) melden — auch während Bewegung
  bool consumeSsiTurnDirty(uint32_t nowMs, bool standstill = true);
  void clearSsiTurnDirty();                // nach erfolgreichem NVS-Write

  // clampToAxis=true: auf [0..amax] begrenzen (Normalbetrieb).
  // false: Rohwinkel aus Counts (Setup/Einmessen, auch negativ / >amax).
  bool getPositionDeg01(int32_t& outDeg01, bool clampToAxis = true) const;
  bool deg01ToCounts(int32_t deg01, int32_t& outCounts) const;
  // SSI: Ziel in fortlaufende Counts (inkl. Turn)
  bool deg01ToCountsExtended(int32_t deg01, int32_t& outCounts) const;

  EncoderZStats getZStats() const;

private:
  bool beginPcnt();
  bool beginSsi();
  bool beginInclino();
  bool beginHh12();

  void applySsiPosition_(uint32_t newPos);
  void markSsiTurnDirty_();
  int32_t ssiOverlapDeg01_() const;
  int32_t ssiRawDeg01FromCounts_(uint32_t counts) const;

  // Typ 5: Deg01 aus Raw (mit Zero/Invert/Sign-Fold), ohne Axis-Clamp
  bool hh12Deg01FromRaw_(uint16_t raw, int32_t& outDeg01) const;

  EncoderAxisConfig _cfg;
  UltraEncoderPCNT* _enc = nullptr;
  class TWK_KBE58_SSI* _ssi = nullptr;
  class HH12* _hh12 = nullptr;
  bool _invertDirection = false; // Typ 1/2 Getter-Negation; Typ 3 via ssiInvertDirection; Typ 5 Soft
  bool _ssiValid = false;
  uint32_t _ssiPosition = 0;
  uint32_t _ssiLastReadCounter = 0;

  // SSI Mehrumdrehung (0 = 0..360°, 1 = 360..axisMax)
  uint8_t _ssiTurn = 0;
  bool _ssiHavePrevPos = false;
  bool _ssiTurnDirty = false;
  uint32_t _ssiTurnChangedMs = 0;

  // HH12 Hintergrund-Cache
  TaskHandle_t _hh12Task = nullptr;
  portMUX_TYPE _hh12Mux = portMUX_INITIALIZER_UNLOCKED;
  uint16_t _hh12Raw = 0;
  uint8_t _hh12Status = 0;
  uint32_t _hh12LastOkMs = 0;
  uint32_t _hh12ErrCount = 0;
  volatile bool _hh12StopReq = false;

  static void hh12TaskTrampoline_(void* arg);
  void hh12TaskLoop_();
};
