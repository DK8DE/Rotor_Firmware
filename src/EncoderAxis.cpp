#include "EncoderAxis.h"
#include "HalBoard.h"

#include <TWK_KBE58_SSI.h>
#include <HH12.h>

// Sicherheitskritisch: Turn muss möglichst sofort in NVS, sonst zeigt ein
// Neustart im Überdrehbereich (z.B. 382°) nur den Rohwinkel (22°).
// Kurze Entprellung nur gegen Wrap-Flattern an der 0/360-Grenze.
static const uint32_t kSsiTurnPersistDebounceMs = 50;
static const uint32_t kHh12ValidTimeoutMs = 200;

static int32_t clampI32(int32_t v, int32_t lo, int32_t hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static uint32_t mapSsiPositionLogical(uint32_t rawPos, int32_t cpr, bool invert) {
  if (cpr <= 0) return rawPos;
  const uint32_t ucpr = (uint32_t)cpr;
  const uint32_t p = rawPos % ucpr;
  if (!invert) return p;
  return (ucpr - p) % ucpr;
}

EncoderAxis::EncoderAxis() {
}

EncoderAxis::~EncoderAxis() {
  stop();
}

bool EncoderAxis::begin(const EncoderAxisConfig& cfg) {
  stop();
  _cfg = cfg;
  if (_cfg.axisMaxDeg01 < 0) _cfg.axisMaxDeg01 = 0;
  _ssiValid = false;
  _ssiPosition = 0;
  _ssiLastReadCounter = 0;
  _ssiHavePrevPos = false;
  // _ssiTurn bleibt unverändert, wenn setSsiTurn() nach begin() aufgerufen wird;
  // hier auf 0 zurücksetzen und Caller lädt ggf. aus NVS.
  _ssiTurn = 0;
  _ssiTurnDirty = false;
  _ssiTurnChangedMs = 0;

  if (_cfg.encType == ENCTYPE_ABSOLUTE_SSI) {
    return beginSsi();
  }
  if (_cfg.encType == ENCTYPE_INCLINOMETER) {
    return beginInclino();
  }
  if (_cfg.encType == ENCTYPE_HH12) {
    return beginHh12();
  }
  return beginPcnt();
}

bool EncoderAxis::beginInclino() {
  if (!_cfg.inclinoBoard) {
    return false;
  }
  // Synthetische Counts: 1 Count = 0,01° (= 1 Deg01).
  // CPR = 36000, damit Motion-Deg-pro-Count (36000/cpr) = 1 Deg01 bleibt.
  if (_cfg.countsPerRevActual <= 0) {
    _cfg.countsPerRevActual = 36000;
  }
  if (_cfg.axisMaxDeg01 <= 0) {
    _cfg.axisMaxDeg01 = 9000;
  }
  return true;
}

bool EncoderAxis::isInclinoValid() const {
  if (_cfg.encType != ENCTYPE_INCLINOMETER || !_cfg.inclinoBoard) {
    return false;
  }
  return _cfg.inclinoBoard->isInclinoValid();
}

bool EncoderAxis::isHh12Valid() const {
  if (_cfg.encType != ENCTYPE_HH12 || !_hh12) return false;
  portENTER_CRITICAL(const_cast<portMUX_TYPE*>(&_hh12Mux));
  const uint32_t lastOk = _hh12LastOkMs;
  portEXIT_CRITICAL(const_cast<portMUX_TYPE*>(&_hh12Mux));
  if (lastOk == 0) return false;
  return ((uint32_t)(millis() - lastOk) < kHh12ValidTimeoutMs);
}

void EncoderAxis::hh12TaskTrampoline_(void* arg) {
  static_cast<EncoderAxis*>(arg)->hh12TaskLoop_();
}

void EncoderAxis::hh12TaskLoop_() {
  const uint32_t intervalMs =
      (_cfg.hh12IntervalMs > 0) ? _cfg.hh12IntervalMs : 10u;
  while (!_hh12StopReq) {
    const uint32_t t0 = millis();
    if (_hh12) {
      uint16_t raw = 0;
      uint8_t st = 0;
      const bool ok = _hh12->readRaw(raw, st);
      portENTER_CRITICAL(&_hh12Mux);
      if (ok && HH12::statusOk(st)) {
        _hh12Raw = raw;
        _hh12Status = st;
        _hh12LastOkMs = millis();
      } else {
        _hh12ErrCount++;
        if (ok) {
          _hh12Status = st;
        }
      }
      portEXIT_CRITICAL(&_hh12Mux);
    }
    const uint32_t elapsed = (uint32_t)(millis() - t0);
    const uint32_t wait = (elapsed < intervalMs) ? (intervalMs - elapsed) : 1u;
    vTaskDelay(pdMS_TO_TICKS(wait));
  }
  _hh12Task = nullptr;
  vTaskDelete(nullptr);
}

bool EncoderAxis::beginHh12() {
  if (_cfg.hh12ClkPin < 0 || _cfg.hh12DataPin < 0 || _cfg.hh12CsPin < 0) {
    return false;
  }

  // Synthetische Counts: 1 Count = 0,01° (= 1 Deg01), wie Typ 4.
  if (_cfg.countsPerRevActual <= 0) {
    _cfg.countsPerRevActual = 36000;
  }
  if (_cfg.axisMaxDeg01 <= 0) {
    _cfg.axisMaxDeg01 = 9000;
  }
  if (_cfg.hh12ZeroRaw >= HH12::CPR) {
    _cfg.hh12ZeroRaw = (uint16_t)(_cfg.hh12ZeroRaw % HH12::CPR);
  }

  _hh12 = new HH12();
  if (!_hh12) return false;
  _hh12->initialize(_cfg.hh12ClkPin, _cfg.hh12CsPin, _cfg.hh12DataPin,
                    _cfg.hh12HalfPeriodUs);

  _hh12Raw = 0;
  _hh12Status = 0;
  _hh12LastOkMs = 0;
  _hh12ErrCount = 0;
  _hh12StopReq = false;

  // Core 0: Bitbang blockiert ~4 ms / Lesezyklus — nicht Core 1 (Motion/Safety).
  const BaseType_t created = xTaskCreatePinnedToCore(
      hh12TaskTrampoline_, "hh12", 3072, this, 1, &_hh12Task, 0);
  if (created != pdPASS) {
    delete _hh12;
    _hh12 = nullptr;
    _hh12Task = nullptr;
    return false;
  }
  return true;
}

// Elevation-Normalisierung fuer HH12:
// - 0…180°: Normalbetrieb
// - 180…270°: Ueberfahrt ueber Soft-Max — positiv lassen (LIM180 → 180, sonst
//   amax-Clamp). Frueher >180° → negativ: Firmware sah ~0° statt ~180° und
//   fuhr bei SETPOSDG Richtung 0 vorwaerts statt rueckwaerts.
// - 270…360°: Wrap knapp unter Null → negativ (z. B. 359,7° → −0,3°)
static void normalizeHh12ElevationDeg01_(int32_t& deg01) {
  while (deg01 > 27000) deg01 -= 36000;
  while (deg01 < -9000) deg01 += 36000;
}

bool EncoderAxis::hh12Deg01FromRaw_(uint16_t raw, int32_t& outDeg01) const {
  const uint16_t cpr = HH12::CPR;
  const uint16_t zero = (_cfg.hh12ZeroRaw < cpr) ? _cfg.hh12ZeroRaw : 0;
  uint16_t delta;
  if (_invertDirection) {
    delta = (uint16_t)((zero + cpr - (raw % cpr)) % cpr);
  } else {
    delta = (uint16_t)(((raw % cpr) + cpr - zero) % cpr);
  }
  // deg01 = delta * 36000 / 4096
  int32_t deg01 = (int32_t)(((int64_t)delta * 36000LL) / (int64_t)cpr);
  normalizeHh12ElevationDeg01_(deg01);

  // SETINCMOUNT: 0/90/180/270 nach Soft-Zero/Invert
  const uint16_t mount = _cfg.hh12MountDeg;
  if (mount == 90 || mount == 180 || mount == 270) {
    deg01 += (int32_t)mount * 100;
    normalizeHh12ElevationDeg01_(deg01);
  }

  // SETINCCAL Feinoffset
  deg01 += _cfg.hh12CalDeg01;
  normalizeHh12ElevationDeg01_(deg01);

  outDeg01 = deg01;
  return true;
}

static int32_t applyHh12Lim180_(int32_t deg01) {
  // Wie Typ-4-Doku: >180…≤270 → 180, >270…<360 bzw. negativer Wrap → 0
  // Eingang nach Sign-Fold typisch −18000..18000.
  if (deg01 < 0) {
    // negativ = knapp unter Null / Wrap → 0
    return 0;
  }
  if (deg01 > 18000) {
    // >180° (falls ungefoldet): 180…270 → 180, darüber → 0
    if (deg01 <= 27000) return 18000;
    return 0;
  }
  return deg01;
}

bool EncoderAxis::beginPcnt() {
  if (_cfg.pinA < 0 || _cfg.pinB < 0) {
    return false;
  }

  _enc = new UltraEncoderPCNT(_cfg.pinA, _cfg.pinB, _cfg.mode, _cfg.cpuCore, _cfg.serviceIntervalUs);
  if (!_enc) {
    return false;
  }

  if (!_enc->begin(0, 0.0f, 0, _cfg.glitchNs)) {
    delete _enc;
    _enc = nullptr;
    return false;
  }

  if (_cfg.zEnabled && _cfg.zPin != 255) {
    _enc->attachZ(_cfg.zPin, _cfg.zActiveHigh);
    _enc->configureZFilter(_cfg.zMinIntervalUs, _cfg.zMinAbsStepsBetween);

    if (_cfg.zCorrEnabled) {
      _enc->enableZDistanceCorrection(true, _cfg.zExpectedStepsBetweenZ, _cfg.zMaxAbsErrorSteps, _cfg.zCorrGain);
    } else {
      _enc->enableZDistanceCorrection(false, 0, 0, 0.0f);
    }
  }

  _enc->setPositionSteps(0);
  return true;
}

bool EncoderAxis::beginSsi() {
#if !defined(ESP32)
  (void)_cfg;
  return false;
#else
  if (_cfg.ssiClockPin < 0 || _cfg.ssiDataPin < 0) {
    return false;
  }

  _ssi = new TWK_KBE58_SSI((uint8_t)_cfg.ssiClockPin, (uint8_t)_cfg.ssiDataPin);
  if (!_ssi) {
    return false;
  }

  _ssi->setSpiMode(SPI_MODE3);

  if (!_ssi->beginESP32PreciseSPI((uint8_t)_cfg.ssiClockPin, (uint8_t)_cfg.ssiDataPin, _cfg.ssiSpiFreqHz)) {
    delete _ssi;
    _ssi = nullptr;
    return false;
  }

  _ssi->setRawBitShift(0);
  _ssi->setFramePauseUs(80);

  if (_cfg.ssiZeroPin >= 0) {
    pinMode((uint8_t)_cfg.ssiZeroPin, OUTPUT);
    digitalWrite((uint8_t)_cfg.ssiZeroPin, HIGH);
    _ssi->configureZeroPin((int8_t)_cfg.ssiZeroPin, _cfg.ssiZeroPulseMs);
  }

  if (!_ssi->startBackgroundRead(_cfg.ssiBgIntervalMs, 1)) {
    delete _ssi;
    _ssi = nullptr;
    return false;
  }

  const uint32_t spr = _ssi->stepsPerRevolution();
  _cfg.countsPerRevActual = (spr > 0) ? (int32_t)spr : 4096;
  return true;
#endif
}

void EncoderAxis::stop() {
  if (_hh12Task) {
    _hh12StopReq = true;
    // Warte bis Task sich selbst löscht (max ~500 ms)
    for (int i = 0; i < 50 && _hh12Task; i++) {
      vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (_hh12Task) {
      vTaskDelete(_hh12Task);
      _hh12Task = nullptr;
    }
  }
  if (_hh12) {
    delete _hh12;
    _hh12 = nullptr;
  }
  _hh12LastOkMs = 0;

  if (_ssi) {
#if defined(ESP32)
    _ssi->stopBackgroundRead();
#endif
    delete _ssi;
    _ssi = nullptr;
  }
  if (_enc) {
    _enc->stop();
    delete _enc;
    _enc = nullptr;
  }
  _ssiValid = false;
  _ssiPosition = 0;
  _ssiLastReadCounter = 0;
  _ssiHavePrevPos = false;
}

int32_t EncoderAxis::ssiOverlapDeg01_() const {
  const int32_t amax = (_cfg.axisMaxDeg01 > 0) ? _cfg.axisMaxDeg01 : 36000;
  int32_t overlap = amax - 36000;
  if (overlap < 0) overlap = 0;
  return overlap;
}

int32_t EncoderAxis::ssiRawDeg01FromCounts_(uint32_t counts) const {
  const int32_t cpr = _cfg.countsPerRevActual;
  if (cpr <= 0) return 0;
  const int64_t num = (int64_t)counts * 36000LL;
  int32_t shaftDeg01 = (int32_t)(num / (int64_t)cpr);
  const uint16_t scNum = (_cfg.ssiAngleScaleNum > 0) ? _cfg.ssiAngleScaleNum : 1;
  const uint16_t scDen = (_cfg.ssiAngleScaleDen > 0) ? _cfg.ssiAngleScaleDen : 1;
  return (int32_t)(((int64_t)shaftDeg01 * (int64_t)scNum) / (int64_t)scDen);
}

void EncoderAxis::markSsiTurnDirty_() {
  _ssiTurnDirty = true;
  _ssiTurnChangedMs = millis();
}

void EncoderAxis::applySsiPosition_(uint32_t newPos) {
  const int32_t cpr = _cfg.countsPerRevActual;
  if (cpr <= 0) {
    _ssiPosition = newPos;
    _ssiHavePrevPos = true;
    return;
  }

  if (_ssiHavePrevPos) {
    const long d = (long)newPos - (long)_ssiPosition;
    const long half = (long)cpr / 2L;
    uint8_t newTurn = _ssiTurn;
    if (d < -half) {
      // Vorwärts über Wrap (z.B. 4090 -> 10)
      newTurn = 1;
    } else if (d > half) {
      // Rückwärts über Wrap (z.B. 10 -> 4090)
      newTurn = 0;
    }
    if (newTurn != _ssiTurn) {
      _ssiTurn = newTurn;
      markSsiTurnDirty_();
    }
  }

  _ssiPosition = newPos;
  _ssiHavePrevPos = true;

  // Selbstheilung: turn=1 und Rohwert außerhalb Überlappungszone
  // (logisch wäre > axisMax) → unmöglich, Turn zurücksetzen.
  if (_ssiTurn != 0) {
    const int32_t overlap = ssiOverlapDeg01_();
    const int32_t rohDeg01 = ssiRawDeg01FromCounts_(_ssiPosition);
    if (rohDeg01 > overlap) {
      _ssiTurn = 0;
      markSsiTurnDirty_();
    }
  }
}

void EncoderAxis::update() {
  if (!_ssi) return;

#if defined(ESP32)
  _ssi->update();

  const uint32_t readCounter = _ssi->getReadCounter();
  if (readCounter != _ssiLastReadCounter) {
    _ssiLastReadCounter = readCounter;
    const TWK_KBE58_SSI::Reading r = _ssi->getLastReading();
    if (r.valid) {
      _ssiValid = true;
      const uint32_t mapped = mapSsiPositionLogical(r.position, _cfg.countsPerRevActual, _cfg.ssiInvertDirection);
      applySsiPosition_(mapped);
    }
  } else if (_ssi->hasNewReading()) {
    const TWK_KBE58_SSI::Reading r = _ssi->getLastReading();
    if (r.valid) {
      _ssiValid = true;
      const uint32_t mapped = mapSsiPositionLogical(r.position, _cfg.countsPerRevActual, _cfg.ssiInvertDirection);
      applySsiPosition_(mapped);
    }
  }
#endif
}

void EncoderAxis::setCountsPerRevActual(int32_t cpr) {
  if (cpr < 0) cpr = -cpr;
  _cfg.countsPerRevActual = cpr;
}

int32_t EncoderAxis::getCountsPerRevEffective() const {
  if (_cfg.countsPerRevActual <= 0) return 0;

  if (_cfg.encType == ENCTYPE_ABSOLUTE_SSI ||
      _cfg.encType == ENCTYPE_INCLINOMETER ||
      _cfg.encType == ENCTYPE_HH12) {
    return _cfg.countsPerRevActual;
  }

  int32_t off = _cfg.rangeDegOffsetDeg01;
  if (off < 0) off = -off;
  if (off == 0) return _cfg.countsPerRevActual;

  const int64_t num = (int64_t)_cfg.countsPerRevActual * 36000LL;
  const int64_t den = 36000LL + (int64_t)off;
  int32_t eff = (int32_t)(num / den);
  if (eff <= 0) eff = 1;
  if (eff > _cfg.countsPerRevActual) eff = _cfg.countsPerRevActual;
  return eff;
}

void EncoderAxis::setRangeDegOffsetDeg01(int32_t offDeg01) {
  if (offDeg01 < 0) offDeg01 = -offDeg01;
  if (offDeg01 > 9000) offDeg01 = 9000;
  _cfg.rangeDegOffsetDeg01 = offDeg01;
}

void EncoderAxis::setAxisMaxDeg01(int32_t maxDeg01) {
  if (maxDeg01 < 0) maxDeg01 = 0;
  _cfg.axisMaxDeg01 = maxDeg01;
}

void EncoderAxis::setEncoderType(EncoderType t) {
  _cfg.encType = t;
}

void EncoderAxis::setInvertDirection(bool invert) {
  _invertDirection = invert;
  // Typ 3: vorhandenes SSI-Mapping speisen (wird in update() angewendet).
  _cfg.ssiInvertDirection = invert;
}

long EncoderAxis::getCountsRaw() const {
  if (_cfg.encType == ENCTYPE_INCLINOMETER || _cfg.encType == ENCTYPE_HH12) {
    int32_t deg01 = 0;
    if (!getPositionDeg01(deg01)) return 0;
    return (long)deg01;
  }
  if (_ssi) return (long)_ssiPosition; // bereits via ssiInvertDirection gemappt
  if (!_enc) return 0;
  const long c = _enc->getPositionStepsRaw();
  return _invertDirection ? -c : c;
}

long EncoderAxis::getCountsCorrected() const {
  if (_cfg.encType == ENCTYPE_INCLINOMETER || _cfg.encType == ENCTYPE_HH12) {
    return getCountsRaw();
  }
  if (_ssi) return (long)_ssiPosition;
  if (!_enc) return 0;
  const long c = _enc->getPositionStepsCorrected();
  return _invertDirection ? -c : c;
}

long EncoderAxis::getCountsDefault() const {
  if (_cfg.encType == ENCTYPE_INCLINOMETER || _cfg.encType == ENCTYPE_HH12) {
    return getCountsRaw();
  }
  if (_ssi) return (long)_ssiPosition;
  if (!_enc) return 0;
  const long c = _enc->getPositionSteps();
  return _invertDirection ? -c : c;
}

long EncoderAxis::getCountsExtended() const {
  if (!_ssi) {
    return getCountsDefault();
  }
  const int32_t cpr = _cfg.countsPerRevActual;
  if (cpr <= 0) return (long)_ssiPosition;
  return (long)_ssiTurn * (long)cpr + (long)_ssiPosition;
}

void EncoderAxis::setCountsZero() {
  if (_ssi) return;
  if (_cfg.encType == ENCTYPE_INCLINOMETER) return;
  if (_cfg.encType == ENCTYPE_HH12) return;
  if (!_enc) return;
  _enc->setPositionSteps(0);
  _enc->resetZHistory();
}

bool EncoderAxis::setEncZero() {
  // Typ 4: Kalibrierung am Inklinometer-Geraet, kein Soft/HW-Zero hier.
  if (_cfg.encType == ENCTYPE_INCLINOMETER) return false;
  // Typ 5: Soft-Zero = aktuelle Rohposition als 0°
  if (_cfg.encType == ENCTYPE_HH12) {
    if (!isHh12Valid()) return false;
    uint16_t raw = 0;
    uint8_t st = 0;
    if (!getHh12Raw(raw, st)) return false;
    setHh12ZeroRaw(raw);
    return true;
  }
  if (_cfg.encType != ENCTYPE_ABSOLUTE_SSI || !_ssi || _cfg.ssiZeroPin < 0) {
    return false;
  }
#if defined(ESP32)
  _ssi->setZero();
  if (_ssiTurn != 0) {
    _ssiTurn = 0;
    markSsiTurnDirty_();
  }
  return true;
#else
  return false;
#endif
}

void EncoderAxis::setHh12ZeroRaw(uint16_t zeroRaw) {
  _cfg.hh12ZeroRaw = (uint16_t)(zeroRaw % HH12::CPR);
}

void EncoderAxis::setHh12MountDeg(uint16_t mountDeg) {
  if (mountDeg != 0 && mountDeg != 90 && mountDeg != 180 && mountDeg != 270) {
    mountDeg = 0;
  }
  _cfg.hh12MountDeg = mountDeg;
}

void EncoderAxis::setHh12CalDeg01(int32_t calDeg01) {
  if (calDeg01 < -18000) calDeg01 = -18000;
  if (calDeg01 > 18000) calDeg01 = 18000;
  _cfg.hh12CalDeg01 = calDeg01;
}

void EncoderAxis::setHh12Lim180(bool en) {
  _cfg.hh12Lim180 = en;
}

bool EncoderAxis::getHh12Raw(uint16_t& raw12, uint8_t& status) const {
  if (_cfg.encType != ENCTYPE_HH12 || !_hh12) {
    raw12 = 0;
    status = 0;
    return false;
  }
  portENTER_CRITICAL(const_cast<portMUX_TYPE*>(&_hh12Mux));
  raw12 = _hh12Raw;
  status = _hh12Status;
  const uint32_t lastOk = _hh12LastOkMs;
  portEXIT_CRITICAL(const_cast<portMUX_TYPE*>(&_hh12Mux));
  return lastOk != 0;
}

uint32_t EncoderAxis::getHh12ErrCount() const {
  portENTER_CRITICAL(const_cast<portMUX_TYPE*>(&_hh12Mux));
  const uint32_t n = _hh12ErrCount;
  portEXIT_CRITICAL(const_cast<portMUX_TYPE*>(&_hh12Mux));
  return n;
}

void EncoderAxis::setSsiTurn(uint8_t turn) {
  const uint8_t t = (turn != 0) ? 1 : 0;
  if (_ssiTurn == t) return;
  _ssiTurn = t;
  markSsiTurnDirty_();
}

void EncoderAxis::loadSsiTurn(uint8_t turn) {
  _ssiTurn = (turn != 0) ? 1 : 0;
  _ssiTurnDirty = false;
  _ssiTurnChangedMs = 0;
}

bool EncoderAxis::consumeSsiTurnDirty(uint32_t nowMs, bool /*standstill*/) {
  // standstill wird absichtlich ignoriert: Abschalten während der Fahrt
  // darf den Turn nicht verlieren (Kabelbruch-Risiko).
  if (!_ssiTurnDirty) return false;
  if ((uint32_t)(nowMs - _ssiTurnChangedMs) < kSsiTurnPersistDebounceMs) return false;
  return true;
}

void EncoderAxis::clearSsiTurnDirty() {
  _ssiTurnDirty = false;
}

void EncoderAxis::setCounts(long newCounts) {
  if (_cfg.encType == ENCTYPE_INCLINOMETER || _cfg.encType == ENCTYPE_HH12) {
    (void)newCounts;
    return;
  }
  if (_ssi) {
    // _ssiPosition ist logisch (nach Invert-Mapping) — keine zweite Negation.
    if (newCounts < 0) newCounts = 0;
    const int32_t cpr = _cfg.countsPerRevActual;
    if (cpr > 0 && newCounts >= cpr) newCounts = cpr - 1;
    _ssiPosition = (uint32_t)newCounts;
    _ssiHavePrevPos = true;
    return;
  }
  if (!_enc) return;
  // Getter negieren bei Invert → Schreiben ebenfalls spiegeln.
  if (_invertDirection) newCounts = -newCounts;
  _enc->setPositionSteps(newCounts);
  _enc->resetZHistory();
}

bool EncoderAxis::getPositionDeg01(int32_t& outDeg01, bool clampToAxis) const {
  if (_cfg.encType == ENCTYPE_INCLINOMETER) {
    if (!_cfg.inclinoBoard) return false;
    int32_t deg01 = 0;
    if (!_cfg.inclinoBoard->getInclinoDeg01(deg01)) return false;
    const int32_t amax = (_cfg.axisMaxDeg01 > 0) ? _cfg.axisMaxDeg01 : 9000;
    outDeg01 = clampToAxis ? clampI32(deg01, 0, amax) : deg01;
    return true;
  }

  if (_cfg.encType == ENCTYPE_HH12) {
    if (!isHh12Valid()) return false;
    uint16_t raw = 0;
    uint8_t st = 0;
    if (!getHh12Raw(raw, st)) return false;
    int32_t deg01 = 0;
    if (!hh12Deg01FromRaw_(raw, deg01)) return false;
    if (_cfg.hh12Lim180) {
      deg01 = applyHh12Lim180_(deg01);
    }
    const int32_t amax = (_cfg.axisMaxDeg01 > 0) ? _cfg.axisMaxDeg01 : 9000;
    outDeg01 = clampToAxis ? clampI32(deg01, 0, amax) : deg01;
    return true;
  }

  const int32_t cprActual = _cfg.countsPerRevActual;
  if (cprActual <= 0) return false;

  if (_cfg.encType == ENCTYPE_ABSOLUTE_SSI) {
    if (!_ssiValid) return false;
    int32_t deg01 = ssiRawDeg01FromCounts_(_ssiPosition);
    if (_ssiTurn != 0) {
      deg01 += 36000;
    }
    const int32_t amax = (_cfg.axisMaxDeg01 > 0) ? _cfg.axisMaxDeg01 : 36000;
    outDeg01 = clampToAxis ? clampI32(deg01, 0, amax) : deg01;
    return true;
  }

  // Typ 1/2 (PCNT):
  // - amax <= 360°: Homing-CPR (Endschalter zu Endschalter) auf amax strecken
  //   (Elevation / Ein-Umdrehung).
  // - amax > 360° (bis 720°): CPR = eine Homing-Umdrehung = 360° (+DGOFFSET);
  //   Counts koennen bis ~2*CPR laufen.
  const int32_t amax = (_cfg.axisMaxDeg01 > 0) ? _cfg.axisMaxDeg01 : 36000;
  const int32_t spanBaseDeg01 = (amax > 36000) ? 36000 : amax;

  int32_t off = _cfg.rangeDegOffsetDeg01;
  if (off < 0) off = -off;

  const int32_t halfOff = off / 2;
  const int32_t totalDeg01 = spanBaseDeg01 + off;
  if (totalDeg01 <= 0) return false;

  const long c = getCountsDefault();

  int64_t num = (int64_t)c * (int64_t)totalDeg01;
  int32_t physDeg01 = (int32_t)(num / (int64_t)cprActual);
  int32_t logDeg01 = physDeg01 - halfOff;

  if (clampToAxis) {
    logDeg01 = clampI32(logDeg01, 0, amax);
  }

  outDeg01 = logDeg01;
  return true;
}

bool EncoderAxis::deg01ToCounts(int32_t deg01, int32_t& outCounts) const {
  if (_cfg.encType == ENCTYPE_INCLINOMETER || _cfg.encType == ENCTYPE_HH12) {
    const int32_t amax = (_cfg.axisMaxDeg01 > 0) ? _cfg.axisMaxDeg01 : 9000;
    outCounts = clampI32(deg01, 0, amax);
    return true;
  }

  const int32_t cprActual = _cfg.countsPerRevActual;
  if (cprActual <= 0) return false;

  if (_cfg.encType == ENCTYPE_ABSOLUTE_SSI) {
    const int32_t amax = (_cfg.axisMaxDeg01 > 0) ? _cfg.axisMaxDeg01 : 36000;
    deg01 = clampI32(deg01, 0, amax);
    // Eine Encoder-Umdrehung = 360°; Ziel >360° mappt auf denselben Roh-Count.
    int32_t shaftLogDeg01 = deg01;
    if (shaftLogDeg01 >= 36000) {
      shaftLogDeg01 -= 36000;
    }
    const uint16_t scNum = (_cfg.ssiAngleScaleNum > 0) ? _cfg.ssiAngleScaleNum : 1;
    const uint16_t scDen = (_cfg.ssiAngleScaleDen > 0) ? _cfg.ssiAngleScaleDen : 1;
    int64_t shaftNum = (int64_t)shaftLogDeg01 * (int64_t)scDen;
    int32_t shaftDeg01 = (int32_t)(shaftNum / (int64_t)scNum);
    shaftDeg01 = clampI32(shaftDeg01, 0, 36000);
    int64_t num = (int64_t)shaftDeg01 * (int64_t)cprActual;
    int32_t counts = (int32_t)(num / 36000LL);
    if (counts >= cprActual) counts = cprActual - 1;
    if (counts < 0) counts = 0;
    outCounts = counts;
    return true;
  }

  // Typ 1/2: siehe getPositionDeg01() — Multi-Turn: spanBase=360°, sonst amax.
  const int32_t amax = (_cfg.axisMaxDeg01 > 0) ? _cfg.axisMaxDeg01 : 36000;
  deg01 = clampI32(deg01, 0, amax);
  const int32_t spanBaseDeg01 = (amax > 36000) ? 36000 : amax;

  int32_t off = _cfg.rangeDegOffsetDeg01;
  if (off < 0) off = -off;

  const int32_t halfOff = off / 2;
  const int32_t totalDeg01 = spanBaseDeg01 + off;

  const int32_t physDeg01 = deg01 + halfOff;

  int64_t num = (int64_t)physDeg01 * (int64_t)cprActual;
  int32_t counts = (int32_t)(num / (int64_t)totalDeg01);
  outCounts = counts;
  return true;
}

bool EncoderAxis::deg01ToCountsExtended(int32_t deg01, int32_t& outCounts) const {
  const int32_t cprActual = _cfg.countsPerRevActual;
  if (cprActual <= 0) return false;

  if (_cfg.encType != ENCTYPE_ABSOLUTE_SSI) {
    return deg01ToCounts(deg01, outCounts);
  }

  const int32_t amax = (_cfg.axisMaxDeg01 > 0) ? _cfg.axisMaxDeg01 : 36000;
  deg01 = clampI32(deg01, 0, amax);

  const int32_t turn = (deg01 >= 36000) ? 1 : 0;
  int32_t inRevDeg01 = deg01;
  if (turn != 0) {
    inRevDeg01 -= 36000;
  }

  const uint16_t scNum = (_cfg.ssiAngleScaleNum > 0) ? _cfg.ssiAngleScaleNum : 1;
  const uint16_t scDen = (_cfg.ssiAngleScaleDen > 0) ? _cfg.ssiAngleScaleDen : 1;
  int64_t shaftNum = (int64_t)inRevDeg01 * (int64_t)scDen;
  int32_t shaftDeg01 = (int32_t)(shaftNum / (int64_t)scNum);
  shaftDeg01 = clampI32(shaftDeg01, 0, 36000);
  int64_t num = (int64_t)shaftDeg01 * (int64_t)cprActual;
  int32_t countsInRev = (int32_t)(num / 36000LL);
  if (countsInRev >= cprActual) countsInRev = cprActual - 1;
  if (countsInRev < 0) countsInRev = 0;

  outCounts = turn * cprActual + countsInRev;
  return true;
}

EncoderZStats EncoderAxis::getZStats() const {
  EncoderZStats s;
  if (!_enc) return s;

  s.enabled = _cfg.zEnabled;
  if (!_cfg.zEnabled) return s;

  s.zCount = _enc->getZPulseCount();
  s.dzSteps = _enc->getLastZDistanceSteps();
  s.dzUs = _enc->getLastZDistanceUs();
  s.zErrSteps = _enc->getLastZErrorSteps();
  s.corrOffsetSteps = _enc->getCorrectionOffsetSteps();
  return s;
}
