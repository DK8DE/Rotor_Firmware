#include "MotionController.h"

#include <cmath>
#include <math.h>

namespace {
// Muss zu fineShortHybridMove in update() passen: Feinfenster + Rand (0,01deg-Einheiten).
constexpr int32_t kFineShortHybridExtraDeg01 = 160;
// Wegbasierter Profilbegrenzer: erlaubte PWM-Aenderung pro Grad Fahrweg als Vielfaches der
// Rampensteigung (pwmMax - pwmMin) / rampDist. Reiner Sicherheitsrahmen um das
// positionsgefuehrte Profil; im Normalbetrieb greift er nicht.
constexpr float kProfileUpFactor = 1.5f;
constexpr float kProfileDownFactor = 4.0f;
// JOG-Hochrampe: Weg (Grad) fuer den Soft-Start von Creep-PWM auf Min-PWM.
constexpr float kJogSoftDistDeg = 1.5f;
} // namespace

float MotionController::applyProfileLimit_(float targetDuty, float travelDeg, float slopePerDeg,
                                           float pwmMinAbs) const {
  const float last = _lastAppliedDuty;
  const float lastAbs = fabsf(last);
  const float tgtAbs = fabsf(targetDuty);

  // Am Ziel / kein Vorschub mehr gefordert: nicht weiter antreiben.
  if (targetDuty == 0.0f) return 0.0f;

  // Unterhalb der Mindest-PWM bewegt sich der Motor ohnehin nicht (main.cpp hebt auf Min-PWM):
  // direkt auf Min-PWM-Niveau, alles darueber wegbasiert.
  if (lastAbs < pwmMinAbs) {
    const float a = (tgtAbs < pwmMinAbs) ? tgtAbs : pwmMinAbs;
    return (targetDuty > 0.0f) ? a : -a;
  }

  const float upStep = kProfileUpFactor * slopePerDeg * travelDeg;
  const float downStep = kProfileDownFactor * slopePerDeg * travelDeg;

  const bool signDiffer = (last != 0.0f) && ((last > 0.0f) != (targetDuty > 0.0f));
  if (signDiffer) {
    // Umkehr bei Min-PWM-Niveau (niedrigste Energie): direkt in die neue Richtung.
    if (lastAbs <= pwmMinAbs + 2.0f) return targetDuty;
    // Sonst erst auf Null-Niveau abbauen (wegbasiert), Umkehr folgt bei Min-PWM.
    float mag = lastAbs - downStep;
    if (mag < pwmMinAbs) mag = pwmMinAbs;
    return (last > 0.0f) ? mag : -mag;
  }

  float mag;
  if (tgtAbs >= lastAbs) {
    mag = lastAbs + upStep;
    if (mag > tgtAbs) mag = tgtAbs;
  } else {
    mag = lastAbs - downStep;
    if (mag < tgtAbs) mag = tgtAbs;
  }
  return (targetDuty > 0.0f) ? mag : -mag;
}

// ============================================================================
// Konstruktor
// ============================================================================

// ============================================================================
// Backlash / Umkehrspiel Hilfsfunktionen (nur ENCTYPE_MOTOR_AXIS)
// ============================================================================

int32_t MotionController::readBacklashDeg01_() const {
  int32_t b = (_cfg.backlashDeg01) ? (*_cfg.backlashDeg01) : 0;
  if (b < 0) b = -b;

  // Nur sinnvoll, wenn Encoder auf Motorachse liegt.
  if (!_encoder || _encoder->getEncoderType() != ENCTYPE_MOTOR_AXIS) {
    return 0;
  }
  return b;
}

int32_t MotionController::encoderDeg01PerCount_() const {
  if (!_encoder) return 1;
  // Typ 4/5: synthetische Counts = Deg01 → 1 Count = 0,01°
  if (_encoder->isInclinometer() || _encoder->isHh12()) return 1;
  const int32_t cpr = _encoder->getCountsPerRevActual();
  if (cpr <= 0) return 1;
  int32_t d = (int32_t)(36000LL / (int64_t)cpr);
  if (d > 0 && isAbsoluteSsiMotion_()) {
    const EncoderAxisConfig ecfg = _encoder->getConfig();
    const uint16_t scNum = (ecfg.ssiAngleScaleNum > 0) ? ecfg.ssiAngleScaleNum : 1;
    const uint16_t scDen = (ecfg.ssiAngleScaleDen > 0) ? ecfg.ssiAngleScaleDen : 1;
    d = (int32_t)(((int64_t)d * (int64_t)scNum) / (int64_t)scDen);
  }
  return (d > 0) ? d : 1;
}

float MotionController::outputDegPerCount_() const {
  return (float)encoderDeg01PerCount_() / 100.0f;
}

int32_t MotionController::effectiveArriveTolDeg01_() const {
  int32_t tol = (_cfg.arriveTolDeg01) ? (*_cfg.arriveTolDeg01) : 2;
  if (tol < 0) tol = -tol;
  // Typ 5 HH12: Mindesttoleranz = halber Sensor-Schritt (~0,044° = 5 Deg01)
  if (_encoder && _encoder->isHh12()) {
    const int32_t minTol = 5;
    if (tol < minTol) tol = minTol;
    return tol;
  }
  if (!_encoder || _encoder->getEncoderType() != ENCTYPE_ABSOLUTE_SSI) {
    return tol;
  }
  // Mindesttoleranz = ceil(halber Count):
  //   - Voller Count (~0.088deg bei 4096 CPR) blockierte Fahrbefehle < 0.088deg.
  //   - Kein Floor fuehrte zu Oszillation: Ziel zwischen zwei Counts → Motor kippt
  //     abwechselnd auf Count n und n+1 (max. Restfehler = 4.39deg01 > konfiguriertem Wert).
  //   - Halber Count (ceil) = 5deg01 ≈ 0.044deg bei 4096 CPR:
  //     max. Count-Rand-Fehler 4.39deg01 ≤ 5 → stoppt sicher, kein Pendeln.
  //     0.1deg-Befehle (10deg01) > 5 → starten immer.
  // encoderDeg01PerCount_() = floor(36000/cpr), daher /2+1 = ceil(Halbe Count).
  const int32_t minTol = encoderDeg01PerCount_() / 2 + 1;
  if (tol < minTol) tol = minTol;
  return tol;
}

int32_t MotionController::effectiveInPosTolDeg01_() const {
  // Typ 4: SETARRTOL auch fuer In-Pos / Fine-Rueckfahrt — sonst wuerde
  // isAbsoluteSsiMotion_() fest Count+1 (=0,02°) liefern und die konfigurierte
  // Toleranz (z.B. SETARRTOL:1,00) fuer das Deadband "vergessen".
  if (_encoder && _encoder->isInclinometer()) {
    return effectiveArriveTolDeg01_();
  }
  // Typ 5 HH12: voller Sensor-Schritt (~0,088° = 9 Deg01)
  if (_encoder && _encoder->isHh12()) {
    return 9;
  }
  // Fuer SSI: voller Count (ceil) als Ankunftstoleranz im update()-inPosTol-Check.
  // Motor muss das Ziel UEBERschiessen (auf Overshoot-Seite stoppen) — dadurch kein
  // Kurzschluss bei Zielen zwischen zwei Counts (waere mit halber Count-Toleranz passiert).
  // Fuer PCNT: wie effectiveArriveTolDeg01_() (rueckwaertskompatibel).
  if (!isAbsoluteSsiMotion_()) return effectiveArriveTolDeg01_();
  // ceil(36000/cpr) = encoderDeg01PerCount_()+1 (da encoderDeg01PerCount_ = floor)
  return encoderDeg01PerCount_() + 1;
}

int32_t MotionController::effectiveFineWindowDeg01_() const {
  int32_t fw = (_cfg.fineWindowDeg01) ? (*_cfg.fineWindowDeg01) : 0;
  if (fw < 0) fw = -fw;
  // Typ 4: volle Fine-Window (kein SSI-/4) — frueherer Creep bei Sensorlag (~80ms).
  if (_encoder && _encoder->isInclinometer()) return fw;
  // Typ 5 HH12 und SSI: /4, Floor ein Sensor-Schritt
  if (_encoder && _encoder->isHh12()) {
    if (fw <= 0) return fw;
    fw /= 4;
    if (fw < 9) fw = 9;
    return fw;
  }
  if (!isAbsoluteSsiMotion_() || fw <= 0) return fw;
  fw /= 4;
  const int32_t perCount = encoderDeg01PerCount_();
  if (fw < perCount) fw = perCount;
  return fw;
}

uint32_t MotionController::effectiveArriveHoldMs_() const {
  uint32_t ms = (_cfg.arriveHoldMs) ? (*_cfg.arriveHoldMs) : 200u;
  // Typ 4: ohne SSI-/4, Floor 250ms (~3 Polls) — Stillstand erst nach frischen Winkeln.
  if (_encoder && _encoder->isInclinometer()) {
    if (ms < 250u) ms = 250u;
    return ms;
  }
  // Typ 5 HH12: wie SSI (/4), Sensor ~10 ms
  if (_encoder && _encoder->isHh12()) {
    ms /= 4;
    if (ms < 25u) ms = 25u;
    return ms;
  }
  if (!isAbsoluteSsiMotion_()) return ms;
  ms /= 4;
  if (ms < 25u) ms = 25u;
  return ms;
}

long MotionController::moveDetectCounts_() const {
  if (_encoder && _encoder->getEncoderType() == ENCTYPE_ABSOLUTE_SSI) {
    return 1;
  }
  // Typ 5: synthetische Counts = Deg01; 1 HH12-LSB ≈ 8..9 Deg01.
  // Schwelle > 1 LSB, sonst resettet Sensor-Flattern am Count-Rand _noMoveSinceMs
  // dauernd → Ankunft nie fertig → Positionsfahrt bleibt _posActive (Bus „tot“,
  // bis Service-Taster resetControllerState() aufruft).
  if (_encoder && _encoder->isHh12()) {
    return 18;
  }
  return 3;
}

long MotionController::kickDetectCounts_() const {
  if (_encoder && _encoder->getEncoderType() == ENCTYPE_ABSOLUTE_SSI) {
    return 2;
  }
  // Typ 5: 2 HH12-Schritte
  if (_encoder && _encoder->isHh12()) {
    return 18;
  }
  return 20;
}

bool MotionController::isAbsoluteSsiMotion_() const {
  // SSI und Inklinometer: Absolutlage (kein Homing), Counts ohne PCNT-Skalierung.
  return _encoder && _encoder->isAbsoluteType();
}

long MotionController::motionCountsNow_() const {
  if (!_encoder) return 0;
  if (isAbsoluteSsiMotion_()) return _encoder->getCountsExtended();
  return _encoder->getCountsRaw();
}

void MotionController::armSsiRampStart_(long countsNow) {
  if (!isAbsoluteSsiMotion_()) {
    _ssiFilterActive = false;
    return;
  }
  _ssiRampStartCounts = countsNow;
  _ssiFilterCounts = countsNow;
  _ssiFilterActive = true;
}

void MotionController::updateSsiFilteredCounts_(long rawCounts, int8_t moveDir) {
  if (!_ssiFilterActive || moveDir == 0) return;
  const long d = rawCounts - _ssiFilterCounts;
  if (moveDir > 0) {
    if (d > 0) _ssiFilterCounts = rawCounts;
  } else {
    if (d < 0) _ssiFilterCounts = rawCounts;
  }
}

bool MotionController::applyCloserTargetRamp_(int32_t tgtOutDeg01, int32_t curDeg01,
                                              int8_t desiredDirNew, int32_t absNewOut,
                                              int8_t moveDirOut, uint32_t nowMs) {
  const int32_t fineWinDeg01 = effectiveFineWindowDeg01_();

  float rampDistDeg = (_cfg.rampDistDeg) ? (*_cfg.rampDistDeg) : 0.0f;
  if (!std::isfinite(rampDistDeg) || rampDistDeg < 0.5f) rampDistDeg = 0.5f;

  float dutyAbs = fabsf(_lastAppliedDuty);
  float kickM = (_cfg.pwmKickMinAbs) ? (*_cfg.pwmKickMinAbs) : 0.0f;
  if (kickM < 0.0f) kickM = -kickM;
  if (dutyAbs < kickM) dutyAbs = kickM;

  float finePwm = (_cfg.finePwmAbs) ? (*_cfg.finePwmAbs) : 12.0f;
  if (finePwm < 0.0f) finePwm = -finePwm;
  if (kickM > finePwm) finePwm = kickM;

  // Im Feinfenster und bereits langsam (Fein-/Min-PWM): kein Retarget-Eingriff noetig.
  // Faehrt der Rotor dagegen noch schnell (PWM > Fein-PWM), darf ein Ziel im Feinfenster
  // NICHT direkt uebernommen werden: die Feinphase wuerde die PWM sofort auf Fein-PWM
  // kappen (abrupter Abfall, Ueberschwingen). Dann greift unten die virtuelle Bremse.
  if (fineWinDeg01 > 0 && absNewOut <= fineWinDeg01 && dutyAbs <= finePwm + 2.0f) {
    return false;
  }

  const float absNewDeg = (float)absNewOut / 100.0f;

  // Kern-Entscheidung: reicht der verbleibende Weg zum sicheren Abbremsen?
  //
  // Wenn absNew < rampDist bei HOHER Geschwindigkeit (dutyAbs > finePwm+2):
  //   → Motor kann in absNew NICHT physikalisch anhalten.
  //   → Virtuelle Bremse: volle rampDist in aktueller Richtung ausrollen,
  //     Ziel als pending merken — danach sauberer Neustart.
  //
  // Wenn absNew >= rampDist (genug Platz):
  //   -> Ziel direkt ersetzen, aktuelle Fahrt/Rampe unveraendert weiterlaufen lassen.
  //      Beispiel: alter Zielpunkt 95deg, neuer 88deg, Ist 20deg, rampDist 5deg:
  //      Es gibt noch genug Strecke, daher kein PWM-Abfall und kein erneuter Hochlauf.
  //
  // Wenn absNew < rampDist und Motor bereits langsam:
  //   -> Ziel direkt setzen + Ausroll-Rampe von |Duty| auf finePwm.
  const bool newInFineWindow = (fineWinDeg01 > 0 && absNewOut <= fineWinDeg01);
  if ((absNewDeg < rampDistDeg || newInFineWindow) && dutyAbs > finePwm + 2.0f) {
    armVirtualBrakeRetarget_(tgtOutDeg01, nowMs);
    return true;
  }

  clearRetargetDecelRamp_();

  _brakeRequest = false;
  _brakeActive = false;
  _brakeReason = 0;
  _pendingHasTarget = false;
  _brakeHoldActive = false;
  _brakeHoldStartMs = 0;
  _brakeStartDutyAbs = 0.0f;

  commitOutTargetDeg01_(tgtOutDeg01, curDeg01, desiredDirNew);

  if (absNewDeg >= rampDistDeg) {
    _posStartMs = nowMs;
    return true;
  }

  // Motor schon langsam und Ziel liegt innerhalb der Bremsrampe:
  // kontrolliert bis zum naeheren Ziel ausrollen.
  // Rampe immer ueber rampDistDeg (wenn Platz reicht), sonst absNewDeg.
  float decelDist = absNewDeg;
  if (decelDist < 0.05f) decelDist = 0.05f;
  armRetargetDecelRamp_(dutyAbs, decelDist, moveDirOut, curDeg01, motionCountsNow_());
  _posStartMs = nowMs;
  return true;
}

void MotionController::armVirtualBrakeRetarget_(int32_t pendingOutDeg01, uint32_t nowMs) {
  _pendingHasTarget = true;
  _pendingTargetDeg01 = pendingOutDeg01;
  _pendingSoftStart = true;

  _stopPointActive = false;
  _stopPointDeg01 = 0;
  _stopIssuedMs = 0;

  _brakeRequest = true;
  _brakeActive = false;
  _brakeHoldActive = false;
  _brakeHoldStartMs = 0;

  _brakeReason = 3; // RETARGET_CLOSE
  _brakeIssuedMs = nowMs;

  _kickActive = false;
  _posStartMs = nowMs;
}

void MotionController::clearRetargetDecelRamp_() {
  _retargetDecelActive = false;
  _retargetDecelStartDuty = 0.0f;
  _retargetDecelDistDeg = 0.0f;
  _retargetDecelMoveDir = 0;
  _retargetDecelStartDeg01 = 0;
}

void MotionController::armRetargetDecelRamp_(float startDutyAbs, float decelDistDeg, int8_t moveDir,
                                             int32_t startDeg01, long startCounts) {
  _retargetDecelActive = true;
  _retargetDecelStartDuty = startDutyAbs;
  _retargetDecelDistDeg = decelDistDeg;
  _retargetDecelMoveDir = moveDir;
  _retargetDecelStartDeg01 = startDeg01;
  _kickActive = false;
  _pwmRampUpAnchorAbs = -1.0f;
  armSsiRampStart_(startCounts);
}

bool MotionController::commitOutTargetDeg01_(int32_t tgtOutDeg01, int32_t curEncDeg01,
                                             int8_t desiredDirNew) {
  armOutMapSlackIfReversing_(curEncDeg01, desiredDirNew);
  int32_t finalTgt = outputDeg01ToEncoderTargetDeg01_(tgtOutDeg01, desiredDirNew);
  _lastBacklashAppliedDeg01 = finalTgt - tgtOutDeg01;

  const int32_t amin = axisMinDeg01();
  const int32_t amax = axisMaxDeg01();
  if (finalTgt < amin) finalTgt = amin;
  if (finalTgt > amax) finalTgt = amax;

  _targetDeg01 = finalTgt;
  _moveDir = desiredDirNew;
  {
    const int32_t e0 = computeErrorDeg01(finalTgt, curEncDeg01);
    _posInitialAbsErrDeg01 = (e0 < 0) ? -e0 : e0;
  }

  // Laeuft gerade noch der Anlauf-KICK (Rotor praktisch noch in Ruhe) und das neue Ziel
  // liegt in Gegenrichtung, muss der KICK in die neue Richtung ziehen, sonst faehrt er
  // erst in die alte Richtung los.
  if (_kickActive && desiredDirNew != 0 && _kickDir != desiredDirNew) {
    _kickDir = desiredDirNew;
    _kickDriveStarted = false;
    _kickDriveStartMs = 0;
    _kickDriveStartCounts = 0;
  }
  return true;
}

int8_t MotionController::engagedDir_() const {
  // Physische Flanke fuer das Backlash-Modell (siehe _outMapFlankDir / advanceOutMapFlank_).
  return _outMapFlankDir;
}

int32_t MotionController::encoderDeg01ToOutCore_(int32_t encDeg01, int8_t flankDir) const {
  const int32_t amin = axisMinDeg01();
  const int32_t amax = axisMaxDeg01();

  if (encDeg01 <= amin) return amin;
  if (encDeg01 >= amax) return amax;

  const int32_t b = readBacklashDeg01_();
  if (b <= 0) {
    return encDeg01;
  }

  int32_t outDeg01 = encDeg01;
  if (flankDir < 0) {
    outDeg01 = encDeg01 + b;
  }

  if (outDeg01 < amin) outDeg01 = amin;
  if (outDeg01 > amax) outDeg01 = amax;
  return outDeg01;
}

void MotionController::armOutMapSlackIfReversing_(int32_t curEncDeg01, int8_t desiredDirNew) {
  const int32_t b = readBacklashDeg01_();
  if (b <= 0 || desiredDirNew == 0) {
    return;
  }
  if (desiredDirNew == _outMapFlankDir) {
    _outMapPendingDir = 0;
    return;
  }
  _outMapPendingDir = desiredDirNew;
  _outMapSlackStartEncDeg01 = curEncDeg01;
  _outMapFrozenOutDeg01 = encoderDeg01ToOutCore_(curEncDeg01, _outMapFlankDir);
}

void MotionController::advanceOutMapFlank_(int32_t curEncDeg01) {
  if (_outMapPendingDir == 0) return;
  const int32_t b = readBacklashDeg01_();
  if (b <= 0) {
    _outMapPendingDir = 0;
    return;
  }
  const int32_t d = computeDeltaDeg01(curEncDeg01, _outMapSlackStartEncDeg01);
  if (_outMapPendingDir > 0) {
    if (d >= b) {
      _outMapFlankDir = +1;
      _outMapPendingDir = 0;
    }
  } else {
    if (d <= -b) {
      _outMapFlankDir = -1;
      _outMapPendingDir = 0;
    }
  }
}

int32_t MotionController::encoderDeg01ToOutputDeg01_(int32_t encDeg01) const {
  const int32_t amin = axisMinDeg01();
  const int32_t amax = axisMaxDeg01();

  // Harte Achsgrenzen immer zuerst abfangen.
  // WICHTIGER Randfall fuer MOTOR_AXIS + Backlash:
  // - Nach negativer Bewegung wuerde das einfache Modell OUT = ENC + backlash liefern.
  // - Steht der Encoder aber bereits exakt auf der unteren Achsgrenze (ENC==amin),
  //   dann kann OUT logisch nicht mehr bei z.B. +0,30deg stehen bleiben.
  // - Genau dieser Fall fuehrt sonst dazu, dass eine Sollfahrt auf 0,00deg optisch
  //   bei ~Backlash stehen bleibt (z.B. 0,30deg), obwohl der interne Encoder schon
  //   am Minimum angekommen ist.
  // Darum: an den harten Grenzen hat die Achsgrenze Vorrang vor dem Backlash-Modell.
  if (encDeg01 <= amin) return amin;
  if (encDeg01 >= amax) return amax;

  const int32_t b = readBacklashDeg01_();
  if (b <= 0) {
    return encDeg01;
  }

  // Waehrend Umkehrspiel-Aufnahme: Abtrieb (OUT) bleibt naeherungsweise konstant,
  // Encoder laeuft zuerst ohne gleichen Abtriebsweg (siehe armOutMapSlackIfReversing_).
  if (_outMapPendingDir != 0) {
    int32_t fo = _outMapFrozenOutDeg01;
    if (fo < amin) fo = amin;
    if (fo > amax) fo = amax;
    return fo;
  }

  // Randfall: Encoder-Ziel dieser Fahrt wurde auf amin geklemmt.
  // Grund: outputDeg01ToEncoderTargetDeg01_() zieht bei negativer Fahrtrichtung den
  // Backlash vom OUT-Ziel ab (Encoderziel = OUT - backlash) und klemmt danach auf amin,
  // wenn OUT-Ziel < amin + backlash war (z.B. OUT-Ziel 0,00deg oder 0,01deg).
  // Der Encoder erreicht dadurch (annaehernd) amin, aber NICHT amin - backlash — das
  // Umkehrspiel wird also nicht vollstaendig "aufgenommen".
  // Ohne Sonderbehandlung wuerde die normale Formel (OUT = ENC + backlash) hier
  // faelschlich ~amin + backlash anzeigen (z.B. 0,15deg statt 0,00deg), sobald der
  // Encoder wegen Ankunftstoleranz/Reibung nicht exakt auf amin, sondern wenige
  // Counts darueber zum Stehen kommt.
  if (_outMapFlankDir < 0 && _targetDeg01 <= amin) {
    const int32_t tol = effectiveArriveTolDeg01_();
    if ((encDeg01 - amin) <= tol) {
      return amin;
    }
  }

  return encoderDeg01ToOutCore_(encDeg01, _outMapFlankDir);
}

int32_t MotionController::outputDeg01ToEncoderTargetDeg01_(int32_t outDeg01, int8_t desiredDir) const {
  const int32_t amin = axisMinDeg01();
  const int32_t amax = axisMaxDeg01();

  // Ziel selbst immer zuerst auf den logischen Achsbereich begrenzen.
  if (outDeg01 < amin) outDeg01 = amin;
  if (outDeg01 > amax) outDeg01 = amax;

  const int32_t b = readBacklashDeg01_();
  if (b <= 0) return outDeg01;

  // Zielabbildung:
  // - Fahrt in + Richtung: Encoder soll am Ende OUT direkt treffen (keine Korrektur notwendig)
  // - Fahrt in - Richtung: Encoderziel ist OUT - backlash (damit OUT = ENC + backlash wieder stimmt)
  //
  // Randfall an der unteren Achsgrenze:
  // - OUT-Ziel = 0,00deg und negative Fahrt
  // - mathematisch waere Encoderziel = -backlash
  // - das ist im logischen Achsmodell unzulaessig
  //
  // Deshalb an der Grenze sauber auf amin saturieren.
  if (desiredDir < 0) {
    int32_t encTarget = outDeg01 - b;
    if (encTarget < amin) encTarget = amin;
    return encTarget;
  }
  return outDeg01;
}

MotionController::MotionController() {
}

// ============================================================================
// Begin / Reset
// ============================================================================
void MotionController::begin(HalBoard* board, MotorMcpwm* motor, EncoderAxis* encoder, HomingController* homing,
                             const MotionConfigPointers& cfgPtr) {
  _board = board;
  _motor = motor;
  _encoder = encoder;
  _homing = homing;
  _cfg = cfgPtr;

  resetControllerState(millis());
}

void MotionController::clearJogState_() {
  _jogActive = false;
  _jogDecel = false;
  _jogDir = 0;
  _jogPendingDir = 0;
  _jogRampStartDeg01 = 0;
  _jogDecelStartDuty = 0.0f;
  _jogDecelStartDeg01 = 0;
  _jogDecelDistDeg = 0.0f;
  _jogPendingPos = false;
  _jogPendingPosDeg01 = 0;
}

void MotionController::resetControllerState(uint32_t nowMs) {
  _profLastPosValid = false;
  _posActive = false;
  _targetDeg01 = 0;
  _posStartMs = 0;
  _posTimeoutEvent = false;
  clearJogState_();

  _rampStartDeg01 = 0;
  _pwmRampUpAnchorAbs = -1.0f;
  _ssiFilterActive = false;
  _ssiRampStartCounts = 0;
  _ssiFilterCounts = 0;
  clearRetargetDecelRamp_();
  // Merken, aus welcher Richtung zuletzt wirklich gefahren wurde.
  // Das ist wichtig fuer Umkehrspiel-Kompensation, wenn spaeter aus Stillstand in die Gegenrichtung gestartet wird
  // (nur sinnvoll bei Encoder auf Motorachse).
  if (_moveDir != 0) {
    _lastMoveDirNonZero = _moveDir;
  }
  _moveDir = 0;

  _outMapPendingDir = 0;
  if (_lastMoveDirNonZero != 0) {
    _outMapFlankDir = _lastMoveDirNonZero;
  }

  // Debug: zuletzt angewendete Backlash-Kompensation zuruecksetzen.
  _lastBacklashAppliedDeg01 = 0;
  _posInitialAbsErrDeg01 = 0;

  _brakeRequest = false;
  _brakeActive = false;
  _brakeReason = 0;
  _brakeDir = 0;
  _brakeIssuedMs = 0;
  _brakeTargetDeg01 = 0;
  _brakeStartDutyAbs = 0.0f;

_brakeHoldActive = false;
_brakeHoldStartMs = 0;

  _pendingHasTarget = false;
  _pendingTargetDeg01 = 0;
  _pendingSoftStart = false;

  _stopPointActive = false;
  _stopPointDeg01 = 0;
  _stopIssuedMs = 0;

  // Feinphase-Bremse abbrechen: neues Ziel kommt -> normale Fahrtlogik
  _motorBrakeRequested = false;
  _decelPhaseActive = false;

  _kickActive = false;
  _kickSoftMode = false;
  _kickStartMs = 0;
  _kickStartCounts = 0;
  _kickDir = 0;
  _kickDriveStarted = false;
  _kickDriveStartMs = 0;
  _kickDriveStartCounts = 0;

  _inTol = false;
  _inTolSinceMs = 0;

  _haveLastCounts = false;
  _lastCounts = 0;
  _speedMeasDegPerSec = 0.0f;

  _lastSpeedSampleMs = nowMs;
  _speedCmdDegPerSec = 0.0f;
  _speedCmdRampDegPerSec = 0.0f;

  _iTermPwm = 0.0f;
  _pTermPwm = 0.0f;

  _lastAppliedDuty = 0.0f;

_haveMoveBaseline = false;
  
  _haveMoveBaseline = false;
  _lastMoveCounts = 0;
  _noMoveSinceMs = nowMs;

  // Feinphase-Zustaende zuruecksetzen
  _motorBrakeRequested = false;

  // Feinphase: Exakt-Nachjustage zuruecksetzen
  _fineExactMode = false;
  _fineExactRetryCount = 0;

  // PWM-Max auf aktuellen Konfig-Wert synchronisieren
  _pwmMaxAbsEffective = (_cfg.pwmMaxAbs) ? clampFloat(*_cfg.pwmMaxAbs, 0.0f, 100.0f) : 100.0f;
}

// ============================================================================
// Positionsfahrt-Timeout Event
// ============================================================================
bool MotionController::consumePosTimeoutEvent() {
  const bool had = _posTimeoutEvent;
  _posTimeoutEvent = false;
  return had;
}

// ============================================================================
// Start-Helper: Fahrt wie aus Stillstand starten
// ============================================================================
void MotionController::startKickIfNeeded(uint32_t nowMs, int32_t curDeg01) {
  // Startpunkt fuer Anfahr-Rampe sicher auf die aktuelle Position legen.
  _rampStartDeg01 = curDeg01;
  if (_encoder) {
    armSsiRampStart_(motionCountsNow_());
  }

  // Arrival-Flags zuruecksetzen
  _inTol = false;
  _inTolSinceMs = 0;

  // Positions-Timeout neu starten
  _posStartMs = nowMs;

  // Speed-Messung neu initialisieren
  _haveLastCounts = false;
  _speedMeasDegPerSec = 0.0f;
  _lastSpeedSampleMs = nowMs;
  // Startrampe bei 0 beginnen
  _speedCmdDegPerSec = 0.0f;
  _speedCmdRampDegPerSec = 0.0f;

  // PI-Regler zuruecksetzen
  _iTermPwm = 0.0f;
  _pTermPwm = 0.0f;

  // PWM-Ausgang ebenfalls bei 0 starten
  _lastAppliedDuty = 0.0f;

  // Stillstands-Erkennung reset
  _haveMoveBaseline = false;
  _lastMoveCounts = (_encoder) ? motionCountsNow_() : 0;
  _noMoveSinceMs = nowMs;

  // Optional: KICK aktivieren, bis Encoder-Counts Bewegung zeigen.
  //
  // WICHTIG:
  // Bei STOP / Richtungswechsel laufen wir zuerst in eine Bremssequenz und gehen
  // danach wieder in eine neue Positionsfahrt.
  // In genau diesem Uebergang kann _moveDir kurzfristig 0 sein (z.B. wenn wir
  // gerade "auf 0" ausgependelt haben oder Richtung/Speed nicht eindeutig war).
  // Wenn wir KICK dann NICHT aktivieren, bleibt der PWM-Profil-Regler oft bei
  // ~g_minPwm haengen (z.B. 19..20%) und der Motor kommt in der Gegenrichtung
  // nicht sicher los -> danach laeuft die Schleife bis Timeout und/oder SE_STALL.
  //
  // Darum: KICK darf auch dann gestartet werden, wenn _moveDir==0.
  // Die Richtung wird spaeter in der KICK-Logik anhand des Ziel-Fehlers bestimmt.
  const float kickMin = (_cfg.pwmKickMinAbs) ? (*_cfg.pwmKickMinAbs) : 0.0f;
  // SSI: KICK nur beim Start (Losbrechung). Auto-Re-KICK in der Grobfahrt bleibt aus.
  if (_encoder && kickMin > 0.0f) {
    _kickActive = true;
    _kickStartMs = nowMs;
    _kickStartCounts = motionCountsNow_();
    // Richtung anhand des Ziel-Fehlers bestimmen (robust auch wenn _moveDir==0).
    const int32_t errDeg01 = computeErrorDeg01(_targetDeg01, curDeg01);
    _kickDir = (errDeg01 > 0) ? +1 : (errDeg01 < 0 ? -1 : 0);

    // KICK-Drive-Phase noch NICHT gestartet (Counts/Jitter ignorieren)
    _kickDriveStarted = false;
    _kickDriveStartMs = 0;
    _kickDriveStartCounts = 0;
  } else {
    _kickActive = false;
    _kickSoftMode = false;
    _kickStartMs = 0;
    _kickStartCounts = 0;
    _kickDir = 0;
    _kickDriveStarted = false;
    _kickDriveStartMs = 0;
    _kickDriveStartCounts = 0;
  }
}

// ============================================================================
// Helper
// ============================================================================
float MotionController::clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

bool MotionController::axisWrapEnabled() const {
  return (_cfg.axisWrapEnabled) ? (*_cfg.axisWrapEnabled) : false;
}

int32_t MotionController::axisMinDeg01() const {
  return (_cfg.axisMinDeg01) ? (*_cfg.axisMinDeg01) : 0;
}

int32_t MotionController::axisMaxDeg01() const {
  return (_cfg.axisMaxDeg01) ? (*_cfg.axisMaxDeg01) : 36000;
}

int32_t MotionController::wrapDeltaDeg01(int32_t curDeg01, int32_t lastDeg01) const {
  // Wrap ueber 0/360deg: kleinste Delta-Bildung
  int32_t d = curDeg01 - lastDeg01;
  if (d > 18000) d -= 36000;
  if (d < -18000) d += 36000;
  return d;
}

int32_t MotionController::computeDeltaDeg01(int32_t curDeg01, int32_t lastDeg01) const {
  if (axisWrapEnabled()) {
    return wrapDeltaDeg01(curDeg01, lastDeg01);
  }
  return (curDeg01 - lastDeg01);
}

int32_t MotionController::computeErrorDeg01(int32_t tgtDeg01, int32_t curDeg01) const {
  // Linearer Fehler mit Achsenbegrenzung (Endschalter-Achse)
  // -> wrap nur, wenn ausdruecklich aktiviert.
  int32_t err = tgtDeg01 - curDeg01;

  if (!axisWrapEnabled()) {
    return err;
  }

  // Wrap-Bereich 0..36000: kleinster Weg
  if (err > 18000) err -= 36000;
  if (err < -18000) err += 36000;
  return err;
}

float MotionController::applyPwmSlew(float targetDuty, float lastDuty, uint32_t dtMs) const {
  float slew = (_cfg.pwmSlewPerSec) ? (*_cfg.pwmSlewPerSec) : 0.0f;

  // Optional: automatische Slew-Rate aus der aktuellen Rampen-Auslegung.
  // Idee: Wenn die Speed-Rampe auf z.B. 3s ausgelegt ist, soll PWM ebenfalls
  // nicht in wenigen Millisekunden auf 100% springen, sondern ueber ~3s ansteigen.
  // Das macht die Rampe am Oszilloskop (und akustisch) sichtbar, ohne die Trajektorie
  // zu "zerstoeren".
  const bool autoSlew = (_cfg.pwmSlewAutoFromRamp && (*_cfg.pwmSlewAutoFromRamp));
  if (slew <= 0.0f && autoSlew) {
    slew = _autoPwmSlewPerSec;
  }

  // Sicherheits-Fallback:
// Wenn weder manuell noch automatisch eine Slew-Rate aktiv ist, kann es
// (z.B. durch SETPWM/SETMAXPWM waehrend der Fahrt) zu harten Spruengen kommen.
// Das ist explizit NICHT gewuenscht. Deshalb erzwingen wir eine konservative
// Default-Slew-Rate.
// Hinweis: Bei aktivem Brems-/Stop-Zustand erlauben wir absichtlich eine
// deutlich groessere Slew-Rate, damit das Abbremsen nicht "weichgespuelt" wird.
if (slew <= 0.0f) {
  slew = 20.0f; // % pro Sekunde (0->100% in ~5s, sehr weich)
}

// Bremsen/Stop soll schnell reagieren (keine lange PWM-Rampe beim Stoppen)
if (_brakeActive || _brakeHoldActive || _motorBrakeRequested) {
  if (slew < 250.0f) slew = 250.0f; // 0->100% in ~0,4s
}


  if (dtMs == 0) return lastDuty;

  const float maxStep = slew * ((float)dtMs / 1000.0f);
  float delta = targetDuty - lastDuty;

  if (delta > maxStep) delta = maxStep;
  if (delta < -maxStep) delta = -maxStep;

  return lastDuty + delta;
}

float MotionController::applyPwmSlewCustom(float targetDuty, float lastDuty, uint32_t dtMs, float slewPerSec) const {
  // Spezielle Slew-Rate, z.B. damit in der Feinzone ein Mindest-PWM schnell genug erreicht wird.
  if (slewPerSec <= 0.0f) return lastDuty;
  if (dtMs == 0) return lastDuty;

  const float maxStep = slewPerSec * ((float)dtMs / 1000.0f);
  float delta = targetDuty - lastDuty;

  if (delta > maxStep) delta = maxStep;
  if (delta < -maxStep) delta = -maxStep;

  return lastDuty + delta;
}

float MotionController::updatePwmMaxAbsEffective(uint32_t dtMs) {
  // PWM-Max wird bereits ausserhalb (INO) geglaettet:
  // - g_pwmMaxAbsCmd (Soll) -> g_pwmMaxAbs (Ist)
  // Der MotionController soll hier daher NICHT nochmals eine eigene Rampe bauen,
  // sondern einfach den aktuellen Istwert verwenden.
  (void)dtMs;

  float wanted = (_cfg.pwmMaxAbs) ? (*_cfg.pwmMaxAbs) : 100.0f;
  if (!std::isfinite(wanted)) wanted = 100.0f;

  // Grenzen 0..100%
  wanted = clampFloat(wanted, 0.0f, 100.0f);
  return wanted;
}


// ============================================================================
// Commands
// ============================================================================
void MotionController::commandStopSoft() {
  resetControllerState(millis());
}

float MotionController::jogBrakeDistDeg_(float dutyAbs, float pwmMax, float rampDistDeg) const {
  // JOG-Bremsweg = rampDist * (aktuellePWM / pwmMax) * Scale
  // Scale < 1: gleiche Relationen 60%/100%, aber kuerzer als die Positions-Rampe.
  static const float kJogBrakeScale = 0.5f;

  if (!std::isfinite(rampDistDeg) || rampDistDeg < 0.5f) rampDistDeg = 0.5f;
  if (!std::isfinite(pwmMax) || pwmMax < 1.0f) pwmMax = 100.0f;
  if (!std::isfinite(dutyAbs) || dutyAbs < 0.0f) dutyAbs = 0.0f;

  float frac = dutyAbs / pwmMax;
  if (frac > 1.0f) frac = 1.0f;
  if (frac < 0.0f) frac = 0.0f;

  float dist = rampDistDeg * frac * kJogBrakeScale;
  const float maxDist = rampDistDeg * kJogBrakeScale;
  if (dist > maxDist) dist = maxDist;
  return dist;
}

void MotionController::startJogDecel_(uint32_t nowMs, int32_t curOutDeg01, float dutyAbs,
                                      float pwmMax, float rampDistDeg) {
  (void)nowMs;
  if (dutyAbs < 2.0f) {
    // Praktisch schon Stillstand
    if (_jogPendingDir != 0) {
      const int8_t next = _jogPendingDir;
      _jogPendingDir = 0;
      _jogDir = next;
      _jogDecel = false;
      _jogRampStartDeg01 = curOutDeg01;
      _lastAppliedDuty = 0.0f;
      return;
    }
    // Pending SETPOSDG trotzdem noch anfahren
    if (_jogPendingPos) {
      const int32_t tgt = _jogPendingPosDeg01;
      clearJogState_();
      _lastAppliedDuty = 0.0f;
      commandSetPosDeg01(tgt, nowMs);
      return;
    }
    clearJogState_();
    _lastAppliedDuty = 0.0f;
    return;
  }

  // Bremsweg = ramp * (PWM/max) — gleichmaessige Rampe aktuell->0
  float brakeDist = jogBrakeDistDeg_(dutyAbs, pwmMax, rampDistDeg);

  // Tip-Budget NUR bei echtem Antippen (wenig Weg + niedrige PWM).
  // Nie bei SETPOSDG-Handoff und nie bei spuerbarer PWM — sonst wird die
  // gleichmaessige Rampe auf ~1° zusammengestaucht (= hart abwerfen + Ausrollen).
  int32_t already01 = (_jogDir > 0) ? (curOutDeg01 - _jogRampStartDeg01)
                                    : (_jogRampStartDeg01 - curOutDeg01);
  if (already01 < 0) already01 = 0;
  const float alreadyDeg = (float)already01 / 100.0f;
  static const float kJogTipBudgetDeg = 1.0f;
  const float tipDutyLimit = pwmMax * 0.35f; // darueber: volle PWM-Rampe
  const bool tipLike = (!_jogPendingPos) && (alreadyDeg < kJogTipBudgetDeg) &&
                       (dutyAbs <= tipDutyLimit);
  if (tipLike) {
    const float remainBudget = kJogTipBudgetDeg - alreadyDeg;
    if (remainBudget <= 0.12f || brakeDist <= 0.05f) {
      if (_jogPendingDir != 0) {
        const int8_t next = _jogPendingDir;
        _jogPendingDir = 0;
        _jogDir = next;
        _jogDecel = false;
        _jogRampStartDeg01 = curOutDeg01;
        _lastAppliedDuty = 0.0f;
        return;
      }
      clearJogState_();
      _lastAppliedDuty = 0.0f;
      return;
    }
    if (brakeDist > remainBudget) brakeDist = remainBudget;
  }

  // Nicht ueber Achsgrenze hinaus ausrollen
  const int32_t amin = axisMinDeg01();
  const int32_t amax = axisMaxDeg01();
  float remainDeg = 0.0f;
  if (_jogDir > 0) {
    remainDeg = (float)(amax - curOutDeg01) / 100.0f;
  } else if (_jogDir < 0) {
    remainDeg = (float)(curOutDeg01 - amin) / 100.0f;
  }
  if (remainDeg < 0.0f) remainDeg = 0.0f;
  if (brakeDist > remainDeg) brakeDist = remainDeg;
  if (brakeDist < 0.05f) {
    if (_jogPendingPos) {
      const int32_t tgt = _jogPendingPosDeg01;
      clearJogState_();
      _lastAppliedDuty = 0.0f;
      commandSetPosDeg01(tgt, nowMs);
      return;
    }
    if (_jogPendingDir != 0) {
      const int8_t next = _jogPendingDir;
      _jogPendingDir = 0;
      _jogDir = next;
      _jogDecel = false;
      _jogRampStartDeg01 = curOutDeg01;
      _lastAppliedDuty = 0.0f;
      return;
    }
    clearJogState_();
    _lastAppliedDuty = 0.0f;
    return;
  }

  _jogActive = true;
  _jogDecel = true;
  _jogDecelStartDuty = dutyAbs;
  _jogDecelStartDeg01 = curOutDeg01;
  _jogDecelDistDeg = brakeDist;
}

void MotionController::resumeJogAccelFromDuty_(int32_t curOutDeg01, float dutyAbs, float pwmMax,
                                               float rampDistDeg, float pwmMin) {
  _jogDecel = false;
  _jogPendingDir = 0;

  // Exakte Umkehrung des Hochrampen-Profils aus updateJog_():
  //   traveled < soft : PWM = creep + a * (pwmMin - creep), a = traveled / soft
  //   sonst           : PWM = pwmMin + a * (pwmMax - pwmMin), a = (traveled - soft) / (ramp - soft)
  // So setzt die Hochrampe genau bei der aktuellen PWM wieder an (kein Sprung).
  const float softDistDeg = kJogSoftDistDeg;
  float denom = rampDistDeg - softDistDeg;
  if (denom < 0.5f) denom = 0.5f;
  float creepPwm = pwmMin * 0.25f;
  if (creepPwm < 5.0f) creepPwm = 5.0f;
  if (creepPwm > pwmMin) creepPwm = pwmMin;

  float traveledDeg = 0.0f;
  if (dutyAbs >= pwmMin) {
    const float span = pwmMax - pwmMin;
    float alpha = 0.0f;
    if (span > 0.1f) alpha = (dutyAbs - pwmMin) / span;
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    traveledDeg = softDistDeg + alpha * denom;
  } else {
    const float spanC = pwmMin - creepPwm;
    float a = 0.0f;
    if (spanC > 0.1f) a = (dutyAbs - creepPwm) / spanC;
    if (a < 0.0f) a = 0.0f;
    if (a > 1.0f) a = 1.0f;
    traveledDeg = a * softDistDeg;
  }
  _jogRampStartDeg01 = curOutDeg01 - (int32_t)_jogDir * (int32_t)lroundf(traveledDeg * 100.0f);
}

bool MotionController::commandJog(uint8_t dir, uint32_t nowMs) {
  if (!_encoder) return false;
  bool referenced = (_homing && _homing->isReferenced());
  if (_encoder->getEncoderType() == ENCTYPE_ABSOLUTE_SSI) {
    referenced = _encoder->isSsiValid();
  } else if (_encoder->isInclinometer()) {
    referenced = _encoder->isInclinoValid();
  } else if (_encoder->isHh12()) {
    referenced = _encoder->isHh12Valid();
  }
  // Ohne Endschalter: JOG auch unreferenziert (CPR-Einmessfahrt).
  // Service-JOG / Setup: explizit ohne Ref/Encoder-Gueltigkeit.
  const bool allowUnrefJog = (_board && _board->getEndstopCount() == 0);
  const bool serviceJog = (_cfg.serviceJog && *_cfg.serviceJog);
  const bool setupMode = (_cfg.setupMode && *_cfg.setupMode);
  if (!referenced && !allowUnrefJog && !serviceJog && !setupMode) return false;
  if (!(dir == 1 || dir == 2)) return false;

  // JOG und Positionsfahrt schliessen sich aus.
  // Laeuft der Rotor dabei noch (Positionsfahrt, Bremsrampe, Feinphase), wird die aktuelle
  // PWM + Richtung uebernommen: gleiche Richtung -> ohne Bremsen weiter (Hochrampe setzt bei
  // der aktuellen PWM an), Gegenrichtung -> JOG-Bremsrampe, dann umkehren.
  // (resetControllerState() setzt die PWM sonst auf 0 = abruptes Anhalten.)
  float carryDuty = 0.0f;
  int8_t carryDir = 0;
  if (_posActive) {
    if (fabsf(_lastAppliedDuty) > 2.0f) {
      carryDuty = _lastAppliedDuty;
      carryDir = (carryDuty > 0.0f) ? +1 : -1;
    }
    resetControllerState(nowMs);
  }

  const int8_t signedDir = (dir == 1) ? -1 : +1; // 1=amin, 2=amax

  float rampDistDeg = (_cfg.rampDistDeg) ? (*_cfg.rampDistDeg) : 30.0f;
  if (!std::isfinite(rampDistDeg) || rampDistDeg < 0.5f) rampDistDeg = 0.5f;
  float pwmMax = (_cfg.pwmMaxAbs) ? fabsf(*_cfg.pwmMaxAbs) : 100.0f;
  if (!std::isfinite(pwmMax) || pwmMax < 5.0f) pwmMax = 100.0f;
  float pwmMin = (_cfg.pwmKickMinAbs) ? fabsf(*_cfg.pwmKickMinAbs) : 8.0f;
  if (pwmMin < 1.0f) pwmMin = 1.0f;
  if (pwmMin > pwmMax) pwmMin = pwmMax;

  // Setup: ungeklemmter Winkel — sonst bleibt curJog unter Amin bei 0
  // (Hochrampe/Bremsweg hängen, JOG+ fährt bis 0 durch).
  int32_t curEnc = 0;
  _encoder->getPositionDeg01(curEnc, !setupMode);
  const int32_t curOut = encoderDeg01ToOutputDeg01_(curEnc);
  const int32_t curJog = setupMode ? curEnc : curOut;

  if (!_jogActive && carryDir != 0) {
    // Laufende Positionsfahrt in JOG uebernehmen (PWM bleibt erhalten).
    _jogActive = true;
    _jogDir = carryDir;
    _jogPendingDir = 0;
    _jogDecel = false;
    _lastAppliedDuty = carryDuty;
    _posStartMs = nowMs;
    _haveLastCounts = false;
    _speedMeasDegPerSec = 0.0f;
    _lastSpeedSampleMs = nowMs;
    resumeJogAccelFromDuty_(curJog, fabsf(carryDuty), pwmMax, rampDistDeg, pwmMin);
  }

  const float dutyAbs = fabsf(_lastAppliedDuty);

  if (!_jogActive) {
    _jogActive = true;
    _jogDir = signedDir;
    _jogPendingDir = 0;
    _jogDecel = false;
    _jogRampStartDeg01 = curJog;
    _posStartMs = nowMs; // Timeout-Schutz analog Positionsfahrt
    // SoftAP-Web: sofort SETPWM (keine Null-Phase vor dem ersten update).
    // Bus: bei 0 starten, Rampe in updateJog_.
    if (_cfg.softApActive && *_cfg.softApActive) {
      _lastAppliedDuty = (float)signedDir * pwmMax;
    } else {
      _lastAppliedDuty = 0.0f;
    }
    // Speed-Messung fuer Abbremsweg neu aufsetzen
    _haveLastCounts = false;
    _speedMeasDegPerSec = 0.0f;
    _lastSpeedSampleMs = nowMs;
    return true;
  }

  // Gleiche Richtung: ggf. Abbremsen abbrechen und weiterfahren
  if (signedDir == _jogDir) {
    if (_jogDecel) {
      resumeJogAccelFromDuty_(curJog, dutyAbs, pwmMax, rampDistDeg, pwmMin);
    }
    _jogPendingDir = 0;
    _posStartMs = nowMs;
    return true;
  }

  // Richtungswechsel: Bus = Abbremsen dann umkehren; SoftAP-Web = sofort umkehren
  if (_cfg.softApActive && *_cfg.softApActive) {
    _jogDir = signedDir;
    _jogPendingDir = 0;
    _jogDecel = false;
    _jogRampStartDeg01 = curJog;
    _lastAppliedDuty = 0.0f;
    _posStartMs = nowMs;
    return true;
  }
  _jogPendingDir = signedDir;
  if (!_jogDecel) {
    startJogDecel_(nowMs, curJog, dutyAbs, pwmMax, rampDistDeg);
  }
  _posStartMs = nowMs;
  return true;
}

void MotionController::commandJogStop(uint32_t nowMs) {
  if (!_jogActive) {
    return;
  }

  // SoftAP-Web: keine Abbremsrampe — sofort Stopp (Bus-JOG unveraendert).
  if (_cfg.softApActive && *_cfg.softApActive) {
    clearJogState_();
    _lastAppliedDuty = 0.0f;
    return;
  }

  float rampDistDeg = (_cfg.rampDistDeg) ? (*_cfg.rampDistDeg) : 30.0f;
  if (!std::isfinite(rampDistDeg) || rampDistDeg < 0.5f) rampDistDeg = 0.5f;
  float pwmMax = (_cfg.pwmMaxAbs) ? fabsf(*_cfg.pwmMaxAbs) : 100.0f;
  if (!std::isfinite(pwmMax) || pwmMax < 5.0f) pwmMax = 100.0f;

  const bool setupMode = (_cfg.setupMode && *_cfg.setupMode);
  int32_t curEnc = 0;
  if (_encoder) _encoder->getPositionDeg01(curEnc, !setupMode);
  const int32_t curOut = encoderDeg01ToOutputDeg01_(curEnc);
  const int32_t curJog = setupMode ? curEnc : curOut;
  const float dutyAbs = fabsf(_lastAppliedDuty);

  _jogPendingDir = 0; // Stopp hat Vorrang vor Umkehr
  if (_jogDecel) {
    // Bereits am Abbremsen: Bremsweg auf aktuelle Rest-PWM neu skalieren
    startJogDecel_(nowMs, curJog, dutyAbs, pwmMax, rampDistDeg);
    return;
  }
  startJogDecel_(nowMs, curJog, dutyAbs, pwmMax, rampDistDeg);
}

float MotionController::updateJog_(uint32_t nowMs, uint32_t dtMs) {
  if (!_jogActive || !_encoder) {
    clearJogState_();
    _lastAppliedDuty = 0.0f;
    return 0.0f;
  }

  if (dtMs == 0) dtMs = 1;
  if (dtMs > 50) dtMs = 50;

  const float pwmMax = updatePwmMaxAbsEffective(dtMs);
  float pwmMin = (_cfg.pwmKickMinAbs) ? fabsf(*_cfg.pwmKickMinAbs) : 8.0f;
  if (pwmMin < 1.0f) pwmMin = 1.0f;
  if (pwmMin > pwmMax) pwmMin = pwmMax;

  float rampDistDeg = (_cfg.rampDistDeg) ? (*_cfg.rampDistDeg) : 30.0f;
  if (!std::isfinite(rampDistDeg) || rampDistDeg < 0.5f) rampDistDeg = 0.5f;

  // Timeout analog Positionsfahrt — nicht bei Service-/Setup-JOG (SoftAP-Web
  // sendet kein zyklisches GETPOSDG; sonst SE_POS_TIMEOUT).
  const bool serviceJogTo = (_cfg.serviceJog && *_cfg.serviceJog);
  const bool setupMode = (_cfg.setupMode && *_cfg.setupMode);
  const uint32_t posTimeout = (_cfg.posTimeoutMs) ? (*_cfg.posTimeoutMs) : 60000;
  if (!serviceJogTo && !setupMode && (nowMs - _posStartMs) > posTimeout) {
    clearJogState_();
    _posTimeoutEvent = true;
    _lastAppliedDuty = 0.0f;
    return 0.0f;
  }

  // Setup: ungeklemmter Winkel (auch negativ / >amax). Geklemmt wäre unter Amin
  // immer 0 → traveled=0 → nur minPWM, und JOG-Stopp bremst erst bei 0 ab.
  int32_t curEnc = 0;
  _encoder->getPositionDeg01(curEnc, !setupMode);
  const int32_t curOut = encoderDeg01ToOutputDeg01_(curEnc);
  const int32_t curJog = setupMode ? curEnc : curOut;
  const int32_t amin = axisMinDeg01();
  const int32_t amax = axisMaxDeg01();
  const long countsNow = motionCountsNow_();

  // Speed waehrend JOG immer messen (sonst bleibt _speedMeasDegPerSec=0 und
  // die Abbremsung denkt "langsam" -> harter Stopp bei 100% PWM).
  {
    const uint32_t speedIntervalMs = (_cfg.speedMeasIntervalMs) ? (*_cfg.speedMeasIntervalMs) : 25;
    uint32_t dtSpeedMs = nowMs - _lastSpeedSampleMs;
    if (dtSpeedMs >= speedIntervalMs) {
      if (dtSpeedMs == 0) dtSpeedMs = 1;
      _lastSpeedSampleMs = nowMs;
      const float dtSpeed = (float)dtSpeedMs / 1000.0f;
      const int32_t cpr = _encoder->getCountsPerRevActual();
      if (!_haveLastCounts || cpr <= 0) {
        _haveLastCounts = true;
        _lastCounts = countsNow;
      } else {
        const long dCounts = countsNow - _lastCounts;
        _lastCounts = countsNow;
        const int32_t span01 = (!isAbsoluteSsiMotion_() && axisMaxDeg01() > 36000)
                                   ? 36000
                                   : axisMaxDeg01();
        const float degPerCount = isAbsoluteSsiMotion_() ? outputDegPerCount_()
                                                          : ((float)span01 / 100.0f / (float)cpr);
        _speedMeasDegPerSec = ((float)dCounts * degPerCount) / dtSpeed;
      }
    }
  }

  // Am harten Limit: sofort aus (im Setup-Modus aus — Einmessen unter Amin / ueber Amax)
  if (!setupMode) {
    if (_jogDir > 0 && curOut >= amax) {
      if (_jogPendingDir != 0) {
        const int8_t next = _jogPendingDir;
        _jogPendingDir = 0;
        _jogDir = next;
        _jogDecel = false;
        _jogRampStartDeg01 = curOut;
        _lastAppliedDuty = 0.0f;
      } else {
        clearJogState_();
        _lastAppliedDuty = 0.0f;
      }
      return 0.0f;
    }
    if (_jogDir < 0 && curOut <= amin) {
      if (_jogPendingDir != 0) {
        const int8_t next = _jogPendingDir;
        _jogPendingDir = 0;
        _jogDir = next;
        _jogDecel = false;
        _jogRampStartDeg01 = curOut;
        _lastAppliedDuty = 0.0f;
      } else {
        clearJogState_();
        _lastAppliedDuty = 0.0f;
      }
      return 0.0f;
    }
  }

  const bool softApJog = (_cfg.softApActive && *_cfg.softApActive);

  // SoftAP-Web: keine Hoch-/Abbremsrampe — sofort SETPWM bzw. sofort Stopp.
  // Bus-JOG bleibt bei der weichen Rampe (unten).
  if (softApJog) {
    if (_jogDecel) {
      clearJogState_();
      _lastAppliedDuty = 0.0f;
      return 0.0f;
    }
    const float dutyAbs = pwmMax;
    if (!setupMode) {
      // Harter Stopp an der Achsgrenze (ohne Bremsrampe)
      if ((_jogDir > 0 && curOut >= amax) || (_jogDir < 0 && curOut <= amin)) {
        clearJogState_();
        _lastAppliedDuty = 0.0f;
        return 0.0f;
      }
    }
    _lastAppliedDuty = (float)_jogDir * dutyAbs;
    return _lastAppliedDuty;
  }

  if (!_jogDecel) {
    // Hochrampe mit Soft-Start (nur Bus-JOG):
    // Nicht sofort minPwm (~35%) — sonst ist ein Tip schon mehrere Grad weg.
    // Erste ~1,5°: sanft von niedriger Creep-PWM auf pwmMin, danach pwmMin->pwmMax.
    int32_t traveled01 = (_jogDir > 0) ? (curJog - _jogRampStartDeg01)
                                       : (_jogRampStartDeg01 - curJog);
    if (traveled01 < 0) traveled01 = 0;
    float traveledDeg = (float)traveled01 / 100.0f;

    const float softDistDeg = kJogSoftDistDeg;
    float dutyAbs = 0.0f;
    float creepPwm = pwmMin * 0.25f;
    if (creepPwm < 5.0f) creepPwm = 5.0f;
    if (creepPwm > pwmMin) creepPwm = pwmMin;

    if (traveledDeg < softDistDeg) {
      float a = traveledDeg / softDistDeg;
      if (a < 0.0f) a = 0.0f;
      if (a > 1.0f) a = 1.0f;
      // Beim allerersten Tick etwas PWM, sonst kommt er nie los
      if (a < 0.05f) a = 0.05f;
      dutyAbs = creepPwm + a * (pwmMin - creepPwm);
    } else {
      float denom = rampDistDeg - softDistDeg;
      if (denom < 0.5f) denom = 0.5f;
      float a = (traveledDeg - softDistDeg) / denom;
      if (a > 1.0f) a = 1.0f;
      if (a < 0.0f) a = 0.0f;
      dutyAbs = pwmMin + a * (pwmMax - pwmMin);
    }

    // Vor Achsgrenze rechtzeitig abbremsen (Setup: keine Soft-Grenze)
    if (!setupMode) {
      float remainDeg = (_jogDir > 0) ? ((float)(amax - curOut) / 100.0f)
                                      : ((float)(curOut - amin) / 100.0f);
      if (remainDeg < 0.0f) remainDeg = 0.0f;
      float neededBrake = jogBrakeDistDeg_(dutyAbs, pwmMax, rampDistDeg);
      if (neededBrake < 0.25f) neededBrake = 0.25f;
      if (remainDeg <= neededBrake) {
        _jogPendingDir = 0;
        startJogDecel_(nowMs, curOut, dutyAbs, pwmMax, rampDistDeg);
        // Fall-through in Decel-Zweig unten in diesem Aufruf
      } else {
        _lastAppliedDuty = (float)_jogDir * dutyAbs;
        return _lastAppliedDuty;
      }
    } else {
      _lastAppliedDuty = (float)_jogDir * dutyAbs;
      return _lastAppliedDuty;
    }
  }

  // Abbremsen: gleichmaessige Rampe startDuty -> 0 ueber genau _jogDecelDistDeg
  // duty = start * (1 - s/dist). Kein fruehes Abschneiden auf minPwm.
  if (_jogDecel) {
    int32_t traveled01 = (_jogDir > 0) ? (curJog - _jogDecelStartDeg01)
                                       : (_jogDecelStartDeg01 - curJog);
    if (traveled01 < 0) traveled01 = 0;
    float traveledDeg = (float)traveled01 / 100.0f;
    float dist = _jogDecelDistDeg;
    if (dist < 0.05f) dist = 0.05f;

    float alpha = 1.0f - (traveledDeg / dist);
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    float dutyAbs = _jogDecelStartDuty * alpha;

    if (traveledDeg >= dist || dutyAbs < 1.0f) {
      const bool hadPendingPos = _jogPendingPos;
      const int32_t pendingPos = _jogPendingPosDeg01;
      const int8_t pendingDir = _jogPendingDir;

      clearJogState_();
      _lastAppliedDuty = 0.0f;

      if (pendingDir != 0) {
        _jogActive = true;
        _jogDir = pendingDir;
        _jogDecel = false;
        _jogRampStartDeg01 = curJog;
        return 0.0f;
      }
      if (hadPendingPos) {
        commandSetPosDeg01(pendingPos, nowMs);
      }
      return 0.0f;
    }

    _lastAppliedDuty = (float)_jogDir * dutyAbs;
    return _lastAppliedDuty;
  }

  _lastAppliedDuty = 0.0f;
  return 0.0f;
}

void MotionController::commandStopToCurrentPosition(uint32_t nowMs) {
  // STOP:
  // - Position merken, an der STOP ankam (Stop-Punkt)
  // - NICHT abrupt auf 0 gehen!
  // - Stattdessen ein virtuelles Bremsziel in aktueller Bewegungsrichtung erzeugen,
  //   sodass die gleiche Abbremsrampe gefahren wird wie am Ende einer normalen Bewegung.
  // - Nach Stillstand zum Stop-Punkt zurueckfahren (inkl. Feinzone).

  if (!_homing || !_encoder) {
    resetControllerState(nowMs);
    return;
  }

  // Waehrend Homing: STOP ist hier ein harter Abbruch der Motion (Homing steuert selbst)
  if (_homing->isActive()) {
    resetControllerState(nowMs);
    return;
  }

  // JOG laeuft: proportional abbremsen (eigene Logik), kein STOP-Rueckfahr-Pfad
  if (_jogActive) {
    commandJogStop(nowMs);
    return;
  }

  // Wenn gerade keine Positionsfahrt laeuft: normales Stop.
  if (!_posActive) {
    resetControllerState(nowMs);
    return;
  }

  int32_t curDeg01 = 0;
  _encoder->getPositionDeg01(curDeg01);


  // ------------------------------------------------------------------
  // Neues Ziel in Gegenrichtung WAERHREND normaler Abbremsphase
  // ------------------------------------------------------------------
  // Problem:
  // - Wenn wir bereits im Ramp-Down (Abbremsphase) zum aktuellen Ziel sind
  //   und es kommt ein neues Ziel in Gegenrichtung, dann wuerde ein direktes
  //   Umschalten des _targetDeg01 die Abbremsrampe "neu starten".
  // - Dadurch faehrt der Rotor unnötig weit und das Verhalten wirkt traege.
  //
  // Stop-Punkt merken
  _stopPointActive = true;
  _stopPointDeg01 = curDeg01;
  _stopIssuedMs = nowMs;

  // Nach dem Bremsen wollen wir GENAU zu diesem Stop-Punkt zurueck.
  _pendingHasTarget = true;
  _pendingTargetDeg01 = encoderDeg01ToOutputDeg01_(curDeg01);

  // Virtuelles Bremsziel anfordern (Berechnung erfolgt im update(), weil dort accel + Speed verfuegbar sind)
  _brakeRequest = true;
  _brakeActive = false;
  _brakeReason = 1; // STOP
  _brakeIssuedMs = nowMs;

  // Timeout neu starten
  _posStartMs = nowMs;

  // KICK deaktivieren, waehrend wir ausrollen/bremsen
  _kickActive = false;
  // Feinphase-Bremse ggf. abbrechen (STOP hat Vorrang)
  _motorBrakeRequested = false;
  _fineExactMode = false;
  _fineExactRetryCount = 0;


  // Arrival-Logik zuruecksetzen (sonst koennte er zu frueh "fertig" werden)
  _inTol = false;
  _inTolSinceMs = 0;
}

bool MotionController::getCurrentPositionDeg01(int32_t& outDeg01) const {
  if (!_encoder) return false;
  const bool setupMode = (_cfg.setupMode && *_cfg.setupMode);
  int32_t encDeg01 = 0;
  // Setup: ohne Achsklemme (Counts → Winkel auch negativ / >amax).
  if (!_encoder->getPositionDeg01(encDeg01, !setupMode)) return false;

  if (setupMode) {
    outDeg01 = encDeg01;
    return true;
  }

  // RS485 gibt immer Abtriebswinkel zurueck.
  outDeg01 = encoderDeg01ToOutputDeg01_(encDeg01);
  return true;
}

void MotionController::commandClearMotionForSetRef(uint32_t nowMs) {
  resetControllerState(nowMs);
}

bool MotionController::commandSetPosDeg01(int32_t tgtDeg01, uint32_t nowMs) {
  if (!_encoder) return false;
  bool referenced = (_homing && _homing->isReferenced());
  if (_encoder->getEncoderType() == ENCTYPE_ABSOLUTE_SSI) {
    referenced = _encoder->isSsiValid();
  } else if (_encoder->isInclinometer()) {
    referenced = _encoder->isInclinoValid();
  } else if (_encoder->isHh12()) {
    referenced = _encoder->isHh12Valid();
  }
  if (!referenced) return false;

  // ------------------------------------------------------------------
  // JOG -> SETPOSDG: IMMER gleiche gleichmaessige PWM-Rampe wie JOG:0
  // ------------------------------------------------------------------
  // Bremsweg = rampDist * (aktuellePWM / pwmMax), duty linear -> 0.
  // Kein Direkt-Handoff in die Positionsfahrt (das wuerde die Rampe ueberspringen).
  // Danach aus Stillstand zum SETPOSDG-Ziel.
  if (_jogActive) {
    float rampDistDeg = (_cfg.rampDistDeg) ? (*_cfg.rampDistDeg) : 30.0f;
    if (!std::isfinite(rampDistDeg) || rampDistDeg < 0.5f) rampDistDeg = 0.5f;
    float pwmMax = (_cfg.pwmMaxAbs) ? fabsf(*_cfg.pwmMaxAbs) : 100.0f;
    if (!std::isfinite(pwmMax) || pwmMax < 5.0f) pwmMax = 100.0f;

    const bool setupModeH = (_cfg.setupMode && *_cfg.setupMode);
    int32_t curEncH = 0;
    _encoder->getPositionDeg01(curEncH, !setupModeH);
    const int32_t curOutH = encoderDeg01ToOutputDeg01_(curEncH);
    const int32_t curJogH = setupModeH ? curEncH : curOutH;
    const float dutyAbsH = fabsf(_lastAppliedDuty);

    if (_jogDir == 0 && dutyAbsH > 1.0f) {
      _jogDir = (_lastAppliedDuty > 0.0f) ? +1 : -1;
    }

    _jogPendingPos = true;
    _jogPendingPosDeg01 = tgtDeg01;
    _jogPendingDir = 0;
    _posActive = false;
    startJogDecel_(nowMs, curJogH, dutyAbsH, pwmMax, rampDistDeg);
    return true;
  }

  // Start aus Stillstand?
  // Wenn wir am Ziel in der Feinjustage stehen und ein neues Ziel kommt,
  //  soll die Justage sofort abgebrochen werden und die neue Fahrt wie aus Stillstand starten.)
  bool startingFromIdle = (!_posActive);

  // Istposition fuer Richtungsentscheidung
  int32_t curDeg01 = 0;
  _encoder->getPositionDeg01(curDeg01);

  // ------------------------------------------------------------------
  // Neues Ziel waehrend Bremsrampe (STOP / Richtungswechsel)
  // ------------------------------------------------------------------
  // Deterministisch:
  // - Waehren aktiver Bremssequenz gilt "latest target wins".
  // - Kein Direkt-Umbau der laufenden Bremsung.
  // - Nach Brems-Hold immer weicher Neustart auf das zuletzt gemerkte Ziel.
  if (_posActive && (_brakeRequest || _brakeActive || _brakeHoldActive)) {
    _pendingHasTarget = true;
    _pendingTargetDeg01 = tgtDeg01;
    // Nach Brems-Hold weich neu starten.
    _pendingSoftStart = true;

    // Ein evtl. gemerkter STOP-Punkt ist ab jetzt irrelevant (neues Ziel hat Vorrang)
    _stopPointActive = false;
    _stopPointDeg01 = 0;
    _stopIssuedMs = 0;

    // Timeout neu starten, damit wir im Bremsen nicht in ein altes Timeout laufen.
    _posStartMs = nowMs;
    return true;
  }


  // ------------------------------------------------------------------
  // Neues Ziel in Gegenrichtung WAERHREND normaler Abbremsphase (Ramp-Down)
  // ------------------------------------------------------------------
  // Wenn wir bereits im Ramp-Down zum aktuellen Ziel sind und es kommt ein neues Ziel
  // in Gegenrichtung, dann wuerde ein direktes Umschalten des _targetDeg01 die
  // Abbremsrampe "neu starten". Das fuehrt zu unnötig viel Weg und wirkt traege.
  //
  // Gewuenscht:
  // - Die laufende Abbremsrampe zum aktuellen Ziel sauber zu Ende fahren (bis Stillstand)
  // - Danach erst in die Gegenrichtung zum neuen Ziel starten.
  //
  // Umsetzung:
  // - Wenn _decelPhaseActive==true und das neue Ziel die Richtung umkehrt,
  //   merken wir nur das neue Ziel als pending.
  // - KEIN neuer _brakeRequest: wir sind bereits in der Abbremsrampe.
  if (_posActive && !_brakeRequest && !_brakeActive && !_brakeHoldActive && _decelPhaseActive) {
    const int32_t curOutNow = encoderDeg01ToOutputDeg01_(curDeg01);
    const int32_t oldOutNow = encoderDeg01ToOutputDeg01_(_targetDeg01);

    // Aktuelle Bewegungsrichtung (bevorzugt aus PWM)
    int8_t curDir = 0;
    if (fabsf(_lastAppliedDuty) > 1.0f) {
      curDir = (_lastAppliedDuty > 0.0f) ? +1 : -1;
    } else {
      const int32_t errOldOut = computeErrorDeg01(oldOutNow, curOutNow);
      curDir = (errOldOut > 0) ? +1 : (errOldOut < 0 ? -1 : 0);
    }

    const int32_t errNewOut = computeErrorDeg01(tgtDeg01, curOutNow);
    const int8_t newDir = (errNewOut > 0) ? +1 : (errNewOut < 0 ? -1 : 0);

    if (curDir != 0 && newDir != 0 && newDir != curDir) {
      // Neues Ziel in Gegenrichtung waehrend Decel:
      // nur als pending merken und laufende Decel unveraendert zu Ende fahren.
      _pendingHasTarget = true;
      _pendingTargetDeg01 = tgtDeg01;
      _pendingSoftStart = true;

      // Keine neue Bremssequenz triggern (verhindert "doppelte Rampe").
      // Timeout neu starten, damit wir waehrend der Rest-Decel nicht in ein altes Timeout laufen.
      _posStartMs = nowMs;
      return true;
    }
  }

  // Wenn wir praktisch stehen (Feinjustage/Ankunft), behandeln wir das neue Ziel wie einen Start aus Stillstand.
  // Dadurch gibt es sofort wieder die Standardrampe/KICK, statt in einer langsamen Justage zu verharren.
  if (!startingFromIdle && !_brakeActive && !_brakeRequest) {
    const uint32_t idleHoldMs = 120;
    const bool noMoveStable = (nowMs - _noMoveSinceMs) >= idleHoldMs;

    const float idleMeasTol = 0.4f; // deg/s
    const bool speedSmall = (fabsf(_speedMeasDegPerSec) <= idleMeasTol) && (fabsf(_speedCmdRampDegPerSec) <= 1.0f);

    // Sonderfall "Umkehren in der Feinphase".
    // Wenn wir kurz vor dem Ziel sind (Feinfenster) und ein neues Ziel in Gegenrichtung kommt,
    // darf die Logik NICHT in die Bremsfahrt schalten. Grund:
    // - In der Bremsfahrt ist der Fein-Kick deaktiviert und die Brems-PWM wird niemals erhoeht.
    // - Wenn wir dabei am mechanischen Anschlag / hoher Haftreibung stehen, kann das zu einem
    //   scheinbaren "Freeze" fuehren (Motor stoppt, posActive bleibt true) bis zum Timeout.
    // Darum behandeln wir neue Ziele im Feinfenster wie einen Start aus Stillstand:
    // -> Feinjustage/Brems-Hold wird abgebrochen
    // -> neue Fahrt startet sofort mit Standardrampe + KICK.
    int32_t fineWinDeg01 = effectiveFineWindowDeg01_();
    const int32_t errToOldDeg01 = computeErrorDeg01(_targetDeg01, curDeg01);
    const int32_t absErrToOldDeg01 = (errToOldDeg01 < 0) ? -errToOldDeg01 : errToOldDeg01;
    const bool inFineWindowNow = (fineWinDeg01 > 0 && absErrToOldDeg01 <= fineWinDeg01);

    // Zus. Voraussetzung: wir sind wirklich langsam (sonst wuerde ein harter Richtungswechsel zu ruppig).
    const bool allowFineAbort = speedSmall;


    // WICHTIG:
    // In der Feinphase darf ein neues Ziel in GLEICHER Richtung NICHT wie ein "Start aus Stillstand"
    // behandelt werden, sonst gibt es PWM-Spruenge (Kick/zu schnelle Slew-Rate).
    // Nur bei echter Umkehr (Richtungswechsel) oder wenn wir praktisch stehen, wird "startingFromIdle" gesetzt.
    //
    // curDirHint: _moveDir bleibt oft auf der GROB-Richtung, waehrend die Fein-Korrektur schon
    // mit PWM in die Gegenrichtung laeuft -> immer zuerst Ist-PWM, sonst Fehler zum Ziel.
    int8_t curDirHint = _moveDir;
    if (fabsf(_lastAppliedDuty) > 1.0f) {
      curDirHint = (_lastAppliedDuty > 0.0f) ? +1 : -1;
    } else if (curDirHint == 0) {
      curDirHint = (errToOldDeg01 > 0) ? +1 : (errToOldDeg01 < 0 ? -1 : 0);
    }

    const int32_t curOutDeg01_hint = encoderDeg01ToOutputDeg01_(curDeg01);
    const int32_t errNewOut_hint = computeErrorDeg01(tgtDeg01, curOutDeg01_hint);
    const int8_t newDirHint = (errNewOut_hint > 0) ? +1 : (errNewOut_hint < 0 ? -1 : 0);

    const bool fineAbortDueToDirChange =
        (inFineWindowNow && allowFineAbort && curDirHint != 0 && newDirHint != 0 && newDirHint != curDirHint);

    if ((noMoveStable && speedSmall) || fineAbortDueToDirChange) {
      startingFromIdle = true;
    }
  }

  // STOP/Brake abbrechen, wenn ein neues Ziel kommt
  // Neues Ziel kann Fahrt verlaengern oder aendern.
  _stopPointActive = false;
  _stopPointDeg01 = 0;
  _stopIssuedMs = 0;

  // Feinphase-Bremse abbrechen: neues Ziel kommt -> normale Fahrtlogik
  _motorBrakeRequested = false;

  // Zielrichtung bestimmen
  // RS485-Ziel ist Abtrieb (OUT). Der Encoder kann ggf. auf der Motorachse liegen.
  const int32_t curOutDeg01 = encoderDeg01ToOutputDeg01_(curDeg01);
  const int32_t errOutDeg01 = computeErrorDeg01(tgtDeg01, curOutDeg01);

  // Wiederholtes SETPOSDG auf dieselbe OUT-Lage nach Ankunft:
  // resetControllerState() setzt _targetDeg01=0, daher greift der alte Gleichheits-Check unten oft nicht.
  // Liegt der Restfehler nur in der Ankunftstoleranz und der Motor steht, wuerde sonst desiredDir
  // um 0 herum toggeln -> unterschiedliche Backlash-Abbildung (ENC-Ziel springt um ~Spiel).
  {
    int32_t tol01 = effectiveArriveTolDeg01_();
    const int32_t absErrOut = (errOutDeg01 < 0) ? -errOutDeg01 : errOutDeg01;
    const uint32_t holdMs = effectiveArriveHoldMs_();
    const bool stableNoMove = (nowMs - _noMoveSinceMs) >= holdMs;
    const bool quietMotor = (fabsf(_lastAppliedDuty) <= 1.0f);
    const bool noBrakePhase = !_brakeActive && !_brakeRequest && !_brakeHoldActive;
    if (noBrakePhase && quietMotor && stableNoMove && absErrOut <= tol01) {
      // Haengende Positionsfahrt beenden — sonst bleibt _posActive und blockiert
      // spaetere Bus-Fahrten, bis ein Service-Taster resetControllerState() macht.
      if (_posActive) {
        resetControllerState(nowMs);
        _lastAppliedDuty = 0.0f;
      }
      return true;
    }
  }

  const int8_t desiredDirNew = (errOutDeg01 > 0) ? +1 : (errOutDeg01 < 0 ? -1 : 0);// Aktuelle Bewegungsrichtung bestimmen

  // Gleiches SOLL (RS485 liefert OUT-Grad): _targetDeg01 liegt in Encoder-Koordinate —
  // direkter Vergleich tgtDeg01 == _targetDeg01 waere falsch (Backlash / Umrechnung).
  const int32_t currentTargetOutDeg01 = encoderDeg01ToOutputDeg01_(_targetDeg01);
  if (_posActive && tgtDeg01 == currentTargetOutDeg01 && !_brakeActive && !_brakeRequest) {
    // Display/Bridge sendet oft zyklisch dasselbe SETPOSDG. Timeout darf dabei
    // NICHT endlos verlaengert werden, wenn PWM schon ~0 ist — sonst haengt die
    // Fahrt ewig (Symptom: Bus tot, Service-Taster „heilt“ per Reset).
    const bool quietMotor = (fabsf(_lastAppliedDuty) <= 1.0f);
    if (quietMotor) {
      const int32_t inTol = effectiveInPosTolDeg01_();
      const bool inBand = (errOutDeg01 <= 0 && errOutDeg01 >= -inTol);
      if (inBand || (nowMs - _noMoveSinceMs) >= effectiveArriveHoldMs_()) {
        resetControllerState(nowMs);
        _lastAppliedDuty = 0.0f;
      }
      // Quiet: kein _posStartMs-Refresh → POS_TIMEOUT kann greifen.
      return true;
    }
    _posStartMs = nowMs;
    return true;
  }

  // Effektive Laufrichtung:
  // - Primär aus realem Bewegungszustand (Duty/Speed/Fehler zum alten Ziel),
  // - _moveDir nur als letzter Fallback.
  // Hintergrund: Bei kurzen Retargets kann _moveDir kurzzeitig "alt" sein und
  // faelschlich einen DIRCHANGE-Zweig triggern -> Ausrollweg in falsche Richtung.
  int8_t curDir = 0;
  if (fabsf(_lastAppliedDuty) > 1.0f) {
    curDir = (_lastAppliedDuty > 0.0f) ? +1 : -1;
  } else if (fabsf(_speedCmdRampDegPerSec) > 1.0f) {
    curDir = (_speedCmdRampDegPerSec > 0.0f) ? +1 : -1;
  } else if (fabsf(_speedMeasDegPerSec) > 1.0f) {
    curDir = (_speedMeasDegPerSec > 0.0f) ? +1 : -1;
  } else {
    const int32_t errOldEnc = computeErrorDeg01(_targetDeg01, curDeg01);
    curDir = (errOldEnc > 0) ? +1 : (errOldEnc < 0 ? -1 : 0);
    if (curDir == 0) {
      curDir = (_moveDir != 0) ? _moveDir : desiredDirNew;
    }
  }

  // Positionsfahrt aktivieren (kein kompletter Reset, damit "Weg verlaengern" glatt bleibt)
  _posActive = true;
  _posStartMs = nowMs;
  _inTol = false;
  _inTolSinceMs = 0;

  if (startingFromIdle) {
    _pwmRampUpAnchorAbs = -1.0f;
    // Startpunkt fuer Anfahr-Rampe setzen
    _rampStartDeg01 = curDeg01;
    _moveDir = desiredDirNew;
    armSsiRampStart_(motionCountsNow_());

    // KICK-Phase aktivieren: PWM wird angehoben, bis Encoder-Counts eine Bewegung zeigen.
    _pendingSoftStart = false;
    _kickSoftMode = false;
    _kickActive = true;
    _kickStartMs = nowMs;
    _kickStartCounts = motionCountsNow_();
    _kickDir = desiredDirNew;

    // Counts/Jitter vor dem echten "Ziehen" ignorieren.
    _kickDriveStarted = false;
    _kickDriveStartMs = 0;
    _kickDriveStartCounts = 0;

    // Speed-Messung neu initialisieren
    _haveLastCounts = false;
    _speedMeasDegPerSec = 0.0f;
    _lastSpeedSampleMs = nowMs;
    // Startrampe bei 0 beginnen
    _speedCmdDegPerSec = 0.0f;
    _speedCmdRampDegPerSec = 0.0f;

    // PI-Regler zuruecksetzen
    _iTermPwm = 0.0f;
    _pTermPwm = 0.0f;

    // PWM-Ausgang ebenfalls bei 0 starten
    _lastAppliedDuty = 0.0f;

    // Stillstands-Erkennung reset
    _haveMoveBaseline = false;
    _lastMoveCounts = motionCountsNow_();
    _noMoveSinceMs = nowMs;

    // ------------------------------------------------------------
    // Umkehrspiel-Kompensation beim Start aus Stillstand
    // ------------------------------------------------------------
    // Wenn der Encoder auf der MOTORACHSE sitzt (ENCTYPE_MOTOR_AXIS), sehen wir das Umkehrspiel nicht direkt.
    // Darum verschieben wir bei einem Richtungswechsel das Ziel um "backlash" in die neue Richtung.
    // Bei ENCTYPE_RING_OUTPUT (Encoder auf Ausgangsachse) wird NICHT kompensiert.
    armOutMapSlackIfReversing_(curDeg01, desiredDirNew);
    int32_t finalTgt = outputDeg01ToEncoderTargetDeg01_(tgtDeg01, desiredDirNew);

// Debug: zuletzt angewendete Backlash-Abbildung (Encoderziel - OUT-Ziel)
_lastBacklashAppliedDeg01 = finalTgt - tgtDeg01;

// clamp (Achsen-Wrap ist deaktiviert)
const int32_t amin = axisMinDeg01();
const int32_t amax = axisMaxDeg01();
if (finalTgt < amin) finalTgt = amin;
if (finalTgt > amax) finalTgt = amax;

// Ziel setzen (interner Regler arbeitet in Encoder-Koordinate)
_targetDeg01 = finalTgt;
    {
      const int32_t e0 = computeErrorDeg01(finalTgt, curDeg01);
      _posInitialAbsErrDeg01 = (e0 < 0) ? -e0 : e0;
    }

    // Kurze Fahrten (reine Feinzone oder Hybrid bis fineWin+Extra): kein Aggro-KICK
    // bis pwmMax. Sonst baut der KICK grosse Winkelgeschwindigkeit auf; nach Ende
    // des KICKs greift nur noch finePwmAbs -> mechanisch klar uebers Ziel (typ.
    // 318->316, Log zeigt z.B. ~301 bevor zurueckgeregelt wird).
    {
      int32_t fineWinKick = effectiveFineWindowDeg01_();
      if (fineWinKick > 0 &&
          _posInitialAbsErrDeg01 <= fineWinKick + kFineShortHybridExtraDeg01) {
        _kickActive = false;
        _kickSoftMode = false;
      }
    }

    // Brake/Pending loeschen
    _brakeRequest = false;
    _brakeActive = false;
    _brakeReason = 0;
    _pendingHasTarget = false;

_brakeHoldActive = false;
_brakeHoldStartMs = 0;

    return true;
  }

  // Waehrend der Fahrt: gleich/gegen Richtung unterscheiden
  //
  // WICHTIG:
  // Wenn _posActive noch true ist, der Rotor aber praktisch schon steht
  // (Duty ~0, kaum Restbewegung), darf ein neues Gegenziel NICHT erst eine
  // virtuelle Bremsfahrt in alter Richtung starten. Genau das erzeugt bei kleinen
  // Schrittbefehlen das massive "erst weglaufen, dann zurueck".
  const bool quasiStanding =
      (fabsf(_lastAppliedDuty) <= 1.0f) &&
      (((nowMs - _noMoveSinceMs) >= 40) || (fabsf(_speedCmdRampDegPerSec) <= 1.0f));

  // Low-Energy-Sonderfall:
  // Wenn wir am Ende bereits nur noch mit Min-PWM laufen und ein kurzes Gegenziel kommt,
  // wuerde eine neue Bremssequenz unnoetig Strecke verlaengern ("doppelte Rampe").
  // Dann direkt auf das neue Ziel umschalten (ohne weiteren Brake-Aufbau).
  if (!quasiStanding && desiredDirNew != 0 && curDir != 0 && desiredDirNew != curDir) {
    float kickMinAbsNow = (_cfg.pwmKickMinAbs) ? (*_cfg.pwmKickMinAbs) : 0.0f;
    if (kickMinAbsNow < 0.0f) kickMinAbsNow = -kickMinAbsNow;
    float finePwmAbsNow = (_cfg.finePwmAbs) ? (*_cfg.finePwmAbs) : 12.0f;
    if (finePwmAbsNow < 0.0f) finePwmAbsNow = -finePwmAbsNow;
    if (kickMinAbsNow > finePwmAbsNow) finePwmAbsNow = kickMinAbsNow;
    const float dutyAbsNow = fabsf(_lastAppliedDuty);

    int32_t absNewOutDeg01 = errOutDeg01;
    if (absNewOutDeg01 < 0) absNewOutDeg01 = -absNewOutDeg01;
    int32_t absOldOutDeg01 = computeErrorDeg01(currentTargetOutDeg01, curOutDeg01);
    if (absOldOutDeg01 < 0) absOldOutDeg01 = -absOldOutDeg01;

    int32_t fineWinNowDeg01 = effectiveFineWindowDeg01_();
    float rampDistDegNow = (_cfg.rampDistDeg) ? (*_cfg.rampDistDeg) : 0.0f;
    if (!std::isfinite(rampDistDegNow) || rampDistDegNow < 0.5f) rampDistDegNow = 0.5f;
    const int32_t rampDistNowDeg01 = (int32_t)lroundf(rampDistDegNow * 100.0f);

    // "MinPWM/Low-Energy": wir sind bereits im unteren Bereich (Fein-/Min-PWM),
    // nicht mehr in einer hochenergetischen Grobfahrt.
    const bool lowEnergyNow = (kickMinAbsNow > 0.01f) &&
                              (dutyAbsNow <= (finePwmAbsNow + 2.0f));
    // Optional nur wenn das alte Ziel ebenfalls schon nah ist (wir sind wirklich am Ende).
    const bool nearOldTargetNow = (absOldOutDeg01 <= (rampDistNowDeg01 + 2));
    const bool shortOpposite = (fineWinNowDeg01 > 0) &&
                               (absNewOutDeg01 <= (fineWinNowDeg01 + kFineShortHybridExtraDeg01 + 2));
    const bool shortOppositeFallback = (absNewOutDeg01 <= (rampDistNowDeg01 + 2));

    if (lowEnergyNow && nearOldTargetNow && (shortOpposite || shortOppositeFallback)) {
      _brakeRequest = false;
      _brakeActive = false;
      _brakeReason = 0;
      _brakeHoldActive = false;
      _brakeHoldStartMs = 0;
      _pendingHasTarget = false;
      _pendingSoftStart = false;

      _stopPointActive = false;
      _stopPointDeg01 = 0;
      _stopIssuedMs = 0;

      armOutMapSlackIfReversing_(curDeg01, desiredDirNew);
      int32_t finalTgt = outputDeg01ToEncoderTargetDeg01_(tgtDeg01, desiredDirNew);
      _lastBacklashAppliedDeg01 = finalTgt - tgtDeg01;
      const int32_t amin = axisMinDeg01();
      const int32_t amax = axisMaxDeg01();
      if (finalTgt < amin) finalTgt = amin;
      if (finalTgt > amax) finalTgt = amax;
      _targetDeg01 = finalTgt;
      {
        const int32_t e0 = computeErrorDeg01(finalTgt, curDeg01);
        _posInitialAbsErrDeg01 = (e0 < 0) ? -e0 : e0;
      }

      _moveDir = desiredDirNew;
      _rampStartDeg01 = curDeg01;
      armSsiRampStart_(motionCountsNow_());
      _pwmRampUpAnchorAbs = -1.0f;
      _kickActive = false;
      _posStartMs = nowMs;
      return true;
    }
  }

  if (!quasiStanding && desiredDirNew != 0 && curDir != 0 && desiredDirNew != curDir) {
    // Gegenrichtung in normaler Fahrt:
    // kontrolliert auslaufen (Rampe runter), Brems-Hold, dann weich neu starten.
    _pendingHasTarget = true;
    _pendingTargetDeg01 = tgtDeg01;

    _brakeRequest = true;
    _brakeActive = false;
    _brakeHoldActive = false;
    _brakeHoldStartMs = 0;

    _brakeReason = 2; // DIRCHANGE
    _brakeIssuedMs = nowMs;
    _pendingSoftStart = true;
    _kickActive = false;
    _posStartMs = nowMs;
    return true;
  }

  
  // ------------------------------------------------------------------
  // Neues Ziel ist in gleicher Richtung naeher als das alte Ziel.
  //        Zwei Unterfaelle — in BEIDEN soll die normale Rampe/Slew erhalten
  //        bleiben, nur der Weg dorthin ist anders:
  //
  //   Naeheres Ziel (Restweg verkleinert): nie pwmDown-Sprung auf Suchgeschwindigkeit.
  //   - Ausroll-Rampe von aktuellem |PWM| ueber min(Restweg, rampDist) auf Fein-PWM.
  //   - Nur im Feinfenster: direktes Umschalten.
  // ------------------------------------------------------------------
  if (_posActive && !_brakeRequest && !_brakeActive && !_brakeHoldActive) {
    const int32_t curOutDeg01_tmp = encoderDeg01ToOutputDeg01_(curDeg01);
    const int32_t oldOutDeg01_tmp = encoderDeg01ToOutputDeg01_(_targetDeg01);

    const int32_t errOldOut = computeErrorDeg01(oldOutDeg01_tmp, curOutDeg01_tmp);
    const int32_t errNewOut = computeErrorDeg01(tgtDeg01, curOutDeg01_tmp);

    const int32_t absOldOut = (errOldOut < 0) ? -errOldOut : errOldOut;
    const int32_t absNewOut = (errNewOut < 0) ? -errNewOut : errNewOut;

    const int8_t dirOldOut = (errOldOut > 0) ? +1 : (errOldOut < 0 ? -1 : 0);
    const int8_t dirNewOut = (errNewOut > 0) ? +1 : (errNewOut < 0 ? -1 : 0);

    const int8_t refDir = (dirOldOut != 0) ? dirOldOut : curDir;
    const bool sameDirCloser =
        (refDir != 0 && dirNewOut == refDir && absNewOut < absOldOut);

    if (sameDirCloser &&
        applyCloserTargetRamp_(tgtDeg01, curDeg01, desiredDirNew, absNewOut, dirNewOut, nowMs)) {
      return true;
    }
  }

// Neues Ziel in gleicher Richtung:
  // - wenn wir gerade bremsen wollten: Brake abbrechen
  _brakeRequest = false;
  _brakeActive = false;
  _brakeReason = 0;
  _pendingHasTarget = false;

  _brakeHoldActive = false;
  _brakeHoldStartMs = 0;

  // Ziel in gleicher Richtung verlaengern waehrend _decelPhaseActive:
  // _rampStartDeg01 = Ist; Hochlauf in update() von |lastAppliedDuty| bis pwmMax (Anker), nicht von pwmMinAbs.
  // SSI: _rampStartDeg01 bei Decel nicht neu setzen (Quantisierung wuerde Rampe staendig resetten).
  const float prevRampUpAnchorAbs = _pwmRampUpAnchorAbs;
  _pwmRampUpAnchorAbs = -1.0f;
  {
    float pwmMaxCfg = (_cfg.pwmMaxAbs) ? fabsf(*_cfg.pwmMaxAbs) : 100.0f;
    if (pwmMaxCfg < 5.0f) pwmMaxCfg = 100.0f;
    float kickM = (_cfg.pwmKickMinAbs) ? fabsf(*_cfg.pwmKickMinAbs) : 0.0f;
    if (kickM < 0.0f) kickM = -kickM;

    if (_decelPhaseActive && desiredDirNew != 0) {
      const int32_t curOutDeg01_tmp = encoderDeg01ToOutputDeg01_(curDeg01);
      const int32_t oldOutDeg01_tmp = encoderDeg01ToOutputDeg01_(_targetDeg01);

      int32_t absOldOut = computeErrorDeg01(oldOutDeg01_tmp, curOutDeg01_tmp);
      if (absOldOut < 0) absOldOut = -absOldOut;
      int32_t absNewOut = computeErrorDeg01(tgtDeg01, curOutDeg01_tmp);
      if (absNewOut < 0) absNewOut = -absNewOut;

      if (absNewOut > absOldOut + 2) {
        if (!isAbsoluteSsiMotion_()) {
          _rampStartDeg01 = curDeg01;
        }
        float anchor = fabsf(_lastAppliedDuty);
        if (anchor < kickM) anchor = kickM;
        if (anchor > pwmMaxCfg) anchor = pwmMaxCfg;
        // Auch bei bereits erreichtem pwmMax ankern. Sonst setzt der neue
        // Rampenstart upAlpha auf 0 und erzeugt einen unnoetigen PWM-Dip.
        if (anchor >= kickM) {
          _pwmRampUpAnchorAbs = anchor;
        }
      } else {
        // Ziel praktisch unveraendert: laufende Abbremsrampe samt Hochlauf-Anker
        // unveraendert lassen (Anker-Verlust wuerde pwmUp absenken -> PWM-Sprung).
        _pwmRampUpAnchorAbs = prevRampUpAnchorAbs;
      }
    } else if (_posActive && desiredDirNew != 0 && desiredDirNew == curDir) {
      // Hochlauf-Verlaengerung: Rampe von aktuellem Duty (Anker) neu starten.
      // Ohne _rampStartDeg01-Reset wuerde upAlpha durch groessere rampUpDistDegEff
      // sinken → PWM-Dip kurz runter, dann wieder hoch.
      if (!isAbsoluteSsiMotion_()) {
        _rampStartDeg01 = curDeg01;
      }
      if (_encoder) {
        armSsiRampStart_(motionCountsNow_());
      }
      float anchor = fabsf(_lastAppliedDuty);
      if (anchor < kickM) anchor = kickM;
      if (anchor > pwmMaxCfg) anchor = pwmMaxCfg;
      // Auch bei bereits erreichtem pwmMax ankern. Sonst setzt der neue
      // Rampenstart upAlpha auf 0 und erzeugt einen unnoetigen PWM-Dip.
      if (anchor >= kickM) {
        _pwmRampUpAnchorAbs = anchor;
      }
    }
  }

  if (_posActive && desiredDirNew != 0 && desiredDirNew == curDir) {
    int32_t absOldOutFt = computeErrorDeg01(currentTargetOutDeg01, curOutDeg01);
    if (absOldOutFt < 0) absOldOutFt = -absOldOutFt;
    int32_t absNewOutFt = errOutDeg01;
    if (absNewOutFt < 0) absNewOutFt = -absNewOutFt;
    if (absNewOutFt < absOldOutFt &&
        applyCloserTargetRamp_(tgtDeg01, curDeg01, desiredDirNew, absNewOutFt, desiredDirNew,
                               nowMs)) {
      return true;
    }
  }

  armOutMapSlackIfReversing_(curDeg01, desiredDirNew);
  clearRetargetDecelRamp_();
  commitOutTargetDeg01_(tgtDeg01, curDeg01, desiredDirNew);

  // Debug: zuletzt angewendete Backlash-Abbildung (Encoderziel - OUT-Ziel) — in commitOutTargetDeg01_
  return true;
}
// ============================================================================
// Update
// ============================================================================
float MotionController::update(uint32_t nowMs, uint32_t dtMs) {
  // Standard: keine aktive Motorbremse angefordert (wird unten ggf. gesetzt)
  _motorBrakeRequested = false;

  // Cruise ist Legacy (wird nicht mehr genutzt)
  if (!_board || !_encoder || !_homing) return 0.0f;

  // Homing laeuft: Motion liefert 0 (Homing steuert Motor direkt)
  if (_homing->isActive()) {
    _lastAppliedDuty = 0.0f;
    return 0.0f;
  }

  // HW Service-Taster (open-loop)
  const float handSpeed = (_cfg.handSpeedPercent) ? (*_cfg.handSpeedPercent) : 25.0f;
  bool srvLeft  = _board->readServiceLeft();
  bool srvRight = _board->readServiceRight();
  // SSI-Layout: physische Taster vertauscht gegenueber Typ 1/2 — nur hier umkehren
  // (Boot-Werksreset/SoftAP nutzen weiterhin die echten GPIO-Zuordnungen).
  if (_encoder->getEncoderType() == ENCTYPE_ABSOLUTE_SSI) {
    const bool tmp = srvLeft;
    srvLeft = srvRight;
    srvRight = tmp;
  }

  if (srvLeft && !srvRight) {
    resetControllerState(nowMs);
    _lastAppliedDuty = -handSpeed;
    return -handSpeed;
  }
  if (srvRight && !srvLeft) {
    resetControllerState(nowMs);
    _lastAppliedDuty = +handSpeed;
    return +handSpeed;
  }

  // Eigenstaendige JOG-Bewegung (RS485 JOG) — vor Positionsfahrt
  if (_jogActive) {
    return updateJog_(nowMs, dtMs);
  }

  // Keine Positionsfahrt
  if (!_posActive) {
    _lastAppliedDuty = 0.0f;
    return 0.0f;
  }

  // dt absichern (siehe Kommentar in aelteren Versionen)
  if (dtMs == 0) dtMs = 1;
  if (dtMs > 50) dtMs = 50;

  // PWM-Max geglaettet (z.B. bei RS485 SETPWM waehrend der Fahrt)
  const float pwmMaxEff = updatePwmMaxAbsEffective(dtMs);

  // Timeout
  const uint32_t posTimeout = (_cfg.posTimeoutMs) ? (*_cfg.posTimeoutMs) : 60000;
  if ((nowMs - _posStartMs) > posTimeout) {
    // Bisher wurde ein Positions-Timeout still beendet (kein Error).
    // Gewuenscht: Timeout wie normaler Fehler behandeln.
    // Die eigentliche Fehlerbehandlung (Safety-Fault + ERR-Broadcast) erfolgt
    // zentral in der INO. Hier setzen wir nur ein Event-Flag.
    resetControllerState(nowMs);
    _posTimeoutEvent = true;
    _lastAppliedDuty = 0.0f;
    return 0.0f;
  }

  // Istposition / Counts
  int32_t curDeg01 = 0;
  _encoder->getPositionDeg01(curDeg01);

  advanceOutMapFlank_(curDeg01);

  // Fahrweg seit dem letzten update()-Aufruf (Grad) — Grundlage des wegbasierten
  // PWM-Begrenzers (keine Zeitkonstanten).
  float travelDeg = 0.0f;
  if (_profLastPosValid) {
    int32_t dTravel01 = computeDeltaDeg01(curDeg01, _profLastPosDeg01);
    if (dTravel01 < 0) dTravel01 = -dTravel01;
    travelDeg = (float)dTravel01 / 100.0f;
  }
  _profLastPosDeg01 = curDeg01;
  _profLastPosValid = true;

  const long countsNow = motionCountsNow_();
  // Fuer Stillstand/KICK benutzen wir bewusst RAW-Counts.
  // Grund: Z-Korrektur / Offset-Korrektur kann die "korrigierten" Counts auch im Stillstand springen lassen
  // (z.B. +/- wenige Counts oder in groesseren Korrekturschritten). Das wuerde _noMoveSinceMs dauernd resetten
  // und STOP/Richtungswechsel in der Brems-Hold-Phase "haengen" lassen.


  // ------------------------------------------------------------
  // Stillstands-Erkennung ueber Encoder-Counts
  // ------------------------------------------------------------
  if (!_haveMoveBaseline) {
    _haveMoveBaseline = true;
    _lastMoveCounts = countsNow;
    _noMoveSinceMs = nowMs;
  } else {
    // Bei sehr hochaufloesenden Encodern (z.B. 160k CPR) koennen
    // Einzel-Counts durch Rauschen/Quantisierung flackern. Wenn wir hier schon
    // bei +/-1 Count "Bewegung" erkennen, resetten wir _noMoveSinceMs dauernd.
    // Das verhindert dann sowohl die Ankunfts-Erkennung (Stillstand) als auch
    // die automatische Losbrechhilfe.
    //
    // Darum: "Bewegung" erst ab einem kleinen Count-Schwellwert.
    const long moveDetectCounts = moveDetectCounts_();
    long d = countsNow - _lastMoveCounts;
    if (d < 0) d = -d;
    if (d >= moveDetectCounts) {
      _lastMoveCounts = countsNow;
      _noMoveSinceMs = nowMs;
    }
  }

  // ------------------------------------------------------------
  // ------------------------------------------------------------
  // Speed messen (vMeas): nur fuer Debug-Ausgabe (spart CPU).
  // ------------------------------------------------------------
  const bool dbgSpeed = (_cfg.debugEnabled && (*_cfg.debugEnabled));

  if (dbgSpeed) {
    const uint32_t speedIntervalMs = (_cfg.speedMeasIntervalMs) ? (*_cfg.speedMeasIntervalMs) : 25;
    uint32_t dtSpeedMs = nowMs - _lastSpeedSampleMs;

    if (dtSpeedMs >= speedIntervalMs) {
      if (dtSpeedMs == 0) dtSpeedMs = 1;
      _lastSpeedSampleMs = nowMs;
      const float dtSpeed = (float)dtSpeedMs / 1000.0f;

      // Speed-Messung ueber Encoder-Counts (robust)
      const int32_t cpr = _encoder->getCountsPerRevActual();

      if (!_haveLastCounts || cpr <= 0) {
        _haveLastCounts = true;
        _lastCounts = countsNow;
        _speedMeasDegPerSec = 0.0f;
      } else {
        const long dCounts = countsNow - _lastCounts;
        _lastCounts = countsNow;

        // Typ 1/2: amax<=360 → CPR→amax; amax>360 → CPR=360°, Counts bis ~2*CPR
        // (siehe EncoderAxis::getPositionDeg01/deg01ToCounts).
        const int32_t span01 = (!isAbsoluteSsiMotion_() && axisMaxDeg01() > 36000)
                                   ? 36000
                                   : axisMaxDeg01();
        const float degPerCount = isAbsoluteSsiMotion_() ? outputDegPerCount_()
                                                          : ((float)span01 / 100.0f / (float)cpr);
        const float dDeg = (float)dCounts * degPerCount;
        _speedMeasDegPerSec = dDeg / dtSpeed;
      }
    }
  } else {
    // Debug aus: vMeas nicht berechnen. Baselines trotzdem aktualisieren,
    // damit beim spaeteren Einschalten von Debug keine Spruenge entstehen.
    _speedMeasDegPerSec = 0.0f;
    _haveLastCounts = true;
    _lastCounts = countsNow;
    _lastSpeedSampleMs = nowMs;
  }

  // ------------------------------------------------------------
  // Rampenweg bestimmen (primaer Grad, optional Counts)
  // ------------------------------------------------------------
  // Hinweis: Im Profil-Modus (PWM-Rampenprofil) nutzen wir KEINE
  // Speed-Trajektorie mehr. Die Rampenlaenge ist eine reine Weggroesse (Grad),
  // ueber die wir PWM von Minimum -> Maximum -> Minimum/Fein-PWM auslaufen lassen.

  // Rampenweg bestimmen (Grad)
  // Hinweis: In den aufgeraeumten Versionen nutzen wir nur noch rampDistDeg.
  // Eine alternative Angabe in Encoder-Counts (rampDistCounts) wurde entfernt,
  // um Stellschrauben und Sonderpfade zu reduzieren.
  float rampDistDeg = (_cfg.rampDistDeg) ? (*_cfg.rampDistDeg) : 0.0f;

  if (rampDistDeg <= 0.0001f) {
    rampDistDeg = 4.0f;
  }
  if (rampDistDeg < 0.05f) rampDistDeg = 0.05f;

  // Auto-Slew aus Speed-Rampe ist hier nicht mehr sinnvoll (wir haben keine
  // Speed-Rampe mehr). Wir lassen applyPwmSlew() auf seinen Default-Fallback
  // (Default-Slew, aktuell 20%/s) zurueckfallen, oder pwmSlewPerSec explizit setzen.
  _autoPwmSlewPerSec = 0.0f;

  // ------------------------------------------------------------
  // Virtuelles Bremsziel (STOP / Richtungswechsel)
  // ------------------------------------------------------------
  if (_brakeRequest && !_brakeActive) {
    // Bewegungsrichtung bestimmen
    int8_t dir = 0;

    // PWM-Profil-Modus: Richtung bevorzugt aus zuletzt angewendeter PWM ableiten.
    // (Speed-Cmd kann hier 0 sein, weil wir kein Speed-PI mehr nutzen.)
    if (fabsf(_lastAppliedDuty) > 1.0f) {
      dir = (_lastAppliedDuty > 0.0f) ? +1 : -1;
    } else if (fabsf(_speedCmdRampDegPerSec) > 1.0f) {
      dir = (_speedCmdRampDegPerSec > 0.0f) ? +1 : -1;
    } else if (fabsf(_speedMeasDegPerSec) > 1.0f) {
      dir = (_speedMeasDegPerSec > 0.0f) ? +1 : -1;
    } else if (_moveDir != 0) {
      dir = _moveDir;
    }

    // Falls komplett unklar: aus aktuellem Ziel-Fehler ableiten
    if (dir == 0) {
      const int32_t errTmp = computeErrorDeg01(_targetDeg01, curDeg01);
      dir = (errTmp > 0) ? +1 : (errTmp < 0 ? -1 : 0);
    }

    // Bremsweg: normalerweise volle NVS-Rampe.
    // reason 5 = JOG-Handoff: proportional zur Ist-Geschwindigkeit (nicht PWM),
    // damit bei langsamer Fahrt (z.B. 60% PWM) nicht endlos ausgerollt wird.
    float brakeDistDeg = rampDistDeg;
    if (!std::isfinite(brakeDistDeg) || brakeDistDeg < 0.5f) brakeDistDeg = 0.5f;
    if (_brakeReason != 5) {
      // Bremsweg nur so lang wie fuer die aktuelle PWM noetig: gleiche Steigung wie die
      // normale Abbremsrampe (pwmMax -> 0 ueber rampDist), also Weg = rampDist * (PWM/pwmMax).
      // Mit voller rampDist haette die Bremse bei PWM < pwmMax erst ein Plateau (konstante
      // PWM) gefahren und waere deutlich weiter ueber das Ziel hinausgeschossen.
      float pwmMaxB = pwmMaxEff;
      if (!std::isfinite(pwmMaxB) || pwmMaxB < 5.0f) pwmMaxB = 100.0f;
      float kickMinB = (_cfg.pwmKickMinAbs) ? (*_cfg.pwmKickMinAbs) : 0.0f;
      if (kickMinB < 0.0f) kickMinB = -kickMinB;
      float dutyRefB = fabsf(_lastAppliedDuty);
      if (dutyRefB < kickMinB) dutyRefB = kickMinB;
      float fracB = dutyRefB / pwmMaxB;
      if (fracB > 1.0f) fracB = 1.0f;
      brakeDistDeg = rampDistDeg * fracB;
      if (brakeDistDeg < 0.25f) brakeDistDeg = 0.25f;
      if (brakeDistDeg > rampDistDeg) brakeDistDeg = rampDistDeg;
    }
    if (_brakeReason == 5) {
      float pwmMax = (_cfg.pwmMaxAbs) ? fabsf(*_cfg.pwmMaxAbs) : 100.0f;
      if (!std::isfinite(pwmMax) || pwmMax < 1.0f) pwmMax = 100.0f;
      brakeDistDeg = jogBrakeDistDeg_(fabsf(_lastAppliedDuty), pwmMax, rampDistDeg);
      if (brakeDistDeg < 0.25f) brakeDistDeg = 0.25f;
      if (brakeDistDeg > rampDistDeg) brakeDistDeg = rampDistDeg;
    }

    const int32_t brakeDistDeg01 = (int32_t)lroundf(brakeDistDeg * 100.0f);

    int32_t brakeTarget = curDeg01 + (int32_t)dir * brakeDistDeg01;

    // Achsenbereich clamp (Achsen-Wrap ist deaktiviert)
    const int32_t amin = axisMinDeg01();
    const int32_t amax = axisMaxDeg01();
    if (brakeTarget < amin) brakeTarget = amin;
    if (brakeTarget > amax) brakeTarget = amax;

    _brakeTargetDeg01 = brakeTarget;
    _targetDeg01 = brakeTarget;

    _brakeActive = true;
    _brakeRequest = false;
    _brakeDir = dir;

    _brakeStartDutyAbs = fabsf(_lastAppliedDuty);
    float kickMinBrake = (_cfg.pwmKickMinAbs) ? (*_cfg.pwmKickMinAbs) : 0.0f;
    if (kickMinBrake < 0.0f) kickMinBrake = -kickMinBrake;
    if (_brakeStartDutyAbs < kickMinBrake) _brakeStartDutyAbs = kickMinBrake;

    if (isAbsoluteSsiMotion_()) {
      armSsiRampStart_(motionCountsNow_());
    }

    // noMoveSinceMs frisch starten: SSI-Encoder aendert Position nur alle ~100ms
    // (1 Count = 0.088deg bei 4096 CPR, typische Drehzahl 0.5-2 deg/s).
    // Ohne Reset wuerde noMoveStable nach 80ms feuern, obwohl Motor noch faehrt.
    _noMoveSinceMs = nowMs;

// Brems-Hold zuruecksetzen (wird am Ende der Bremsfahrt aktiviert, um Zittern zu vermeiden)
_brakeHoldActive = false;
_brakeHoldStartMs = 0;


    // Waehrend Bremsfahrt KEIN KICK
    _kickActive = false;

    // Arrival-Erkennung zuruecksetzen (damit Brake-Uebergang sauber ist)
    _inTol = false;
    _inTolSinceMs = 0;

    // Rampe-Startpunkt lassen wir bewusst unveraendert (wir bremsen aus laufender Bewegung)
  }

  const bool brakingNow = _brakeActive;

  // ------------------------------------------------------------
  // Fehler (nach evtl. Bremsziel-Override)
  // ------------------------------------------------------------
  const int32_t errDeg01 = computeErrorDeg01(_targetDeg01, curDeg01);
  const int32_t absErrDeg01 = (errDeg01 < 0) ? -errDeg01 : errDeg01;
  const float absErrDeg = (float)absErrDeg01 / 100.0f;

const float errDeg = (float)errDeg01 / 100.0f;

  int32_t fineWinDeg01 = effectiveFineWindowDeg01_();
  // Knapp UEBER dem Feinfenster (typ. ~2deg Fenster + ~1deg Grob): die Grobrampe
  // ist zu kurz zum sauberen Abbremsen -> Sprung in Fein-Creep mit zu viel Energie
  // (massives Ueberschwingen, besonders CCW). Dann gesamte Fahrt wie reine Feinfahrt.
  // Default fineWindow 200 (2deg) + Extra => bis ~3,6deg: reine Feinfahrt (kein kurzer
  // Grob-Stoss); deckt typische „nur 3deg“-Spruenge mit NVS-Toleranz ab.
  const bool fineShortHybridMove =
      !brakingNow && fineWinDeg01 > 0 &&
      _posInitialAbsErrDeg01 > fineWinDeg01 &&
      _posInitialAbsErrDeg01 <= fineWinDeg01 + kFineShortHybridExtraDeg01;

  // Bewegungsrichtung initialisieren (fuer spaetere Richtungswechsel-Kompensation)
  const int8_t desiredDirToTarget = (errDeg01 > 0) ? +1 : (errDeg01 < 0 ? -1 : 0);
  if (_moveDir == 0 && desiredDirToTarget != 0) {
    _moveDir = desiredDirToTarget;
    _rampStartDeg01 = curDeg01;
    armSsiRampStart_(countsNow);
  }

  // ------------------------------------------------------------
  // Arrival (Position + Stillstand)
  // ------------------------------------------------------------
  int32_t arriveTolDeg01 = effectiveArriveTolDeg01_();
  const uint32_t arriveHoldMs = effectiveArriveHoldMs_();

  // Ankunftsfenster — immer asymmetrisch [target .. target+tol]:
  // Motor muss das Ziel erreichen ODER leicht ueberschiessen (errDeg01 <= 0).
  // "Zu kurz stoppen" gilt nicht als angekommen.
  //
  // SSI-Besonderheit: Ziel liegt oft zwischen zwei Encoder-Counts.
  //   - Der Motor wendet Vorwaerts-Fine-PWM bis er 1 Count ueberschiesst.
  //   - effectiveInPosTolDeg01_() = ceil(1 Count) = 9deg01 (4096 CPR) stellt sicher,
  //     dass ein 1-Count-Overshoot (max 8.79deg01) in das Toleranzfenster faellt.
  //   - Vorherige symmetrische Loesung liess Motor ZU KURZ stoppen (errDeg01=5=tol →
  //     kein Forward-PWM → bleibt 0.05deg unter Ziel).
  const int32_t inPosTolDeg01 = effectiveInPosTolDeg01_();
  const bool inPosTol = (errDeg01 <= 0 && errDeg01 >= -inPosTolDeg01);

  if (brakingNow) {
    // Waehrend der Bremsfahrt keine normale Arrival-Logik.
    // Das Umschalten auf Pending/Stop-Punkt passiert im Brems-Hold weiter unten.
    _inTol = false;
    _inTolSinceMs = 0;
  } else {
    // Normale Zielerkennung im PWM-Profil-Modus:
    // Stillstand ueber Encoder-Counts (noMoveSinceMs) ODER — wenn PWM schon ~0
    // und wir im Ankunftsband sind — ueber quietInTol-Hold.
    // Letzteres braucht HH12/SSI: Einzelschritt-Flattern am Count-Rand darf die
    // Ankunft nicht ewig verhindern (sonst bleibt _posActive und Bus-Fahrten
    // wirken tot, bis ein Service-Taster den State resetten).
    if (inPosTol) {
      if (_inTolSinceMs == 0) _inTolSinceMs = nowMs;
    } else {
      _inTolSinceMs = 0;
    }
    _inTol = inPosTol;

    const bool noMoveStable = (nowMs - _noMoveSinceMs) >= arriveHoldMs;
    const bool quietMotor = (fabsf(_lastAppliedDuty) <= 1.0f);
    const bool quietInTolStable =
        inPosTol && quietMotor && _inTolSinceMs != 0 &&
        (nowMs - _inTolSinceMs) >= arriveHoldMs;

    if ((inPosTol && noMoveStable) || quietInTolStable) {
      // Ziel erreicht und stabiler Stillstand.
      // Wenn waehrend der Fahrt schon ein neues Ziel vorgemerkt wurde (pending),
      // starten wir danach automatisch die naechste Positionsfahrt.
      if (_pendingHasTarget) {
        const int32_t nextTgt = _pendingTargetDeg01;
        const bool nextSoft = _pendingSoftStart;

        // pending vor Reset loeschen (Reset wuerde es ohnehin loeschen)
        _pendingHasTarget = false;
        _pendingTargetDeg01 = 0;
        _pendingSoftStart = false;

        resetControllerState(nowMs);
        _lastAppliedDuty = 0.0f;

        // Naechstes Ziel wie aus Stillstand starten. Soft-Start kann bei Bedarf aktiviert werden.
        // (Hier: Standard = normal, aber wir behalten den Schalter fuer spaetere Feintuning.)
        (void)nextSoft; // aktuell ungenutzt (Startlogik entscheidet selbst)
        commandSetPosDeg01(nextTgt, nowMs);
        return 0.0f;
      }

      resetControllerState(nowMs);
      _lastAppliedDuty = 0.0f;
      return 0.0f;
    }
  }

  // ------------------------------------------------------------
  // Grobphase: Wenn wir "kleben" (Haftreibung / Last) -> KICK erneut aktivieren
  // ------------------------------------------------------------
  // Problem: Nach STOP oder Richtungswechsel kann der Motor in der
  // neuen Richtung manchmal nicht mehr anlaufen, weil er nur knapp am Mindest-
  // PWM arbeitet. Dann sieht man im Log z.B.:
  //   v=0.00, m=COARSE, duty~19..20, err>0
  // und es passiert bis zum Timeout nichts.
  //
  // Ursache: KICK kann zu frueh beendet werden (z.B. durch 1-2 Count Flattern),
  // danach liefert das Dreieckprofil nur noch Mindest-PWM.
  //
  // Loesung: Wenn wir in der Grobphase sind und fuer eine gewisse Zeit KEINE
  // eindeutige Encoder-Bewegung sehen, reaktivieren wir KICK automatisch.
  // Dadurch wird PWM wieder schnell angehoben, bis echte Counts kommen.
  //
  // SSI (4096 CPR): Position springt in ~0,09deg-Schritten, langsames Rampen
  // kann <1 Count / 250ms sein -> Re-KICK wuerde staendig _rampStartDeg01
  // zuruecksetzen und PWM pulsiert (Hoch/Runter waehrend der ganzen Fahrt).
  if (!brakingNow && !_kickActive && !isAbsoluteSsiMotion_()) {
    const uint32_t coarseNoMoveKickMs = 250; // nach 250ms ohne Bewegung -> KICK
    const float minErrDeg = 0.30f;           // nur wenn wirklich eine Strecke zu fahren ist

    const uint32_t stuckMs = (nowMs >= _noMoveSinceMs) ? (nowMs - _noMoveSinceMs) : 0;

    // Feinfenster / kurzer Hybrid ausnehmen: dort gibt es eine eigene Boost-Logik.
    const bool inFineOrHybrid =
        (fineWinDeg01 <= 0)
            ? false
            : (absErrDeg01 <= fineWinDeg01 ||
               (fineShortHybridMove && absErrDeg01 > 0));
    const bool notInFine = (fineWinDeg01 <= 0) ? true : !inFineOrHybrid;

    float kickMinAbsCfg = (_cfg.pwmKickMinAbs) ? (*_cfg.pwmKickMinAbs) : 0.0f;
    if (kickMinAbsCfg < 0.0f) kickMinAbsCfg = -kickMinAbsCfg;

    const float dutyAbs = fabsf(_lastAppliedDuty);

    if (notInFine && kickMinAbsCfg > 0.01f && desiredDirToTarget != 0 && absErrDeg > minErrDeg &&
        stuckMs > coarseNoMoveKickMs && dutyAbs >= (kickMinAbsCfg - 0.5f)) {
      _kickActive = true;
      // Auto-Re-KICK ist immer "hart" (sonst koennte er wieder kleben bleiben).
      _kickSoftMode = false;
      _kickStartMs = nowMs;
      _kickStartCounts = countsNow;
      _kickDir = desiredDirToTarget;

      // Counts/Jitter vor dem echten "Ziehen" ignorieren.
      _kickDriveStarted = false;
      _kickDriveStartMs = 0;
      _kickDriveStartCounts = 0;
    }
  }

  // ------------------------------------------------------------
  // KICK-Phase / Losbrechhilfe (nur wenn aktiv)
  // ------------------------------------------------------------
  if (_kickActive) {
    // Wenn kein Fehler mehr da ist, brauchen wir auch keinen KICK
    if (absErrDeg01 == 0) {
      _kickActive = false;
      _kickSoftMode = false;
    } else {
      const long cNow = motionCountsNow_();
      // Sehr kleine Count-Aenderungen koennen bei manchen Encodern auch
      // ohne echte Bewegung auftreten (Rauschen/Flattern). Beim Umschalten
      // nach STOP/Richtungswechsel kann es ausserdem einen kleinen Nachlauf geben.
      //
      // Darum: KICK erst dann "beenden", wenn wir NACH dem echten Anfahrimpuls
      // (KICK-Drive-Phase gestartet) eine eindeutige Bewegung in KICK-Richtung sehen.
      const long detectCounts = kickDetectCounts_();
      const uint32_t minDriveMsForDetect = 40;

      bool endKickNow = false;
      if (_kickDriveStarted) {
        const uint32_t driveMs = (nowMs >= _kickDriveStartMs) ? (nowMs - _kickDriveStartMs) : 0;
        if (driveMs >= minDriveMsForDetect) {
          long dCdir = cNow - _kickDriveStartCounts;
          if (_kickDir < 0) dCdir = -dCdir;
          if (dCdir >= detectCounts) {
            endKickNow = true;
          }
        }
      }

      if (endKickNow) {
        // Bewegung erkannt -> Rampe startet ab JETZT
        _kickActive = false;
        _kickSoftMode = false;
        _kickDriveStarted = false;
        _kickDriveStartMs = 0;
        _kickDriveStartCounts = 0;

        // SSI: Weg-Zaehler fuer Hochrampe ab KICK-Ende neu, Anker = aktuelles PWM (~kickMin).
        // KICK liefert nur Losbrechung; Hochfahren ueber rampDistDeg im Dreieckprofil.
        if (isAbsoluteSsiMotion_()) {
          armSsiRampStart_(cNow);
          const float anchor = fabsf(_lastAppliedDuty);
          float kickMin = (_cfg.pwmKickMinAbs) ? (*_cfg.pwmKickMinAbs) : 0.0f;
          if (kickMin < 0.0f) kickMin = -kickMin;
          if (anchor >= kickMin) {
            _pwmRampUpAnchorAbs = anchor;
          } else if (kickMin > 0.01f) {
            _pwmRampUpAnchorAbs = kickMin;
          }
        } else {
          _rampStartDeg01 = curDeg01;
          armSsiRampStart_(cNow);
          // Hochrampe startet exakt bei der Kick-PWM (kickMin) -> bis pwmMax.
          float kickMinNs = (_cfg.pwmKickMinAbs) ? (*_cfg.pwmKickMinAbs) : 0.0f;
          if (kickMinNs < 0.0f) kickMinNs = -kickMinNs;
          const float anchorNs = fabsf(_lastAppliedDuty);
          if (kickMinNs > 0.01f) {
            _pwmRampUpAnchorAbs = (anchorNs >= kickMinNs) ? anchorNs : kickMinNs;
          }
        }

        // Speed-Messung und Regler neu initialisieren
        _haveLastCounts = false;
        _speedMeasDegPerSec = 0.0f;
        _lastSpeedSampleMs = nowMs;
        _speedCmdRampDegPerSec = 0.0f;
        _speedCmdDegPerSec = 0.0f;

        _iTermPwm = 0.0f;
        _pTermPwm = 0.0f;
      } else {
        // Noch keine Bewegung -> PWM erhoehen
        float kickMin = (_cfg.pwmKickMinAbs) ? (*_cfg.pwmKickMinAbs) : 0.0f;
        if (kickMin < 0.0f) kickMin = -kickMin;

        int8_t dir = _kickDir;
        if (dir == 0) {
          dir = (errDeg01 > 0) ? +1 : (errDeg01 < 0 ? -1 : 0);
          _kickDir = dir;
        }

        if (dir != 0 && kickMin > 0.01f) {
          const float pwmMax = pwmMaxEff;
          kickMin = clampFloat(kickMin, 0.0f, pwmMax);

          // ------------------------------------------------------------
          // KICK-Target bestimmen
          // ------------------------------------------------------------
          // Der KICK ist NUR noch die Mindest-PWM (g_minPwm = sicher bewegen),
          // KEIN Hochziehen bis pwmMax mehr. Sobald Bewegung erkannt ist, faehrt
          // das Dreieckprofil von kickMin ueber rampDist bis zur eingestellten PWM hoch
          // (gilt fuer alle Encoder-Typen, Start aus Stillstand, Re-Kick, Gegenrichtung,
          // neues Ziel waehrend Bremsrampe).
          //
          // Nur als Sicherung gegen Festsitzen: bleibt der Rotor nach kKickHoldMs
          // trotz kickMin stehen, steigt das Target langsam (kKickEscalatePerSec).
          constexpr uint32_t kKickHoldMs = 600;
          constexpr float kKickEscalatePerSec = 15.0f;
          float kickTargetAbs = kickMin;
          if (!_kickSoftMode) {
            const uint32_t heldMs = (nowMs >= _kickStartMs) ? (nowMs - _kickStartMs) : 0;
            if (heldMs > kKickHoldMs) {
              kickTargetAbs = kickMin + kKickEscalatePerSec * ((float)(heldMs - kKickHoldMs) / 1000.0f);
              kickTargetAbs = clampFloat(kickTargetAbs, kickMin, pwmMax);
            }
          }

          const float kickTarget = (float)dir * kickTargetAbs;

          // ------------------------------------------------------------
          // Slew / Ausgabe
          // ------------------------------------------------------------
          // Der KICK ist der Schritt auf Min-PWM (Rotor steht, kein Weg als Referenz; unter
          // Min-PWM bewegt sich der Motor ohnehin nicht): direkt auf kickMin, ohne Zeitrampe.
          const float dutyOut = kickTarget;
          _lastAppliedDuty = dutyOut;

          // Erst wenn wir wirklich mindestens kickMin "gezogen" haben, starten wir die
          // Bewegungsdetektion. Damit ignorieren wir Count-Jitter/Nachlauf vor dem Impuls.
          if (!_kickDriveStarted && fabsf(dutyOut) >= (kickMin - 0.5f)) {
            _kickDriveStarted = true;
            _kickDriveStartMs = nowMs;
            _kickDriveStartCounts = cNow;
          }

          return dutyOut;
        }
      }
    }
  }

  
// ------------------------------------------------------------
// PWM-Profil: Ramp-Up -> Cruise -> Ramp-Down
// ------------------------------------------------------------
// Grobfahrt wird jetzt NICHT mehr ueber Speed-PI gefahren, sondern ueber ein
// einfaches PWM-Profil, positionsgefuehrt ueber Encoder.
//
// Stellschrauben (minimal):
// - pwmMaxAbs        (max PWM)
// - rampDistDeg      (Rampenlaenge in Grad)
// - pwmKickMinAbs    (Mindest-PWM zum sicheren Anlaufen / Haftreibung)
//
// Uebergang zur Feinphase:
// - Die Abbremsrampe laeuft auf finePwmAbs aus (wenn fineWindow aktiv ist).
// - In der Feinphase: konstantes Min-PWM Richtung Ziel, Korrektur bei Ueberfahren, kein Zwischen-Bremse.

// Restweg wie bisher: normal |Fehler|, bei Bremsfahrt nur in Bremsrichtung
float remainingDeg = absErrDeg;
if (brakingNow && _brakeDir != 0) {
  float rem = errDeg * (float)_brakeDir;
  if (rem < 0.0f) rem = 0.0f;
  remainingDeg = rem;
}

// SSI: monotoner Count-Filter — verhindert PWM-Pulsieren durch quantisierte Sprünge.
const int8_t profileMoveDir =
    (_moveDir != 0) ? _moveDir
                    : ((errDeg01 > 0) ? +1 : (errDeg01 < 0 ? -1 : 0));
if (_ssiFilterActive && !brakingNow) {
  updateSsiFilteredCounts_(countsNow, profileMoveDir);
}

// Weg seit Rampenstart (fuer Ramp-Up)
float distFromStartDeg = 0.0f;
if (_ssiFilterActive && !brakingNow) {
  const int32_t cpr = _encoder->getCountsPerRevActual();
  if (cpr > 0 && profileMoveDir != 0) {
    long distCounts = _ssiFilterCounts - _ssiRampStartCounts;
    if (distCounts < 0) distCounts = -distCounts;
    distFromStartDeg = (float)distCounts * outputDegPerCount_();
  }
} else {
  const int32_t dStartDeg01 = computeDeltaDeg01(curDeg01, _rampStartDeg01);
  distFromStartDeg = (float)((dStartDeg01 < 0) ? -dStartDeg01 : dStartDeg01) / 100.0f;
}
if (distFromStartDeg < 0.0f) distFromStartDeg = 0.0f;

// Feinfenster (fineWinDeg01 weiter oben in update() gesetzt)
float fineWinDeg = 0.0f;
if (fineWinDeg01 > 0) fineWinDeg = (float)fineWinDeg01 / 100.0f;

// Feinphase aktiv? (nur in normaler Fahrt)
bool fineActive = false;
if (!brakingNow && !_retargetDecelActive) {
  if (fineWinDeg01 > 0 && absErrDeg01 <= fineWinDeg01) {
    fineActive = true;
  } else if (fineShortHybridMove && absErrDeg01 > 0) {
    fineActive = true;
  }
}

// Ziel-/Toleranzfenster getroffen?
// Das Fenster ist jetzt bewusst EINSEITIG.
// Beispiel bei Soll 300,10 und Toleranz 0,02deg:
// - 300,09  => NICHT angekommen
// - 300,10  => angekommen
// - 300,12  => angekommen
// - 300,13  => NICHT mehr im Fenster
// Damit stoppen wir in der Feinphase nur dann hart mit LOW/LOW, wenn der Istwert
// das Soll erreicht oder leicht positiv ueberschritten hat. Unterhalb des Solls
// wird niemals "angekommen" gemeldet.

// PWM Limits
const float pwmMax = pwmMaxEff;

// Mindest-PWM (Losbrechhilfe) als untere Schranke der Grob-Rampe
float kickMinAbs = (_cfg.pwmKickMinAbs) ? (*_cfg.pwmKickMinAbs) : 0.0f;
if (kickMinAbs < 0.0f) kickMinAbs = -kickMinAbs;
if (kickMinAbs > pwmMax) kickMinAbs = pwmMax;

// Fein-PWM, das die Grob-Rampe am Ende erreichen soll (damit kein Sprung entsteht)
float finePwmAbsForRamp = (_cfg.finePwmAbs) ? (*_cfg.finePwmAbs) : 12.0f;
if (finePwmAbsForRamp < 0.0f) finePwmAbsForRamp = -finePwmAbsForRamp;
if (finePwmAbsForRamp > pwmMax) finePwmAbsForRamp = pwmMax;
if (kickMinAbs > finePwmAbsForRamp) finePwmAbsForRamp = kickMinAbs;

// Ziel-PWM am Ende der Grob-Rampe:
// - wenn Feinfenster aktiv: genau finePwmAbs
// - sonst: 0 (direkt auslaufen/stoppen)
float endAbs = 0.0f;
if (!brakingNow && fineWinDeg01 > 0) {
  endAbs = finePwmAbsForRamp;
}

// Restweg der Grobphase (ohne Feinfenster), damit Ramp-Down exakt auf endAbs auslaeuft
float remainingCoarseDeg = remainingDeg;
if (!brakingNow && fineWinDeg > 0.0f) {
  remainingCoarseDeg = remainingDeg - fineWinDeg;
  if (remainingCoarseDeg < 0.0f) remainingCoarseDeg = 0.0f;
}
if (_ssiFilterActive && !brakingNow && profileMoveDir != 0) {
  int32_t tgtCounts = 0;
  if (_encoder->deg01ToCountsExtended(_targetDeg01, tgtCounts)) {
    const int32_t cpr = _encoder->getCountsPerRevActual();
    if (cpr > 0) {
      long remCounts =
          (profileMoveDir > 0) ? ((long)tgtCounts - _ssiFilterCounts)
                               : (_ssiFilterCounts - (long)tgtCounts);
      if (remCounts < 0) remCounts = 0;
      remainingDeg = (float)remCounts * outputDegPerCount_();
      remainingCoarseDeg = remainingDeg;
      if (fineWinDeg > 0.0f) {
        remainingCoarseDeg = remainingDeg - fineWinDeg;
        if (remainingCoarseDeg < 0.0f) remainingCoarseDeg = 0.0f;
      }
    }
  }
}

// ------------------------------------------------------------
// Brems-Hold am Ende der Bremsfahrt (STOP / Richtungswechsel)
// ------------------------------------------------------------
// Wenn wir in der Bremsfahrt am Ende sind, ziehen wir PWM per Slew auf 0 und
// warten kurz auf Stillstand, bevor wir auf Pending-Ziel/Stop-Punkt umschalten.
if (brakingNow) {
  // SSI-Encoder aendert Position nur alle ~100ms bei langsamer Drehzahl (0.088deg/Count, 4096 CPR).
  // 80ms wuerde noMoveStable feuern waehrend der Motor noch faehrt → brakeHold zu frueh.
  // Faustregel: mindestens 3x die maximale Count-Luecke (bei Minimalgeschwindigkeit).
  const uint32_t brakeHoldMs = isAbsoluteSsiMotion_() ? 500u : 80u;
  const bool noMoveStable = (nowMs - _noMoveSinceMs) >= brakeHoldMs;

  const bool remGone = (remainingDeg <= 0.0001f);
  const bool dutySmall = (fabsf(_lastAppliedDuty) <= 3.0f);

  // WICHTIGER Fix fuer Richtungswechsel/STOP
  // -------------------------------------------------
  // Problem:
  // - Bei STOP oder Richtungswechsel setzen wir ein "virtuelles Bremsziel" (brakeTarget)
  //   und lassen das PWM-Profil auf 0 auslaufen.
  // - In der Praxis kann der Rotor aber schon VOR Erreichen des Bremsziels stehen bleiben
  //   (Haftreibung, Getriebe-Vorspannung, Lastwechsel).
  // - Dann bleibt remainingDeg > 0, das Profil fordert weiter Mindest-PWM (~g_minPwm) an,
  //   aber der Rotor bewegt sich nicht -> Safety erkennt STALL_NO_ENCODER_MOVE (ERR16).
  //
  // Loesung:
  // - Sobald wir in der Bremsfahrt eine stabile Stillstandsphase erkennen (noMoveStable),
  //   schalten wir IN DEN BREMS-HOLD, auch wenn die PWM noch nicht klein ist.
  // - Im Brems-Hold ziehen wir PWM per Slew schnell auf 0 und warten kurz ab.
  // - Danach schalten wir auf Pending-Ziel (Gegenrichtung) bzw. Stop-Punkt um.
  //
  // Ergebnis: Kein "Haengen" am Mindest-PWM im Bremsziel, kein ERR16 beim Umkehren/STOP.

  if (!_brakeHoldActive) {
    // Brems-Hold starten, wenn:
    // - wir das Bremsziel (praktisch) erreicht haben UND PWM schon klein ist
    //   ODER
    // - wir klar stehen (noMoveStable), auch wenn PWM noch nicht klein ist (Fix oben)
    if ((remGone && dutySmall) || noMoveStable) {
      _brakeHoldActive = true;
      _brakeHoldStartMs = nowMs;

      // Reglerzustaende beruhigen
      _iTermPwm = 0.0f;
      _pTermPwm = 0.0f;
      _speedCmdDegPerSec = 0.0f;
      _speedCmdRampDegPerSec = 0.0f;
    }
  }

  if (_brakeHoldActive) {
    // In Hold: kein "Bremsziel treffen" -> sonst pendelt er
    _targetDeg01 = curDeg01;

    float dutyOut = applyPwmSlew(0.0f, _lastAppliedDuty, dtMs);
    _lastAppliedDuty = dutyOut;

    const bool heldLongEnough = (nowMs - _brakeHoldStartMs) >= brakeHoldMs;

    if (noMoveStable && heldLongEnough) {
      _brakeActive = false;
      _brakeReason = 0;
      _brakeHoldActive = false;
      _brakeStartDutyAbs = 0.0f;

      // Arrival-Flags fuer die naechste Fahrt zuruecksetzen
      _inTol = false;
      _inTolSinceMs = 0;

      if (_pendingHasTarget) {
        // _pendingTargetDeg01 ist immer Abtriebswinkel (OUT)
        const int32_t nextOutDeg01 = _pendingTargetDeg01;
        _pendingHasTarget = false;

        // Richtung in OUT-Koordinate bestimmen
        const int32_t curOutDeg01 = encoderDeg01ToOutputDeg01_(curDeg01);
        const int32_t errOut = computeErrorDeg01(nextOutDeg01, curOutDeg01);
        const int8_t nextDirOut = (errOut > 0) ? +1 : (errOut < 0 ? -1 : 0);

        // OUT-Ziel -> Encoder-Ziel abbilden (Backlash)
        armOutMapSlackIfReversing_(curDeg01, nextDirOut);
        int32_t nextTgt = outputDeg01ToEncoderTargetDeg01_(nextOutDeg01, nextDirOut);
        _lastBacklashAppliedDeg01 = nextTgt - nextOutDeg01;

        // clamp (Achsen-Wrap ist deaktiviert)
        const int32_t amin = axisMinDeg01();
        const int32_t amax = axisMaxDeg01();
        if (nextTgt < amin) nextTgt = amin;
        if (nextTgt > amax) nextTgt = amax;

        // Richtung fuer den Regler aus Encoder-Fehler bestimmen
        const int32_t errEnc = computeErrorDeg01(nextTgt, curDeg01);
        const int8_t nextDir = (errEnc > 0) ? +1 : (errEnc < 0 ? -1 : 0);

        _targetDeg01 = nextTgt;
        _moveDir = nextDir;
        _rampStartDeg01 = curDeg01;
        armSsiRampStart_(motionCountsNow_());
        {
          const int32_t e0 = computeErrorDeg01(_targetDeg01, curDeg01);
          _posInitialAbsErrDeg01 = (e0 < 0) ? -e0 : e0;
        }

        // Start wie aus Stillstand.
        // Wenn das Ziel WAERHREND der Bremsrampe kam: Soft-KICK, damit kein Ruck entsteht.
        _kickSoftMode = _pendingSoftStart;
        _pendingSoftStart = false;
        startKickIfNeeded(nowMs, curDeg01);
      } else if (_stopPointActive) {
        _targetDeg01 = _stopPointDeg01;
        {
          const int32_t e0 = computeErrorDeg01(_targetDeg01, curDeg01);
          _posInitialAbsErrDeg01 = (e0 < 0) ? -e0 : e0;
        }

        const int32_t errNext = computeErrorDeg01(_targetDeg01, curDeg01);
        _moveDir = (errNext > 0) ? +1 : (errNext < 0 ? -1 : 0);
        _rampStartDeg01 = curDeg01;
        armSsiRampStart_(motionCountsNow_());

        // STOP-Punkt: normaler Neustart (Soft nur bei Pending-Ziel).
        _kickSoftMode = false;
        _pendingSoftStart = false;
        startKickIfNeeded(nowMs, curDeg01);
      }
    }

    // Waehrend Hold keine Feinphase / keine weitere Logik
    return dutyOut;
  }
}

// ------------------------------------------------------------
// PWM-Rampenprofil berechnen (Grobfahrt)
// ------------------------------------------------------------
float pwmMinAbs = kickMinAbs;
if (pwmMinAbs < 0.0f) pwmMinAbs = 0.0f;
if (pwmMinAbs > pwmMax) pwmMinAbs = pwmMax;

// Rampensteigung (% PWM pro Grad Fahrweg) fuer den wegbasierten Begrenzer.
// Haengt nur von pwmMax, Min-PWM und Rampenlaenge ab (aendert sich also mit SETPWM/minPwm mit).
float profileSlopePerDeg = (pwmMax - pwmMinAbs) / ((rampDistDeg > 0.05f) ? rampDistDeg : 0.05f);
if (profileSlopePerDeg < 1.0f) profileSlopePerDeg = 1.0f;

// Ramp-Up (Start -> pwmMax)
// WICHTIG: Bei sehr kurzen Fahrten kann es passieren, dass die Start-Rampe
// am Rand des Feinfensters (remainingDeg ~= fineWin) noch NICHT bis zur Fein-PWM
// (endAbs) "hochgezogen" hat. Dann waere das Minimum aus Up/Down < endAbs und beim
// Umschalten auf Feinphase gaebe es einen PWM-Sprung (Ruck).
//
// Loesung: Wir berechnen eine effektive Rampenlaenge fuer Ramp-Up, so dass am Rand des
// Feinfensters mindestens endAbs erreicht wird - ohne zusaetzliche Stellschraube.
//
// totalDistDeg = distFromStart + remaining (gilt im Normalfall, solange wir nicht wrap/brake spielen)
float rampUpDistDegEff = rampDistDeg;
if (!brakingNow && fineWinDeg01 > 0 && endAbs > 0.01f) {
  const float totalDistDeg = distFromStartDeg + remainingDeg;
  float coarseDistDeg = totalDistDeg - fineWinDeg;
  if (coarseDistDeg < 0.0f) coarseDistDeg = 0.0f;

  const float denom = (pwmMax - pwmMinAbs);
  if (denom > 0.001f) {
    // Wie viel Ramp-Up-Anteil brauchen wir, um endAbs zu erreichen?
    float needAlpha = (endAbs - pwmMinAbs) / denom;
    if (needAlpha < 0.0f) needAlpha = 0.0f;
    if (needAlpha > 1.0f) needAlpha = 1.0f;

    // Wenn die verfuegbare Grobstrecke zu kurz ist, verkuerzen wir effektiv die Rampenlaenge.
    // Damit steigt upAlpha schneller und erreicht endAbs rechtzeitig.
    if (needAlpha > 0.0001f) {
      const float distNeededToReachEndAbs = rampDistDeg * needAlpha;
      if (coarseDistDeg < distNeededToReachEndAbs) {
        rampUpDistDegEff = coarseDistDeg / needAlpha;
        if (rampUpDistDegEff < 0.05f) rampUpDistDegEff = 0.05f;
        if (rampUpDistDegEff > rampDistDeg) rampUpDistDegEff = rampDistDeg;
      }
    }
  }
}

float upAlpha = 1.0f;
if (rampUpDistDegEff > 0.001f) {
  upAlpha = distFromStartDeg / rampUpDistDegEff;
}
if (upAlpha < 0.0f) upAlpha = 0.0f;
if (upAlpha > 1.0f) upAlpha = 1.0f;

float pwmUpAbs = pwmMinAbs + (pwmMax - pwmMinAbs) * upAlpha;
if (_pwmRampUpAnchorAbs >= 0.0f) {
  const float anchor = clampFloat(_pwmRampUpAnchorAbs, pwmMinAbs, pwmMax);
  pwmUpAbs = anchor + (pwmMax - anchor) * upAlpha;
  if (upAlpha >= 0.999f) {
    _pwmRampUpAnchorAbs = -1.0f;
  }
}

// Ramp-Down (pwmMax -> endAbs)
float downAlpha = 1.0f;
if (rampDistDeg > 0.001f) {
  downAlpha = remainingCoarseDeg / rampDistDeg;
}
if (downAlpha < 0.0f) downAlpha = 0.0f;
if (downAlpha > 1.0f) downAlpha = 1.0f;

float pwmDownAbs = endAbs + (pwmMax - endAbs) * downAlpha;

// Merker fuer Abbremsphase (Ramp-Down limitiert das Dreieckprofil)
// WICHTIG:
// Ein blosses "pwmDownAbs <= pwmUpAbs" ist zu grob, weil bei Vollfahrt / Plateau
// haeufig beide Kurven auf demselben Wert liegen. Dann waeren wir formal schon in
// der Abbremsphase, obwohl real noch gar nicht abgebremst wird.
// Folge waere bei einem neuen Ziel in gleicher Richtung, aber weiter weg:
// - _decelPhaseActive kann TRUE sein
// - Zielverlaengerung: _rampStartDeg01 neu + optional _pwmRampUpAnchorAbs = |Duty| (Hochrampe bis pwmMax)
//
// Gewuenscht ist _decelPhaseActive nur dann, wenn die Ramp-Down-Kurve die Fahrt
// tatsaechlich bereits begrenzt, also wir real im Auslaufbereich sind.
// Darum verlangen wir zusaetzlich:
// - wir sind NICHT am Cruise-Plateau
// - die Rest-Grobfahrstrecke liegt innerhalb der Rampenlaenge
// - Ramp-Down ist mit etwas Reserve kleiner als Ramp-Up
const bool downCurveIsLimiting = (pwmDownAbs < (pwmUpAbs - 0.05f));
const bool insideDecelDistance = (remainingCoarseDeg <= (rampDistDeg + 0.001f));
const bool notCruisingAtTop = (pwmDownAbs < (pwmMax - 0.05f));
_decelPhaseActive = (!brakingNow && downCurveIsLimiting && insideDecelDistance && notCruisingAtTop);


// Dreieckprofil:
// - Bremsfahrt: NUR Ramp-Down (pwmMax->0 ueber rampDist). pwmUp wird ignoriert,
//   damit eine laufende Hochrampe die Bremse nicht auf Suchgeschwindigkeit zieht.
//   NEVER-INCREASE stellt sicher, dass wir nie ueber aktuelle Duty steigen
//   (Motor war ggf. noch in der Hochrampe und deshalb unter pwmMax).
// - Normalfahrt: Minimum aus Up und Down (Dreiecksform).
float desiredAbs = pwmUpAbs;
if (brakingNow) {
  desiredAbs = pwmDownAbs;
} else if (pwmDownAbs < desiredAbs) {
  desiredAbs = pwmDownAbs;
}

// Naeheres Ziel: PWM nicht unter Ausroll-Rampe fallen lassen (Hoch-/Abbremsphase).
if (_retargetDecelActive && !brakingNow && _retargetDecelDistDeg > 0.001f) {
  float traveledDeg = 0.0f;
  if (_retargetDecelMoveDir != 0) {
    if (_ssiFilterActive && _encoder) {
      const int32_t cpr = _encoder->getCountsPerRevActual();
      if (cpr > 0) {
        long dc = _ssiFilterCounts - _ssiRampStartCounts;
        if (dc < 0) dc = -dc;
        traveledDeg = (float)dc * outputDegPerCount_();
      }
    } else {
      const int32_t d01 = computeDeltaDeg01(curDeg01, _retargetDecelStartDeg01);
      if (_retargetDecelMoveDir > 0) {
        traveledDeg = (d01 > 0) ? ((float)d01 / 100.0f) : 0.0f;
      } else {
        traveledDeg = (d01 < 0) ? ((float)(-d01) / 100.0f) : 0.0f;
      }
    }
  }
  float prog = traveledDeg / _retargetDecelDistDeg;
  if (prog < 0.0f) prog = 0.0f;
  if (prog > 1.0f) prog = 1.0f;
  float floorAbs = _retargetDecelStartDuty * (1.0f - prog) + endAbs * prog;
  if (desiredAbs < floorAbs) desiredAbs = floorAbs;
  if (prog >= 0.995f) {
    clearRetargetDecelRamp_();
  }
}

// Bei Bremsfahrt NIEMALS erhoehen (nur auslaufen)
if (brakingNow) {
  const float curAbs = fabsf(_lastAppliedDuty);
  if (curAbs < desiredAbs) desiredAbs = curAbs;
}

// Richtung:
int8_t dir = (errDeg01 > 0) ? +1 : (errDeg01 < 0 ? -1 : 0);
if (brakingNow && _brakeDir != 0) {
  dir = _brakeDir;
}

float uCmd = (dir == 0) ? 0.0f : ((float)dir * desiredAbs);

// Speed-PI ist im PWM-Profil-Modus deaktiviert
_iTermPwm = 0.0f;
_pTermPwm = 0.0f;
_speedCmdDegPerSec = 0.0f;
_speedCmdRampDegPerSec = 0.0f;

  // ------------------------------------------------------------
  // Feinphase (Creep): volles finePwmAbs (>= kickMin / Min-PWM) bis Ankunftsband,
  // dann PWM 0 ohne Slew-Rampe — nie unter Min-PWM kriechen (Reibung).
  // ------------------------------------------------------------
  if (!brakingNow && fineActive) {
    const float pwmMaxFine = pwmMaxEff;

    float finePwmAbs = (_cfg.finePwmAbs) ? (*_cfg.finePwmAbs) : 12.0f;
    if (finePwmAbs < 0.0f) finePwmAbs = -finePwmAbs;
    if (finePwmAbs > pwmMaxFine) finePwmAbs = pwmMaxFine;

    // finePwmAbs mindestens Losbrechhilfe (typisch g_minPwm)
    float kickMinAbs = (_cfg.pwmKickMinAbs) ? (*_cfg.pwmKickMinAbs) : 0.0f;
    if (kickMinAbs < 0.0f) kickMinAbs = -kickMinAbs;
    if (kickMinAbs > finePwmAbs) finePwmAbs = kickMinAbs;
    if (finePwmAbs > pwmMaxFine) finePwmAbs = pwmMaxFine;

    _motorBrakeRequested = false;

    // Fine-PWM — immer asymmetrisch (gleich fuer PCNT und SSI):
    //   Vorwaerts: solange errDeg01 > 0 (Motor ist noch UNTER dem Ziel).
    //   Rueckwaerts: nur wenn Motor das Ziel um mehr als inPosTolDeg01 ueberschossen hat.
    //     → SSI: Rueckwaerts erst ab >1 Count Overshoot (errDeg01 < -9).
    //       Verhindert Oszillation: normaler 1-Count-Overshoot (-8deg01) loest keinen
    //       Ruecklauf aus; Motor haelt dort (inPosTol=true) und wartet auf noMoveStable.
    //     → PCNT: wie bisher (< -arriveTolDeg01).
    // Frueherer symmetrischer Deadband (+/-tol fuer SSI) wurde revertiert, weil er den
    // Motor bei errDeg01=tol stoppte (5deg01 Kurzschluss), statt den naechsten Count
    // anzufahren.
    const int32_t fineBackTol = effectiveInPosTolDeg01_();
    float uCmdFine = 0.0f;
    if (errDeg01 > 0) {
      uCmdFine = finePwmAbs;
    } else if (errDeg01 < -fineBackTol) {
      uCmdFine = -finePwmAbs;
    }

    float dutyOutFine;
    if (uCmdFine == 0.0f) {
      dutyOutFine = 0.0f;
    } else {
      dutyOutFine = uCmdFine;
    }

    // Kommt die PWM noch deutlich ueber Fein-PWM an (z.B. Grobrampe konnte nicht schnell
    // genug abbauen, oder Ziel wurde knapp vor dem Rotor gesetzt), darf der Anteil UEBER
    // Fein-PWM nicht schlagartig wegfallen: wegbasiert (Rampensteigung x Faktor, keine Zeit)
    // auf Fein-PWM abbauen. Unterhalb/gleich Fein-PWM bleibt das Verhalten unveraendert
    // (Creep, harter Stopp).
    {
      const float lastAbs = fabsf(_lastAppliedDuty);
      if (lastAbs > finePwmAbs + 1.0f) {
        const float lastSign = (_lastAppliedDuty > 0.0f) ? 1.0f : -1.0f;
        const float stepFine = kProfileDownFactor * profileSlopePerDeg * travelDeg;
        float magFine = lastAbs - stepFine;
        if (magFine < finePwmAbs) magFine = finePwmAbs;
        dutyOutFine = lastSign * magFine;
      }
    }
    _lastAppliedDuty = dutyOutFine;

    _iTermPwm = 0.0f;
    _pTermPwm = 0.0f;
    _speedCmdDegPerSec = 0.0f;
    _speedCmdRampDegPerSec = 0.0f;

    return dutyOutFine;
  }

  // Ausgabe:
  // - Bremsfahrt: wie bisher (schnelle Brems-Slew, Profil ist ohnehin wegbasiert).
  // - Normale Grobfahrt: das Profil ist positionsgefuehrt (pwmUp/pwmDown ueber Weg). Die
  //   alte Zeit-Slew (20 %/s) hat die Rampe unabhaengig von PWM-Werten/Drehzahl verzerrt
  //   (Abbremsen hinkte hinterher -> Feinphase kappte hart). Stattdessen begrenzt der
  //   wegbasierte Begrenzer nur Sprunghaftes (neues Ziel, Richtungswechsel) relativ zur
  //   Rampensteigung - ohne Zeitkonstante.
  float dutyOut;
  if (brakingNow) {
    dutyOut = applyPwmSlew(uCmd, _lastAppliedDuty, dtMs);
  } else {
    dutyOut = applyProfileLimit_(uCmd, travelDeg, profileSlopePerDeg, pwmMinAbs);
  }
  _lastAppliedDuty = dutyOut;

  return dutyOut;

}
// ============================================================================
// Debug Snapshot
// ============================================================================
MotionDebugSnapshot MotionController::getDebugSnapshot(int32_t curDeg01) const {
  MotionDebugSnapshot s;

  s.posActive = _posActive;
  s.curDeg01 = curDeg01;
  s.tgtDeg01 = _targetDeg01;
  s.errDeg01 = computeErrorDeg01(_targetDeg01, curDeg01);
  s.speedMeasDegPerSec = _speedMeasDegPerSec;
  s.speedCmdDegPerSec = _speedCmdRampDegPerSec;

  s.pTermPwm = _pTermPwm;
  s.iTermPwm = _iTermPwm;

  // Backlash/Umkehrspiel-Diagnose
  s.moveDir = _moveDir;
  s.lastMoveDirNonZero = _lastMoveDirNonZero;
  s.backlashCfgDeg01 = (_cfg.backlashDeg01) ? (*_cfg.backlashDeg01) : 0;
  if (s.backlashCfgDeg01 < 0) s.backlashCfgDeg01 = -s.backlashCfgDeg01;
  // Bei Ring-Encoder darf kein Backlash angewendet werden
  if (_encoder && _encoder->getEncoderType() != ENCTYPE_MOTOR_AXIS) {
    s.backlashCfgDeg01 = 0;
  }
  s.backlashAppliedDeg01 = _lastBacklashAppliedDeg01;
  return s;
}
