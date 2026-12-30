#include "Rs485Dispatcher.h"
#include "Version.h"

#include <cmath>
#include <math.h>
#include <cstring>
#include <Preferences.h>
#include "RotorStore.h"

// Vorwaertsdeklarationen (werden in dieser Datei spaeter definiert)
static int32_t computeChecksumScaled100Local(uint8_t src, uint8_t dst, const String& params);
static String  formatScaled100Local(int32_t scaled);
static float parseFloatParam(const String& p);
static uint32_t parseU32Param(const String& p);
static bool parseBoolParam(const String& p);

#include "HalBoard.h"
#include "SafetyMonitor.h"
#include "HomingController.h"
#include "MotionController.h"
#include "MotorMcpwm.h"
#include "LoadMonitor.h"
#include "TempSensors.h"


// ============================================================================
// Kleine interne Helper (Pointer-sicher)
// ============================================================================

// uint8_t sicher lesen
static uint8_t safeU8(const uint8_t* p, uint8_t fallback) {
  return p ? *p : fallback;
}

// bool sicher lesen
static bool safeBool(const bool* p, bool fallback) {
  return p ? *p : fallback;
}

// uint32_t sicher lesen
static uint32_t safeU32(const uint32_t* p, uint32_t fallback) {
  return p ? *p : fallback;
}

// int32_t sicher lesen
static int32_t safeI32(const int32_t* p, int32_t fallback) {
  return p ? *p : fallback;
}

// Feinjustage-Offset (DGCAL): RS485-Winkel = physisch + cal
static int32_t dgCalNow(const Rs485DispatcherConfig& cfg) {
  return safeI32(cfg.dgCalDeg01, 0);
}
static int32_t toCalDeg01(const Rs485DispatcherConfig& cfg, int32_t physDeg01) {
  return physDeg01 + dgCalNow(cfg);
}
static int32_t toPhysDeg01(const Rs485DispatcherConfig& cfg, int32_t calDeg01) {
  return calDeg01 - dgCalNow(cfg);
}

static bool isRotorReferencedLocal(const Rs485DispatcherConfig& cfg, HomingController* homing) {
  const uint8_t ect = safeU8(cfg.encTypeU8, 1);
  if (ect == (uint8_t)ENCTYPE_ABSOLUTE_SSI) {
    return cfg.encoderAxis && cfg.encoderAxis->isSsiValid();
  }
  if (ect == (uint8_t)ENCTYPE_INCLINOMETER) {
    return cfg.encoderAxis && cfg.encoderAxis->isInclinoValid();
  }
  if (ect == (uint8_t)ENCTYPE_HH12) {
    return cfg.encoderAxis && cfg.encoderAxis->isHh12Valid();
  }
  return homing && homing->isReferenced();
}

static bool isAbsoluteEncType(const Rs485DispatcherConfig& cfg) {
  const uint8_t ect = safeU8(cfg.encTypeU8, 1);
  return ect == (uint8_t)ENCTYPE_ABSOLUTE_SSI ||
         ect == (uint8_t)ENCTYPE_INCLINOMETER ||
         ect == (uint8_t)ENCTYPE_HH12;
}

static bool isSsiEncType(const Rs485DispatcherConfig& cfg) {
  return safeU8(cfg.encTypeU8, 1) == (uint8_t)ENCTYPE_ABSOLUTE_SSI;
}

static bool isInclinoEncType(const Rs485DispatcherConfig& cfg) {
  return safeU8(cfg.encTypeU8, 1) == (uint8_t)ENCTYPE_INCLINOMETER;
}

static bool isHh12EncType(const Rs485DispatcherConfig& cfg) {
  return safeU8(cfg.encTypeU8, 1) == (uint8_t)ENCTYPE_HH12;
}

// SSI und Typ-4-Inklinometer belegen den Wind-Bus; Typ 5 (HH12) nicht.
static bool isWindExcludedEncType(const Rs485DispatcherConfig& cfg) {
  return isSsiEncType(cfg) || isInclinoEncType(cfg);
}

static void persistHh12Zero(Rs485DispatcherConfig& cfg) {
  if (!cfg.encoderAxis) return;
  const uint16_t z = cfg.encoderAxis->getHh12ZeroRaw();
  if (cfg.hh12ZeroRaw) *cfg.hh12ZeroRaw = z;
  if (cfg.hh12ZeroValid) *cfg.hh12ZeroValid = true;
  if (cfg.store) (void)cfg.store->saveConfig();
}

static int32_t encTypeAxisMaxLimitDeg01(const Rs485DispatcherConfig& cfg) {
  // Typ 1/2/3: bis 720° (2 Umdrehungen). Bei Typ 1/2 ist CPR = 360° wenn amax>360.
  (void)cfg;
  return 72000;
}

// ============================================================================
// Public
// ============================================================================

void Rs485Dispatcher::begin(Rs485Proto* proto,
                           HalBoard* board,
                           SafetyMonitor* safety,
                           HomingController* homing,
                           MotionController* motion,
                           LoadMonitor* loadMon,
                           TempSensors* temps,
                           const Rs485DispatcherConfig& cfg) {
  // Referenzen auf die Module merken
  _rs485 = proto;
  _board = board;
  _safety = safety;
  _homing = homing;
  _motion = motion;
  _loadMon = loadMon;
  _temps = temps;

  // Konfig (Pointer auf globale Parameter) merken
  _cfg = cfg;
}

void Rs485Dispatcher::update(uint32_t nowMs) {
  // Holt komplett empfangene Frames aus der RX-Queue (Empfang laeuft im Rs485Proto-RX-Task).
  //
  // Ohne Obergrenze: Busflut kann motion.update() verhungern lassen (Regler kommt zu spaet).
  // Im Leerlauf (keine Positionsfahrt, kein Homing) ist die Regelung billig — dann mehr
  // Frames pro Pass, damit GET* nicht "haengen bleiben" (Queue wuerde sonst mehrere
  // Loop-Takte brauchen).
  const bool motionBusy =
      (_motion && _motion->isMotionActive()) ||
      (_homing && _homing->isActive()) ||
      (_loadMon && _loadMon->isCalibrationRunning());
  // Bei sehr schnellen Retarget-Sequenzen (kleine SETPOSDG + sofortige Folgebefehle)
  // kann 14 Frames/Pass zu sichtbar spaeten ACKs fuehren, obwohl das Kommando bereits
  // in der Queue liegt. Etwas hoeherer Busy-Wert reduziert diese Latenz deutlich.
  const int maxFramesPerPass = motionBusy ? 24 : 64;
  if (!_rs485) return;

  // Faellige ERR-Retries zuerst senden, damit sie nicht hinter RX-Bursts haengen.
  processErrBroadcastRetry(nowMs);

  // JOG-Watchdog: wenn Master JOG:1/2 nicht mehr wiederholt -> weich stoppen
  updateJogWatchdog(nowMs);

  Rs485Frame f;
  for (int i = 0; i < maxFramesPerPass && _rs485->poll(f); ++i) {
    onFrame(f, nowMs);
  }
}

void Rs485Dispatcher::updateHomingKickRetry(uint32_t nowMs) {
  // Optionaler "Kick": falls Homing in einem undefinierten Zustand haengt,
  // wird es nach einer Wartezeit erneut gestartet.
  //
  // Verhalten ist absichtlich so gehalten wie im alten .ino:
  // - nur aktiv solange "nicht referenziert"
  // - wenn Homing aktiv ODER referenziert -> tries = 0
  // - wenn Zeit erreicht -> tries--, next = now + spacing, homing.start()

  if (!(_cfg.homingKickTries && _cfg.homingKickNextMs && _cfg.homingKickMaxTries && _cfg.homingKickSpacingMs)) return;
  if (!_homing) return;
  if (isAbsoluteEncType(_cfg)) return;

  if (*_cfg.homingKickTries == 0) return;

  // Sobald referenziert -> Kick aus
  if (isRotorReferencedLocal(_cfg, _homing)) {
    *_cfg.homingKickTries = 0;
    return;
  }

  // Wenn Homing aktiv -> Kick aus (wir wollen nicht waehrenddessen neu starten)
  if (_homing->isActive()) {
    *_cfg.homingKickTries = 0;
    return;
  }

  // Wartezeit noch nicht erreicht
  if (nowMs < *_cfg.homingKickNextMs) return;

  // Kick ausfuehren
  if (*_cfg.homingKickTries > 0) {
    (*_cfg.homingKickTries)--;
  }

  uint32_t spacing = safeU32(_cfg.homingKickSpacingMs, 150);
  *_cfg.homingKickNextMs = nowMs + spacing;

  if (safeBool(_cfg.debug, false)) {
    Serial.print("[HOMING] Kick-Retry: start() triesLeft=");
    Serial.println((int)*_cfg.homingKickTries);
  }

  startHomingWithUnwindHint();
}

int32_t Rs485Dispatcher::resolveHomingLastDeg01() const {
  int32_t best = -1;

  // Live-Encoder (nach Fault oft noch Counts/CPR im RAM)
  if (_cfg.encoderAxis) {
    int32_t live = 0;
    if (_cfg.encoderAxis->getPositionDeg01(live)) {
      best = live;
    }
  }

  // FRAM-POS (vor clearHomeValid)
  if (_cfg.store) {
    RotorPersistPos p{};
    if (_cfg.store->loadPos(p)) {
      if (p.deg01 > best) best = p.deg01;
    }
  }

  if (_homingLastKnownDeg01 > best) best = _homingLastKnownDeg01;
  return best;
}

void Rs485Dispatcher::startHomingWithUnwindHint() {
  if (!_homing) return;
  _homing->start(_homingLastKnownDeg01);
  if (safeBool(_cfg.debug, false) && _homingLastKnownDeg01 >= 36000) {
    Serial.print("[HOMING] Unwind 2. Runde (lastDeg01=");
    Serial.print(_homingLastKnownDeg01);
    Serial.println(")");
  }
}

void Rs485Dispatcher::updateJogWatchdog(uint32_t nowMs) {
  // Wenn Master JOG:1/JOG:2 nicht mehr wiederholt -> commandJogStop.
  if (!_jogActive) return;
  if (!_motion) {
    _jogActive = false;
    _jogDir = 0;
    return;
  }

  // SoftAP-Web: kein JOG-Watchdog — Stopp nur per JOG:0 (Taste loslassen).
  // Sonst: HTTP-Latenz > jogTimeoutMs -> harter Stopp/Start = Ruckeln.
  if (_cfg.wlanActive && *_cfg.wlanActive) return;

  // JOG-Bewegung bereits beendet (Limit / Auslaufen fertig) -> Watchdog aus
  if (!_motion->isJogActive()) {
    _jogActive = false;
    _jogDir = 0;
    return;
  }

  const uint32_t tout = safeU32(_cfg.jogTimeoutMs, 500);
  if (tout == 0) return; // 0 = Watchdog deaktiviert

  const uint32_t age = nowMs - _lastJogCmdMs;
  if (age < tout) return;

  // Watchdog: Abbremsen anfordern. Dispatcher-Ownership sofort loesen,
  // damit commandJogStop nicht jeden Loop neu getriggert wird.
  // Die Motion-Decel laeuft unabhaengig weiter (motion.isJogActive).
  _motion->commandJogStop(nowMs);
  _jogActive = false;
  _jogDir = 0;
  serialEventState("JOG_TIMEOUT");
}

void Rs485Dispatcher::onFrame(const Rs485Frame& f, uint32_t nowMs) {
  // 1) Logging (auch bei invalid)
  logRs485FrameToSerial(f);

  // 2) Ungueltige Frames: Wenn sie an uns adressiert sind, geben wir ein NAK zurueck,
  //    damit man eine falsche Checksumme sofort erkennt (sonst wuerde das Frame still
  //    verworfen und der Master sieht "kein ACK").
  if (!f.valid) {
    const uint8_t own = safeU8(_cfg.ownSlaveId, 0);
    const bool forUs = (f.slave == own) || isIdAliasActive(f.slave, nowMs);
    if (f.cmd.length() > 0 && forUs) {
      _replySrc = f.slave;
      const int32_t expScaled = computeChecksumScaled100Local(f.master, f.slave, f.params);
      const String expStr = formatScaled100Local(expScaled);
      // Format: NAK_<CMD>:BADCHK:<expected>
      sendNak(f.master, f.cmd, String("BADCHK:") + expStr);
      _replySrc = 0;
    }
    return;
  }

  // 3) Dispatch
  handleCommand(f, nowMs);
  _replySrc = 0;
}

void Rs485Dispatcher::sendErrBroadcast(uint8_t errCode) {
  if (!_rs485) return;
  if (errCode == 0) return;

  // ERR fuer alle Teilnehmer: Broadcast an 255.
  // Sicherheitsanforderung: 3x senden (sofort, +100ms, +200ms).
  const uint8_t ownId = safeU8(_cfg.ownSlaveId, 0);
  _rs485->sendFrame(ownId, 255, "ERR", String(errCode));

  _errRetryCode = errCode;
  _errRetriesRemaining = 2;
  _errRetryNextMs = millis() + 100;
}

void Rs485Dispatcher::processErrBroadcastRetry(uint32_t nowMs) {
  if (!_rs485) return;
  if (_errRetriesRemaining == 0) return;
  if ((int32_t)(nowMs - _errRetryNextMs) < 0) return;

  const uint8_t ownId = safeU8(_cfg.ownSlaveId, 0);
  _rs485->sendFrame(ownId, 255, "ERR", String(_errRetryCode));

  _errRetriesRemaining--;
  _errRetryNextMs = nowMs + 100;
}

// ============================================================================
// Private: Senden
// ============================================================================

bool Rs485Dispatcher::isIdAliasActive(uint8_t id, uint32_t nowMs) const {
  if (_idAliasPrev == 0 || _idAliasUntilMs == 0) return false;
  if (id != _idAliasPrev) return false;
  return (int32_t)(nowMs - _idAliasUntilMs) < 0;
}

void Rs485Dispatcher::armIdAlias(uint8_t oldId, uint32_t nowMs) {
  if (oldId == 0 || oldId == 255) return;
  _idAliasPrev = oldId;
  _idAliasUntilMs = nowMs + 5000u; // 5 s: Master kann noch an alte ID senden
}

void Rs485Dispatcher::sendAck(uint8_t master, const String& cmd, const String& params) {
  if (_localCapture) {
    _localWasNak = false;
    _localParams = params;
    return;
  }
  if (!_rs485) return;
  const uint8_t src = _replySrc ? _replySrc : safeU8(_cfg.ownSlaveId, 0);
  _rs485->sendFrame(src, master, "ACK_" + cmd, params);
}

void Rs485Dispatcher::sendNak(uint8_t master, const String& cmd, const String& params) {
  if (_localCapture) {
    _localWasNak = true;
    _localParams = params;
    return;
  }
  if (!_rs485) return;
  const uint8_t src = _replySrc ? _replySrc : safeU8(_cfg.ownSlaveId, 0);
  _rs485->sendFrame(src, master, "NAK_" + cmd, params);
}

bool Rs485Dispatcher::dispatchLocal(const char* cmd, const char* params, String& outParams, uint32_t nowMs) {
  outParams = "";
  if (!cmd || !cmd[0]) {
    outParams = "PARAM";
    return false;
  }

  Rs485Frame f;
  f.master = 1;
  f.slave = safeU8(_cfg.ownSlaveId, 0);
  f.cmd = String(cmd);
  f.params = params ? String(params) : String();
  f.valid = true;

  _localCapture = true;
  _localWasNak = true; // default: kein Reply = Fehler
  _localParams = "NORESP";
  handleCommand(f, nowMs);
  outParams = _localParams;
  const bool ok = !_localWasNak;
  _localCapture = false;
  _localParams = "";
  return ok;
}

// ============================================================================
// Private: Debug / Logging
// ============================================================================

void Rs485Dispatcher::logRs485FrameToSerial(const Rs485Frame& f) {
  // RS485-Frame-Logging soll komplett am Debug haengen.
  if (!(safeBool(_cfg.debug, false) && safeBool(_cfg.logFrames, false))) return;

  Serial.print("[RS485][RX] valid=");
  Serial.print(f.valid ? "1" : "0");
  Serial.print(" master=");
  Serial.print((int)f.master);
  Serial.print(" slave=");
  Serial.print((int)f.slave);
  Serial.print(" cmd=");
  Serial.print(f.cmd);
  Serial.print(" params=");
  Serial.println(f.params);
}

void Rs485Dispatcher::serialEventState(const char* tag) {
  if (!safeBool(_cfg.debug, false)) return;
  if (!_board || !_safety || !_homing || !_motion) return;

  Serial.print("[STATE] ");
  Serial.print(tag);

  Serial.print(" | fault=");
  Serial.print(_safety->isFault() ? 1 : 0);
  Serial.print(" err=");
  Serial.print((int)_safety->getErrorCode());

  Serial.print(" | homing=");
  Serial.print(_homing->isActive() ? 1 : 0);
  Serial.print(" ref=");
  Serial.print(_homing->isReferenced() ? 1 : 0);

  Serial.print(" | posActive=");
  Serial.print(_motion->isPosActive() ? 1 : 0);

  Serial.print(" | ENDL=");
  Serial.print(_board->readEndLeft() ? 1 : 0);
  Serial.print(" ENDR=");
  Serial.print(_board->readEndRight() ? 1 : 0);
  Serial.print(" ENDSTC=");
  Serial.print((int)_board->getEndstopCount());

  Serial.println();
}

// ============================================================================
// Private: Homing Kick (Initialisierung)
// ============================================================================

void Rs485Dispatcher::requestHomingKick(uint32_t nowMs, const char* reason) {
  // Das ist eine "Anschub"-Logik:
  // - tries/nextMs werden gesetzt
  // - die eigentliche Retry-Logik laeuft ueber updateHomingKickRetry()

  if (!(_cfg.homingKickTries && _cfg.homingKickNextMs && _cfg.homingKickMaxTries)) return;

  if (safeBool(_cfg.debug, false)) {
    Serial.print("[HOMING] requestKick reason=");
    Serial.println(reason);
  }

  *_cfg.homingKickTries = safeU8(_cfg.homingKickMaxTries, 0);

  // Wie im alten .ino: sofort moeglich (next = now)
  *_cfg.homingKickNextMs = nowMs;
}

// ============================================================================
// Private: Parser
// ============================================================================

int32_t Rs485Dispatcher::parseDeg01FromParam(const String& p) const {
  String s = p;
  s.trim();
  s.replace(",", ".");

  float f = s.toFloat();
  int32_t d01 = (int32_t)lroundf(f * 100.0f);

  // Clamping auf aktuelle Achsgrenzen
  if (_cfg.axisMinDeg01 && d01 < *_cfg.axisMinDeg01) d01 = *_cfg.axisMinDeg01;
  if (_cfg.axisMaxDeg01 && d01 > *_cfg.axisMaxDeg01) d01 = *_cfg.axisMaxDeg01;

  return d01;
}

// Hilfsparser fuer Zahlen/Booleans aus RS485-Parametern.
// - Akzeptiert ',' oder '.' als Dezimaltrenner.
// - Bool: "1/0", "true/false", "on/off".
static float parseFloatParam(const String& p) {
  String s = p;
  s.trim();
  s.replace(",", ".");
  return s.toFloat();
}

static uint32_t parseU32Param(const String& p) {
  String s = p;
  s.trim();
  if (s.length() == 0) return 0;
  return (uint32_t)strtoul(s.c_str(), nullptr, 10);
}

static int32_t parseI32Param(const String& p) {
  String s = p;
  s.trim();
  if (s.length() == 0) return 0;
  return (int32_t)strtol(s.c_str(), nullptr, 10);
}

// int32 aus [start,end) ohne String-Allokation (trim nur an den Raendern).
static int32_t parseI32Span(const char* start, const char* end) {
  while (start < end && (*start == ' ' || *start == '\t')) start++;
  while (end > start && (end[-1] == ' ' || end[-1] == '\t')) end--;
  if (start >= end) return 0;
  size_t n = (size_t)(end - start);
  if (n > 15) n = 15;
  char buf[16];
  memcpy(buf, start, n);
  buf[n] = '\0';
  return (int32_t)strtol(buf, nullptr, 10);
}

// Drei durch ';' getrennte int32 (GET*BINS: DIR;START;COUNT) — kein substring/trim-Kopieren.
static bool parseSemiColon3I32Params(const String& in, int32_t& a, int32_t& b, int32_t& c) {
  const char* s = in.c_str();
  const size_t len = in.length();
  size_t lo = 0;
  size_t hi = len;
  while (lo < hi && (s[lo] == ' ' || s[lo] == '\t')) lo++;
  while (hi > lo && (s[hi - 1] == ' ' || s[hi - 1] == '\t')) hi--;
  if (lo >= hi) return false;

  const char* p = s + lo;
  const size_t n = hi - lo;
  const char* semi1 = (const char*)memchr(p, ';', n);
  if (!semi1) return false;
  const size_t rest = (size_t)(p + n - (semi1 + 1));
  const char* semi2 = (const char*)memchr(semi1 + 1, ';', rest);
  if (!semi2) return false;

  const char* end = p + n;
  a = parseI32Span(p, semi1);
  b = parseI32Span(semi1 + 1, semi2);
  c = parseI32Span(semi2 + 1, end);
  return true;
}

// Vier durch ';' getrennte int32 (GETCALBINS: STAGE;DIR;START;COUNT) — kein substring/trim-Kopieren.
static bool parseSemiColon4I32Params(const String& in, int32_t& a, int32_t& b, int32_t& c, int32_t& d) {
  const char* s = in.c_str();
  const size_t len = in.length();
  size_t lo = 0;
  size_t hi = len;
  while (lo < hi && (s[lo] == ' ' || s[lo] == '\t')) lo++;
  while (hi > lo && (s[hi - 1] == ' ' || s[hi - 1] == '\t')) hi--;
  if (lo >= hi) return false;

  const char* p = s + lo;
  const size_t n = hi - lo;
  const char* semi1 = (const char*)memchr(p, ';', n);
  if (!semi1) return false;
  const size_t rest1 = (size_t)(p + n - (semi1 + 1));
  const char* semi2 = (const char*)memchr(semi1 + 1, ';', rest1);
  if (!semi2) return false;
  const size_t rest2 = (size_t)(p + n - (semi2 + 1));
  const char* semi3 = (const char*)memchr(semi2 + 1, ';', rest2);
  if (!semi3) return false;

  const char* end = p + n;
  a = parseI32Span(p, semi1);
  b = parseI32Span(semi1 + 1, semi2);
  c = parseI32Span(semi2 + 1, semi3);
  d = parseI32Span(semi3 + 1, end);
  return true;
}

static uint8_t parseU8Param(const String& p) {
  uint32_t v = parseU32Param(p);
  if (v > 255) v = 255;
  return (uint8_t)v;
}

static bool parseBoolParam(const String& p) {
  String s = p;
  s.trim();
  s.toLowerCase();
  if (s == "1" || s == "true" || s == "on" || s == "yes") return true;
  if (s == "0" || s == "false" || s == "off" || s == "no") return false;
  // Fallback: alles != 0 als true
  return (s.toInt() != 0);
}

static int32_t parseDeg01NoClamp(const String& p) {
  String s = p;
  s.trim();
  s.replace(",", ".");
  float f = s.toFloat();
  return (int32_t)lroundf(f * 100.0f);
}


static String formatFloatComma(float v, uint8_t decimals) {
  char buf[32];
  // snprintf mit * ist auf ESP32 ok
  snprintf(buf, sizeof(buf), "%.*f", (int)decimals, (double)v);
  String s(buf);
  s.replace(".", ",");
  return s;
}


// ============================================================================
// RS485-Checksum-Helfer (nur fuer Debug/NAK bei BADCHK)
// ============================================================================
//
// Das Protokoll erwartet als "chk" eine Dezimalzahl mit optional 2 Nachkommastellen.
// Intern wird sie als "scaled100" (Wert * 100) behandelt.
// Die Checksumme ist kompatibel zu Rs485Proto::computeChecksumScaled100():
//   chk_scaled = (src + dst) * 100 + value_scaled   (value vorzeichenbehaftet)
// value_scaled kommt aus dem letzten Token in params nach ':' (z.B. "X:50" -> 50).
//
// Vorteil: Wenn der Master eine falsche chk sendet, koennen wir ein NAK mit der
// erwarteten Checksumme schicken, damit das Debugging einfacher wird.

static bool parseDecimalScaled100Local(const String& sIn, int32_t& outScaled) {
  String s = sIn;
  s.trim();
  if (s.length() == 0) return false;

  // Vorzeichen
  bool neg = false;
  if (s[0] == '-') {
    neg = true;
    s = s.substring(1);
  } else if (s[0] == '+') {
    s = s.substring(1);
  }
  s.trim();
  if (s.length() == 0) return false;

  // Trenner ',' oder '.'
  int p = s.indexOf(',');
  if (p < 0) p = s.indexOf('.');

  String a = (p >= 0) ? s.substring(0, p) : s;
  String b = (p >= 0) ? s.substring(p + 1) : String("");

  a.trim();
  b.trim();

  if (a.length() == 0) a = "0";

  for (uint16_t i = 0; i < a.length(); i++) {
    char ch = a[i];
    if (!(ch >= '0' && ch <= '9')) return false;
  }
  for (uint16_t i = 0; i < b.length(); i++) {
    char ch = b[i];
    if (!(ch >= '0' && ch <= '9')) return false;
  }

  long intPart = a.toInt();

  long frac = 0;
  if (b.length() == 0) {
    frac = 0;
  } else if (b.length() == 1) {
    frac = b.toInt() * 10L;
  } else {
    // mindestens 2 Stellen: nur die ersten 2 nehmen (deterministisch, kein Runden)
    String b2 = b.substring(0, 2);
    frac = b2.toInt();
  }

  long scaled = intPart * 100L + frac;
  if (neg) scaled = -scaled;

  outScaled = (int32_t)scaled;
  return true;
}

// Fallback fuer freie Textfelder (z.B. Antennennamen): siehe
// Rs485Proto::extractLastEmbeddedNumberScaled100 (identische Logik, lokale Kopie
// nur fuer die BADCHK-Anzeige bei ungueltigen Frames).
static bool extractLastEmbeddedNumberScaled100Local(const String& s, int32_t& outScaled) {
  const int len = s.length();
  int end = -1;
  for (int i = len - 1; i >= 0; i--) {
    const char c = s.charAt(i);
    if (c >= '0' && c <= '9') { end = i; break; }
  }
  if (end < 0) return false;

  int start = end;
  bool sawSep = false;
  while (start - 1 >= 0) {
    const char c = s.charAt(start - 1);
    if (c >= '0' && c <= '9') { start--; continue; }
    if ((c == ',' || c == '.') && !sawSep) { sawSep = true; start--; continue; }
    break;
  }
  if (start - 1 >= 0) {
    const char c = s.charAt(start - 1);
    if (c == '-' || c == '+') start--;
  }

  const String numStr = s.substring(start, end + 1);
  return parseDecimalScaled100Local(numStr, outScaled);
}

static int32_t extractValueScaled100Local(const String& params) {
  String p = params;
  p.trim();
  if (p.length() == 0) return 0;

  // letzten Token nach ':' nehmen (damit "L:25" -> 25)
  int lastColon = p.lastIndexOf(':');
  String token = (lastColon >= 0) ? p.substring(lastColon + 1) : p;
  token.trim();

  // Wenn params eine Liste enthaelt (z.B. "1;2;3"),
  // nehmen wir fuer die Checksumme das letzte Listenelement.
  while (token.length() > 0 && token.charAt(token.length() - 1) == ';') {
    token.remove(token.length() - 1);
    token.trim();
  }
  int lastSemi = token.lastIndexOf(';');
  if (lastSemi >= 0) {
    token = token.substring(lastSemi + 1);
    token.trim();
  }

  int32_t vScaled = 0;
  if (!parseDecimalScaled100Local(token, vScaled)) {
    if (!extractLastEmbeddedNumberScaled100Local(token, vScaled)) return 0;
  }

  // Vorzeichen behalten (wie Rs485Proto::extractValueScaled100)
  return vScaled;
}

static int32_t computeChecksumScaled100Local(uint8_t src, uint8_t dst, const String& params) {
  const int32_t v = extractValueScaled100Local(params);
  const int32_t sum = ((int32_t)src + (int32_t)dst) * 100 + v;
  return sum;
}

static String formatScaled100Local(int32_t scaled) {
  // Ausgabe: ohne Nachkommastellen wenn .00, sonst mit 2 Nachkommastellen (Komma)
  bool neg = false;
  if (scaled < 0) {
    neg = true;
    scaled = -scaled;
  }
  int32_t ip = scaled / 100;
  int32_t fr = scaled % 100;

  if (fr == 0) {
    return neg ? (String("-") + String(ip)) : String(ip);
  }

  char buf[32];
  snprintf(buf, sizeof(buf), "%s%ld,%02ld", neg ? "-" : "", (long)ip, (long)fr);
  return String(buf);
}

static bool floatChanged(float a, float b, float eps = 0.0005f) {
  return fabsf(a - b) > eps;
}


String Rs485Dispatcher::formatDeg01ToString(int32_t deg01) const {
  // Immer mit 2 Nachkommastellen, Dezimaltrenner ',' (wie im RS485-Protokoll genutzt)
  // Beispiel: 12345 -> "123,45"
  bool neg = (deg01 < 0);
  int32_t a = neg ? -deg01 : deg01;
  int32_t ip = a / 100;
  int32_t fp = a % 100;

  char buf[32];
  snprintf(buf, sizeof(buf), "%s%ld,%02ld", neg ? "-" : "", (long)ip, (long)fp);
  return String(buf);
}

// ============================================================================
// Inklinometer-Proxy (SETINC* / GETINC* → Serial2 #SET*/#GET*)
// ============================================================================

enum IncParamKind : uint8_t {
  INC_PK_NONE = 0,       // nur GET, kein Parameter
  INC_PK_BOOL01,         // 0/1
  INC_PK_FLOAT,          // float (Komma/Punkt)
  INC_PK_MOUNT,          // 0/90/180/270
  INC_PK_DEC,            // 0/1/2
  INC_PK_SHKTH,          // 1..63
  INC_PK_SHKWN,          // 1..3600
  INC_PK_SHKLM,          // 0..60
  INC_PK_SHKERR_CLEAR,   // SET nur 0
};

struct IncCmdEntry {
  const char* rotorSuffix;   // nach GETINC / SETINC, z.B. "CAL"
  const char* sensorName;    // Sensor-Basis ohne GET/SET, z.B. "CALIB"
  IncParamKind setKind;      // INC_PK_NONE = kein SET
  bool getOk;
};

// Rotor-Suffix → Sensor-Name (GETINCxxx / SETINCxxx)
static const IncCmdEntry kIncCmds[] = {
  { "VER",    "VERSION",  INC_PK_NONE,         true },  // nur GET
  { "UID",    "UID",      INC_PK_NONE,         true },  // nur GET
  { "DG",     "DG",       INC_PK_NONE,         true },  // nur GET (Sensor-Rohwinkel)
  { "SWAPXY", "SWAPXY",   INC_PK_BOOL01,       true },
  { "INVREF", "INVREF",   INC_PK_BOOL01,       true },
  { "INVSEN", "INVSENS",  INC_PK_BOOL01,       true },
  { "INVROT", "INVROT",   INC_PK_BOOL01,       true },
  { "MOUNT",  "MOUNTROT", INC_PK_MOUNT,        true },
  { "LIM180", "LIMIT180", INC_PK_BOOL01,       true },
  { "CAL",    "CALIB",    INC_PK_FLOAT,        true },
  { "FS1G",   "FS1G",     INC_PK_BOOL01,       true },
  { "DEC",    "ELEVDEC",  INC_PK_DEC,          true },
  { "FILT",   "FILTER",   INC_PK_FLOAT,        true },
  { "SHKTH",  "SHOCKTHS", INC_PK_SHKTH,        true },
  { "SHKWN",  "SHOCKWIN", INC_PK_SHKWN,        true },
  { "SHKLM",  "SHOCKLIM", INC_PK_SHKLM,        true },
  { "SHKCT",  "SHOCKCNT", INC_PK_NONE,         true },
  { "SHKER",  "SHOCKERR", INC_PK_SHKERR_CLEAR, true },
  { "WLAN",   "WIFI",     INC_PK_BOOL01,       true },
  { "DBG",    "DEBUG",    INC_PK_BOOL01,       true },
  { "STL",    "SETTLED",  INC_PK_NONE,         true },
  { "SHK",    "SHOCK",    INC_PK_NONE,         true },
};

static const IncCmdEntry* findIncCmd(const char* suffix) {
  if (!suffix) return nullptr;
  for (size_t i = 0; i < (sizeof(kIncCmds) / sizeof(kIncCmds[0])); ++i) {
    if (strcmp(kIncCmds[i].rotorSuffix, suffix) == 0) return &kIncCmds[i];
  }
  return nullptr;
}

static String formatInclinoGetValue(const String& raw) {
  // Sensor liefert Floats oft mit Punkt; Rotor-Protokoll nutzt Komma.
  // SemVer (z. B. 1.3.5) und Text (UID) nicht umschreiben: >1 Punkt bzw. Nicht-Zahl.
  String s = raw;
  s.trim();
  int dots = 0;
  bool numeric = (s.length() > 0);
  for (unsigned i = 0; i < s.length(); ++i) {
    const char c = s[i];
    if (c == '.') {
      ++dots;
      continue;
    }
    if (!((c >= '0' && c <= '9') || c == ',' || c == '-' || c == '+' || c == 'e' ||
          c == 'E')) {
      numeric = false;
      break;
    }
  }
  if (numeric && dots <= 1) s.replace(".", ",");
  return s;
}

static bool buildInclinoSetTail(const IncCmdEntry& e, const String& params,
                                String& outTail, String& outNakReason) {
  outNakReason = "BADVAL";
  char buf[48];

  switch (e.setKind) {
    case INC_PK_NONE:
      outNakReason = "NOSUP";
      return false;

    case INC_PK_BOOL01: {
      const bool v = parseBoolParam(params);
      snprintf(buf, sizeof(buf), "SET%s,%u", e.sensorName, v ? 1u : 0u);
      outTail = buf;
      return true;
    }

    case INC_PK_FLOAT: {
      const float v = parseFloatParam(params);
      if (!std::isfinite(v)) return false;
      // CALIB −180..180, FILTER 0.01..1 — Sensor validiert; hier nur Format.
      snprintf(buf, sizeof(buf), "SET%s,%.4f", e.sensorName, (double)v);
      outTail = buf;
      return true;
    }

    case INC_PK_MOUNT: {
      const uint32_t v = parseU32Param(params);
      if (!(v == 0u || v == 90u || v == 180u || v == 270u)) return false;
      snprintf(buf, sizeof(buf), "SET%s,%u", e.sensorName, (unsigned)v);
      outTail = buf;
      return true;
    }

    case INC_PK_DEC: {
      const uint32_t v = parseU32Param(params);
      if (v > 2u) return false;
      snprintf(buf, sizeof(buf), "SET%s,%u", e.sensorName, (unsigned)v);
      outTail = buf;
      return true;
    }

    case INC_PK_SHKTH: {
      const uint32_t v = parseU32Param(params);
      if (v < 1u || v > 63u) return false;
      snprintf(buf, sizeof(buf), "SET%s,%u", e.sensorName, (unsigned)v);
      outTail = buf;
      return true;
    }

    case INC_PK_SHKWN: {
      const uint32_t v = parseU32Param(params);
      if (v < 1u || v > 3600u) return false;
      snprintf(buf, sizeof(buf), "SET%s,%u", e.sensorName, (unsigned)v);
      outTail = buf;
      return true;
    }

    case INC_PK_SHKLM: {
      const uint32_t v = parseU32Param(params);
      if (v > 60u) return false;
      snprintf(buf, sizeof(buf), "SET%s,%u", e.sensorName, (unsigned)v);
      outTail = buf;
      return true;
    }

    case INC_PK_SHKERR_CLEAR: {
      const uint32_t v = parseU32Param(params);
      if (v != 0u) return false;
      snprintf(buf, sizeof(buf), "SET%s,0", e.sensorName);
      outTail = buf;
      return true;
    }
  }
  return false;
}

// ============================================================================
// Private: Command Dispatcher
// ============================================================================


void Rs485Dispatcher::handleCommand(const Rs485Frame& f, uint32_t nowMs) {
  if (!_rs485 || !_safety || !_homing || !_motion) return;

  const uint8_t ownId = safeU8(_cfg.ownSlaveId, 0);
  const bool viaAlias = isIdAliasActive(f.slave, nowMs);

  // Adressierung: eigene ID, Broadcast 255, oder kurz die vorherige ID nach ID-Wechsel.
  if (!((f.slave == ownId) || (f.slave == 255) || viaAlias)) return;

  // Gerichtete Antworten mit der adressierten SRC (wichtig bei Alias = alte ID).
  _replySrc = (f.slave != 255) ? f.slave : ownId;

  // Broadcast: zur Sicherheit NICHT antworten (sonst Kollision, wenn spaeter mehrere Slaves existieren)
  // Ausnahme: SETROTORID sendet gezielt ACK von der alten ID (siehe unten).
  const bool shouldReply = (f.slave != 255);

  String cmd = f.cmd;
  cmd.trim();
  cmd.toUpperCase();

  // ------------------------------------------------------------------------
  // SETINC* / GETINC* — Typ 4: Proxy Serial2; Typ 5: lokal HH12; sonst ENCTYPE
  // ------------------------------------------------------------------------
  if (cmd.startsWith("GETINC") || cmd.startsWith("SETINC")) {
    const bool isSet = cmd.startsWith("SETINC");
    const String suffix = cmd.substring(6); // SETINC / GETINC beide Länge 6
    const IncCmdEntry* ent = findIncCmd(suffix.c_str());
    if (!ent) {
      if (shouldReply) sendNak(f.master, cmd, "NOSUP");
      return;
    }

    // ---- Typ 5 HH12: lokale Lage-Befehle (INVROT/MOUNT/CAL/LIM180/DG) ----
    if (isHh12EncType(_cfg)) {
      auto saveHh12Runtime = [&]() {
        if (_cfg.store) (void)_cfg.store->saveConfig();
      };

      // Nur diese Suffixe sind für HH12 sinnvoll
      const bool hh12Ok =
          (suffix == "INVROT" || suffix == "MOUNT" || suffix == "CAL" ||
           suffix == "LIM180" || suffix == "DG");
      if (!hh12Ok) {
        if (shouldReply) sendNak(f.master, cmd, "NOSUP");
        return;
      }
      if (!_cfg.encoderAxis) {
        if (shouldReply) sendNak(f.master, cmd, "NOHW");
        return;
      }

      if (suffix == "DG") {
        if (isSet) {
          if (shouldReply) sendNak(f.master, cmd, "NOSUP");
          return;
        }
        int32_t deg01 = 0;
        if (!_cfg.encoderAxis->getPositionDeg01(deg01, false)) {
          if (shouldReply) sendNak(f.master, cmd, "NOABS");
          return;
        }
        if (shouldReply) sendAck(f.master, cmd, formatDeg01ToString(deg01));
        return;
      }

      if (suffix == "INVROT") {
        if (isSet) {
          const bool v = parseBoolParam(f.params);
          if (_cfg.encInvert) *_cfg.encInvert = v;
          _cfg.encoderAxis->setInvertDirection(v);
          saveHh12Runtime();
          if (shouldReply) sendAck(f.master, cmd, "1");
          serialEventState("SETINCINVROT_HH12");
        } else {
          const bool v = _cfg.encoderAxis->getInvertDirection();
          if (shouldReply) sendAck(f.master, cmd, v ? "1" : "0");
        }
        return;
      }

      if (suffix == "MOUNT") {
        if (isSet) {
          const uint32_t v = parseU32Param(f.params);
          if (v != 0 && v != 90 && v != 180 && v != 270) {
            if (shouldReply) sendNak(f.master, cmd, "BADVAL");
            return;
          }
          _cfg.encoderAxis->setHh12MountDeg((uint16_t)v);
          if (_cfg.hh12MountDeg) *_cfg.hh12MountDeg = (uint16_t)v;
          saveHh12Runtime();
          if (shouldReply) sendAck(f.master, cmd, "1");
          serialEventState("SETINCMOUNT_HH12");
        } else {
          if (shouldReply) {
            sendAck(f.master, cmd, String((unsigned)_cfg.encoderAxis->getHh12MountDeg()));
          }
        }
        return;
      }

      if (suffix == "CAL") {
        if (isSet) {
          const int32_t deg01 = parseDeg01FromParam(f.params);
          if (deg01 < -18000 || deg01 > 18000) {
            if (shouldReply) sendNak(f.master, cmd, "BADVAL");
            return;
          }
          _cfg.encoderAxis->setHh12CalDeg01(deg01);
          if (_cfg.hh12CalDeg01) *_cfg.hh12CalDeg01 = deg01;
          saveHh12Runtime();
          if (shouldReply) sendAck(f.master, cmd, "1");
          serialEventState("SETINCCAL_HH12");
        } else {
          if (shouldReply) {
            sendAck(f.master, cmd,
                    formatDeg01ToString(_cfg.encoderAxis->getHh12CalDeg01()));
          }
        }
        return;
      }

      if (suffix == "LIM180") {
        if (isSet) {
          const bool v = parseBoolParam(f.params);
          _cfg.encoderAxis->setHh12Lim180(v);
          if (_cfg.hh12Lim180) *_cfg.hh12Lim180 = v;
          saveHh12Runtime();
          if (shouldReply) sendAck(f.master, cmd, "1");
          serialEventState("SETINCLIM180_HH12");
        } else {
          if (shouldReply) {
            sendAck(f.master, cmd, _cfg.encoderAxis->getHh12Lim180() ? "1" : "0");
          }
        }
        return;
      }

      if (shouldReply) sendNak(f.master, cmd, "NOSUP");
      return;
    }

    // ---- Typ 4: Proxy zum Inklinometer ----
    if (!isInclinoEncType(_cfg)) {
      if (shouldReply) sendNak(f.master, cmd, "ENCTYPE");
      return;
    }
    if (!_board || !_board->isInclinoHardwareAvailable()) {
      if (shouldReply) sendNak(f.master, cmd, "NOHW");
      return;
    }

    if (isSet) {
      if (ent->setKind == INC_PK_NONE) {
        if (shouldReply) sendNak(f.master, cmd, "NOSUP");
        return;
      }
      String reqTail;
      String nakReason;
      if (!buildInclinoSetTail(*ent, f.params, reqTail, nakReason)) {
        if (shouldReply) sendNak(f.master, cmd, nakReason);
        return;
      }
      String payload;
      const HalBoard::InclinoTxStatus st = _board->inclinoTransact(reqTail.c_str(), payload);
      if (st == HalBoard::INCLINO_TX_OK) {
        if (shouldReply) sendAck(f.master, cmd, "1");
        serialEventState("SETINC");
      } else if (st == HalBoard::INCLINO_TX_TIMEOUT) {
        if (shouldReply) sendNak(f.master, cmd, "TIMEOUT");
      } else if (st == HalBoard::INCLINO_TX_NACK) {
        if (shouldReply) sendNak(f.master, cmd, "ERR");
      } else if (st == HalBoard::INCLINO_TX_NOHW) {
        if (shouldReply) sendNak(f.master, cmd, "NOHW");
      } else {
        if (shouldReply) sendNak(f.master, cmd, "ERR");
      }
      return;
    }

    // GET Typ 4
    if (!ent->getOk) {
      if (shouldReply) sendNak(f.master, cmd, "NOSUP");
      return;
    }
    {
      char getTail[40];
      snprintf(getTail, sizeof(getTail), "GET%s", ent->sensorName);
      String payload;
      const HalBoard::InclinoTxStatus st = _board->inclinoTransact(getTail, payload);
      if (st == HalBoard::INCLINO_TX_OK) {
        if (shouldReply) sendAck(f.master, cmd, formatInclinoGetValue(payload));
      } else if (st == HalBoard::INCLINO_TX_TIMEOUT) {
        if (shouldReply) sendNak(f.master, cmd, "TIMEOUT");
      } else if (st == HalBoard::INCLINO_TX_NACK) {
        if (shouldReply) sendNak(f.master, cmd, "ERR");
      } else if (st == HalBoard::INCLINO_TX_NOHW) {
        if (shouldReply) sendNak(f.master, cmd, "NOHW");
      } else {
        if (shouldReply) sendNak(f.master, cmd, "ERR");
      }
    }
    return;
  }

  // Deadman/Keepalive:
  // - Es soll NUR dann als Lebenszeichen zaehlen, wenn ein Frame an UNSERE
  //   eigene ID adressiert ist.
  // - Broadcast (255) soll den Deadman NICHT "am Leben halten", weil sonst
  //   auch fremde/unsaubere Bus-Telegramme oder allgemeine Broadcasts eine
  //   Bewegung unbegrenzt lauffaehig halten koennten.
  // - Auch Legacy-SETPOSCC zaehlt als Keepalive (Master sendet das oft waehrend
  //   der Fahrt), auch wenn der Befehl selbst ignoriert wird.
  if (f.slave == ownId || viaAlias) {
    _lastGetPosCmdMs = nowMs;
  }

  // SETPOSCC: wird von diesem Rotor nicht unterstuetzt (Fremd-/Legacy-Master).
  // Stillschweigend verwerfen — kein ACK, kein NAK, keine Motion-Seiteneffekte.
  // Deadman wurde oben bereits aktualisiert.
  if (f.slave == ownId && cmd == "SETPOSCC") {
    return;
  }


  // FRAM: nur schreiben, wenn ein SET wirklich etwas aendert.
  RotorStore* store = _cfg.store;

  // ------------------------------------------------------------------------
  // Kleine Helper fuer SET/GET-Parameter
  // ------------------------------------------------------------------------
  auto clampPercent = [](float v) -> float {
    if (v < 0.0f) return 0.0f;
    if (v > 100.0f) return 100.0f;
    return v;
  };

  auto persistPutU8 = [&](const char* /*key*/, uint8_t* var, uint8_t nv) {
    if (!var) return;
    if (*var == nv) return;
    *var = nv;
    if (store) store->saveConfig();
  };

  auto persistPutI32 = [&](const char* /*key*/, int32_t* var, int32_t nv) {
    if (!var) return;
    if (*var == nv) return;
    *var = nv;
    if (store) store->saveConfig();
  };

  auto persistPutU32 = [&](const char* /*key*/, uint32_t* var, uint32_t nv) {
    if (!var) return;
    if (*var == nv) return;
    *var = nv;
    if (store) store->saveConfig();
  };

  auto persistPutBool = [&](const char* /*key*/, bool* var, bool nv) {
    if (!var) return;
    if (*var == nv) return;
    *var = nv;
    if (store) store->saveConfig();
  };

  auto persistPutFloat = [&](const char* /*key*/, float* var, float nv) {
    if (!var) return;
    if (!floatChanged(*var, nv)) return;
    *var = nv;
    if (store) store->saveConfig();
  };

  auto persistPutString = [&](const char* /*key*/, String* var, const String& nv) {
    if (!var) return;
    if (*var == nv) return;
    *var = nv;
    if (store) store->saveConfig();
  };

  // SafetyConfig live aktualisieren (ohne Neustart).
  auto applySafetyUpdate = [&]() {
    if (!_safety) return;
    SafetyConfig c = _safety->getConfig();

    if (_cfg.cmdTimeoutMs)   c.cmdTimeoutMs = *_cfg.cmdTimeoutMs;
    if (_cfg.isSoftWarnMv)   c.isSoftWarnMv = *_cfg.isSoftWarnMv;
    if (_cfg.isHardStopMv)   c.isHardStopMv = *_cfg.isHardStopMv;

    // Details Stromueberwachung
    if (_cfg.isGraceMs)      c.isGraceMs = *_cfg.isGraceMs;
    if (_cfg.isHardHoldMs)   c.isHardHoldMs = *_cfg.isHardHoldMs;
    if (_cfg.isFilterLen) {
      uint8_t fl = *_cfg.isFilterLen;
      if (fl < 1) fl = 1;
      if (fl > 32) fl = 32;
      c.isFilterLen = fl;
    }

    // Stall-Erkennung
    if (_cfg.stallMonitorEnabled) c.stallMonitorEnabled = *_cfg.stallMonitorEnabled;
    if (_cfg.minStallPwm)         c.stallArmDutyAbs = *_cfg.minStallPwm;
    if (_cfg.stallTimeoutMs) c.stallTimeoutMs = *_cfg.stallTimeoutMs;
    if (_cfg.stallMinCounts)      c.stallMinCounts = *_cfg.stallMinCounts;

    _safety->updateConfig(c);
  };

  // HomingConfig live aktualisieren (ohne Neustart).
  auto applyHomingUpdate = [&]() {
    if (!_homing) return;

    // WICHTIG:
    // Wir wollen bei partiellen RS485-Updates nicht alle anderen Homing-Parameter
    // (z.B. Rampenlaengen in Counts) auf Defaults zuruecksetzen.
    HomingConfig hc = _homing->getConfig();

    hc.fastPwmPercent = (_cfg.homeFastPwmPercent) ? *_cfg.homeFastPwmPercent : hc.fastPwmPercent;

    // SEEK-MIN (konstante PWM nach der Anfahr-Rampe)
    hc.seekMinPwmPercent = (_cfg.homeSeekMinPwmPercent) ? *_cfg.homeSeekMinPwmPercent : hc.seekMinPwmPercent;

    // Approach (langsam) soll identisch zu g_minPwm bleiben.
    // Backoff bleibt separat konfigurierbar.
    if (_cfg.minPwm) {
      hc.approachPwmPercent = *_cfg.minPwm;
    }
    const float back = (_cfg.homeBackoff) ? *_cfg.homeBackoff : hc.backoffPwmPercent;
    hc.backoffPwmPercent = back;

    hc.returnToZero     = (_cfg.homeReturnToZero) ? *_cfg.homeReturnToZero : hc.returnToZero;
    hc.segmentTimeoutMs = (_cfg.homeTimeoutMs) ? *_cfg.homeTimeoutMs : hc.segmentTimeoutMs;

    if (_cfg.homeBacklashMeasScale) {
      float s = *_cfg.homeBacklashMeasScale;
      if (s < 0.1f) s = 0.1f;
      if (s > 1.0f) s = 1.0f;
      hc.backlashMeasuredToModelScale = s;
    }

    _homing->updateConfig(hc);
  };

  // Neustart anfordern (der eigentliche ESP.restart() passiert in loop()).
  // Wird genutzt, wenn Parameter geaendert werden, die nur beim setup() sauber
  // uebernommen werden koennen (z.B. EncoderType / ExpectedCounts).
  auto requestRestart = [&](uint32_t delayMs) {
    if (_cfg.restartRequested) *_cfg.restartRequested = true;
    if (_cfg.restartAtMs) *_cfg.restartAtMs = nowMs + delayMs;
  };

  // ------------------------------------------------------------------------
  // TEST
  // ------------------------------------------------------------------------
  if (cmd == "TEST") {
    if (shouldReply) sendAck(f.master, "TEST", "1");
    return;
  }

  // ------------------------------------------------------------------------
  // RESET (Werksreset / FRAM loeschen)
  // - Invalidiert FRAM-Header (Boot schreibt Defaults neu)
  // - Danach IMMER Reboot
  // ------------------------------------------------------------------------
  if (cmd == "RESET") {
    RotorStore* st = _cfg.store;
    if (!st) {
      if (shouldReply) sendNak(f.master, "RESET", "NOSTORE");
      return;
    }

    st->factoryReset();

    if (shouldReply) sendAck(f.master, "RESET", "1");

    requestRestart(300);
    serialEventState("RESET");
    return;
  }

  // ------------------------------------------------------------------------
  // STOP
  // - Soll sauber auslaufen: Ziel wird auf Stop-Punkt (aktuelle Position) gesetzt.
  // - Der Regler bremst damit mit der aktuellen Rampe ab, rollt ggf. aus und
  //   faehrt dann wieder zurueck (Grobprofil + Feinphase).
  // ------------------------------------------------------------------------
  if (cmd == "STOP") {
    // Hinweis: Fehler (ERR) werden nur bei SETREF quittiert.
    // Warnungen werden nur ueber DELWARN geloescht.

    // JOG-Ownership beenden (Watchdog soll danach nicht mehr stoppen)
    _jogActive = false;
    _jogDir = 0;

    // Waehrend Homing: Stop-Punkt macht keinen Sinn -> Homing abbrechen + weich stoppen
    if (_homing->isActive()) {
      _homing->abort();
      _motion->commandStopSoft();
    } else {
      _motion->commandStopToCurrentPosition(nowMs);
    }

    // Laufende Live-Statistik / Kalibrierung abbrechen
    if (_loadMon) {
      _loadMon->abortLiveMoveTracking();
      if (_loadMon->isCalibrationRunning()) {
        _loadMon->abortCalibration(nowMs);
      }
    }

    if (shouldReply) sendAck(f.master, "STOP", "1");
    serialEventState("STOP");
    return;
  }

  // ------------------------------------------------------------------------
  // NSTOP (Not-Aus)
  // - Sofort alles auf 0, keine Rampe.
  // - Latcht einen Safety-Fault, damit der Motor garantiert aus bleibt.
  // ------------------------------------------------------------------------
  if (cmd == "NSTOP") {
    // JOG-Ownership beenden
    _jogActive = false;
    _jogDir = 0;

    _homing->abort();
    _motion->commandStopSoft();

    _safety->triggerEmergencyStop(SE_NSTOP_CMD);

    // Laufende Live-Statistik / Kalibrierung abbrechen
    if (_loadMon) {
      _loadMon->abortLiveMoveTracking();
      if (_loadMon->isCalibrationRunning()) {
        _loadMon->abortCalibration(nowMs);
      }
    }

    if (shouldReply) sendAck(f.master, "NSTOP", "1");
    serialEventState("NSTOP");
    return;
  }

  // ------------------------------------------------------------------------
  // GETREF (nur Referenz-Flag; waehrend Homing bleibt 0 bis HOME_DONE)
  // ------------------------------------------------------------------------
  if (cmd == "GETREF") {
    const bool ref = isRotorReferencedLocal(_cfg, _homing);
    if (shouldReply) sendAck(f.master, "GETREF", ref ? "1" : "0");
    return;
  }

  // ------------------------------------------------------------------------
  // GETVERSION (Firmware-Version, z.B. "1.3.0" — siehe Version.h)
  // ------------------------------------------------------------------------
  if (cmd == "GETVERSION") {
    if (shouldReply) sendAck(f.master, "GETVERSION", FW_VERSION_STRING);
    return;
  }

  // ------------------------------------------------------------------------
  // SoftAP-Web-UI: GETWLAN / SETWLAN (nicht persistent, nach Reboot aus)
  // ------------------------------------------------------------------------
  if (cmd == "GETWLAN") {
    const bool on = _cfg.wlanActive ? *_cfg.wlanActive : false;
    if (shouldReply) sendAck(f.master, "GETWLAN", on ? "1" : "0");
    return;
  }

  // ------------------------------------------------------------------------
  // GETSRVJOG / SETSRVJOG (Service-JOG: ohne Ref/Stall, nicht persistent)
  // ------------------------------------------------------------------------
  if (cmd == "GETSRVJOG") {
    const bool on = (_cfg.serviceJog) ? *_cfg.serviceJog : false;
    if (shouldReply) sendAck(f.master, "GETSRVJOG", on ? "1" : "0");
    return;
  }

  if (cmd == "SETSRVJOG") {
    if (!_cfg.serviceJog) {
      if (shouldReply) sendNak(f.master, "SETSRVJOG", "NOHW");
      return;
    }
    *_cfg.serviceJog = parseBoolParam(f.params);
    if (!*_cfg.serviceJog && _motion) {
      _motion->commandJogStop(nowMs);
      _jogActive = false;
      _jogDir = 0;
    }
    if (shouldReply) sendAck(f.master, "SETSRVJOG", "1");
    serialEventState("SETSRVJOG");
    return;
  }

  // ------------------------------------------------------------------------
  // GETSETUP / SETSETUP (Inbetriebnahme: JOG ohne Amin/Amax, auch negativ)
  // ------------------------------------------------------------------------
  // Nicht persistent. SETSETUP:1 = Service aktiv, SETSETUP:0 = beendet.
  // Zusaetzlich: JOG ohne Ref, Stall aus, GETPOSDG zeigt Rohwinkel.
  if (cmd == "GETSETUP") {
    const bool on = (_cfg.setupMode) ? *_cfg.setupMode : false;
    if (shouldReply) sendAck(f.master, "GETSETUP", on ? "1" : "0");
    return;
  }

  if (cmd == "SETSETUP") {
    if (!_cfg.setupMode) {
      if (shouldReply) sendNak(f.master, "SETSETUP", "NOHW");
      return;
    }
    const bool on = parseBoolParam(f.params);
    *_cfg.setupMode = on;
    if (!on && _motion) {
      _motion->commandJogStop(nowMs);
      _jogActive = false;
      _jogDir = 0;
    }
    if (shouldReply) sendAck(f.master, "SETSETUP", on ? "1" : "0");
    serialEventState("SETSETUP");
    return;
  }

  if (cmd == "SETWLAN") {
    const uint32_t v = parseU32Param(f.params);
    if (!(v == 0 || v == 1)) {
      if (shouldReply) sendNak(f.master, "SETWLAN", "PARAM");
      return;
    }
    if (_cfg.wlanWanted) {
      *_cfg.wlanWanted = (v != 0);
    }
    if (shouldReply) sendAck(f.master, "SETWLAN", "1");
    serialEventState("SETWLAN");
    return;
  }

  // ------------------------------------------------------------------------
  // GETHOMING (Homing laeuft gerade — 1 waehrend SETREF-Prozess, sonst 0)
  // ------------------------------------------------------------------------
  if (cmd == "GETHOMING") {
    if (isAbsoluteEncType(_cfg)) {
      if (shouldReply) sendAck(f.master, "GETHOMING", "0");
      return;
    }
    if (shouldReply) sendAck(f.master, "GETHOMING", _homing->isActive() ? "1" : "0");
    return;
  }

  // ------------------------------------------------------------------------
  // GETMOVE (Rotor bewegt sich gerade — Positionsfahrt, JOG oder Homing)
  // ------------------------------------------------------------------------
  if (cmd == "GETMOVE") {
    const bool moving =
        (_motion && _motion->isMotionActive()) ||
        (_homing && _homing->isActive());
    if (shouldReply) sendAck(f.master, "GETMOVE", moving ? "1" : "0");
    return;
  }

  // ------------------------------------------------------------------------
  // GETPOSDG (Keepalive + Positionsrueckmeldung)
  // ------------------------------------------------------------------------
  if (cmd == "GETPOSDG") {

    int32_t curDeg01 = 0;
    if (!_motion->getCurrentPositionDeg01(curDeg01)) {
      if (shouldReply) sendNak(f.master, "GETPOSDG", "NOPOS");
      return;
    }

    // Feinjustage: Master sieht physisch + DGCAL
    if (shouldReply) sendAck(f.master, "GETPOSDG", formatDeg01ToString(toCalDeg01(_cfg, curDeg01)));
    return;
  }

  // ------------------------------------------------------------------------
  // GETIS (Strommesswert, automatisch Kanal waehlen)
  // ------------------------------------------------------------------------
  // Liefert genau EINEN Wert (mV) NACH Offset-Abzug.
  // Kanalwahl:
  //   - positive Bewegung (PWM > 0)  -> IS1
  //   - negative Bewegung (PWM < 0)  -> IS2
  //   - Stillstand (PWM == 0)        -> letzter Nicht-Null-Richtung (Fallback), sonst IS1
  //
  // Hintergrund:
  // - Beim BTN8982 ist der Strommess-Ausgang je nach Stromflussrichtung auf IS1 oder IS2 aktiv.
  // - Der Master soll IMMER nur den aktuell relevanten Wert bekommen.
  // - Wir ziehen hier bewusst den konfigurierten Offset ab (AutoOffset + Trim), damit
  //   der Master keine Rohwerte interpretieren muss.
  // ------------------------------------------------------------------------
  if (cmd == "GETIS") {
    if (!_board || !_safety) {
      if (shouldReply) sendNak(f.master, "GETIS", "NOHW");
      return;
    }

    const SafetyConfig sc = _safety->getConfig();
    const uint32_t adc1 = _board->readIs1mV();
    const uint32_t off1 = sc.isOffset1Mv;
    uint32_t is1 = (adc1 > off1) ? (adc1 - off1) : 0;

    uint32_t val = 0;
    if (sc.hwVariant == HW_DRV8701) {
      // SO -> mA: (mV-Offset)*5 bei Shunt 0,01 Ohm / Gain 20
      val = is1 * 5u;
    } else {
      // Richtung aus der zuletzt von Safety freigegebenen PWM ableiten
      int8_t dir = _safety->getLastOutputDutySign();
      if (dir == 0) dir = _safety->getLastOutputDutySignNonZero();

      const uint32_t adc2 = _board->readIs2mV();
      const uint32_t off2 = sc.isOffset2Mv;
      uint32_t is2 = (adc2 > off2) ? (adc2 - off2) : 0;
      val = (dir < 0) ? is2 : is1; // mV
    }

    if (shouldReply) sendAck(f.master, "GETIS", String(val));
    return;
  }

  // ------------------------------------------------------------------------
  // GETHWVAR — 1=BTN8982, 2=DRV8701E
  // ------------------------------------------------------------------------
  if (cmd == "GETHWVAR") {
    if (!_board) {
      if (shouldReply) sendNak(f.master, "GETHWVAR", "NOHW");
      return;
    }
    if (shouldReply) sendAck(f.master, "GETHWVAR", String((int)_board->getHwVariant()));
    return;
  }

  // ------------------------------------------------------------------------
  // GETDRVSTAT — nFAULT;SNSOUT als 0/1 (1=aktiv). Nur DRV.
  // ------------------------------------------------------------------------
  if (cmd == "GETDRVSTAT") {
    if (!_board) {
      if (shouldReply) sendNak(f.master, "GETDRVSTAT", "NOHW");
      return;
    }
    if (_board->getHwVariant() != HW_DRV8701) {
      if (shouldReply) sendNak(f.master, "GETDRVSTAT", "NOTDRV");
      return;
    }
    const int nFault = _board->readDrvFault() ? 1 : 0;
    const int snsOut = _board->readDrvCurrentLimit() ? 1 : 0;
    if (shouldReply) {
      sendAck(f.master, "GETDRVSTAT", String(nFault) + ";" + String(snsOut));
    }
    return;
  }

  // ------------------------------------------------------------------------

  // ------------------------------------------------------------------------
  // GETTEMPA / GETTEMPM (Temperaturen in GradC)
  // ------------------------------------------------------------------------
  // Liefert die zuletzt gemessene Temperatur (DS18B20) in GradC.
  // - GETTEMPA: Umgebung
  // - GETTEMPM: Motor
  //
  // Format:
  //   #<DEV>:<MASTER>:ACK_GETTEMPA:<TEMP_C>:<CS>$
  //   #<DEV>:<MASTER>:ACK_GETTEMPM:<TEMP_C>:<CS>$
  //
  // Hinweis:
  // - Wenn der Motor-Sensor deaktiviert ist, liefert GETTEMPM immer 0.
  // ------------------------------------------------------------------------
  if (cmd == "GETTEMPA") {
    if (!_temps || !_rs485) {
      if (shouldReply) sendNak(f.master, "GETTEMPA", "NOTEMP");
      return;
    }

    const int32_t tScaled = _temps->getAmbientScaled100();
    if (shouldReply) sendAck(f.master, "GETTEMPA", _rs485->formatScaled100(tScaled));
    return;
  }

  if (cmd == "GETTEMPM") {
    if (!_temps || !_rs485) {
      if (shouldReply) sendNak(f.master, "GETTEMPM", "NOTEMP");
      return;
    }

    const int32_t tScaled = _temps->getMotorScaled100();
    if (shouldReply) sendAck(f.master, "GETTEMPM", _rs485->formatScaled100(tScaled));
    return;
  }


  // ------------------------------------------------------------------------
  // GETSWAPTMP / SETSWAPTEMP (Temperatur-Sensoren tauschen)
  // ------------------------------------------------------------------------
  // Motivation:
  // - DS18B20 werden am OneWire-Bus nicht immer in gleicher Reihenfolge gefunden.
  // - Je nach verbauten Sensoren kann "Device 0" mal der Motor- und mal der
  //   Umgebungs-Sensor sein.
  //
  // Loesung:
  // - Ein persistenter Swap-Schalter tauscht die logische Zuordnung:
  //   * Swap=0: Umgebung=Device0, Motor=Device1
  //   * Swap=1: Umgebung=Device1, Motor=Device0
  //
  // Wichtig:
  // - Die Limits/Warnungen (twa/twm) bleiben *logisch* gleich.
  //   Durch Swap landen sie am richtigen physikalischen Sensor.
  //
  // Format:
  //   #<DEV>:<MASTER>:ACK_GETSWAPTMP:<0|1>:<CS>$
  //   #<DEV>:<MASTER>:ACK_SETSWAPTEMP:1:<CS>$
  //
  // Speicherung:
  //   Preferences Key: "tsw" (bool)
  // ------------------------------------------------------------------------
  if (cmd == "GETSWAPTMP") {
    const bool v = (_cfg.tempSwapSensors) ? *_cfg.tempSwapSensors : false;
    if (shouldReply) sendAck(f.master, "GETSWAPTMP", v ? "1" : "0");
    return;
  }

  if (cmd == "SETSWAPTEMP") {
    const bool v = parseBoolParam(f.params);

    // Persistenter Wert aktualisieren
    persistPutBool("tsw", _cfg.tempSwapSensors, v);

    // Sofort anwenden (damit GETTEMPA/GETTEMPM und Warnungen direkt passen)
    if (_temps) {
      _temps->setSwapTemp(v);
    }

    if (shouldReply) sendAck(f.master, "SETSWAPTEMP", "1");
    serialEventState("SETSWAPTEMP");
    return;
  }

  // ------------------------------------------------------------------------
  // GETANEMO (Windgeschwindigkeit, km/h)
  // ------------------------------------------------------------------------
  // ALT: analog 0..2V an IO9.
  // NEU: RS485 Wind-/Richtungssensor (Modbus) via HalBoard Cache.
  // Rueckgabe bleibt kompatibel: km/h mit 1 Nachkommastelle (Komma).
  // Offset (km/h) wird wie frueher in Preferences (Key: "ano") gespeichert.
  // ------------------------------------------------------------------------
  if (cmd == "GETANEMO") {
    if (!_board) {
      if (shouldReply) sendNak(f.master, "GETANEMO", "NOHW");
      return;
    }

    // Wenn der Wind-/Richtungssensor deaktiviert ist, liefern wir immer 0
    // (und vermeiden jede Abfrage ueber RS485/Modbus).
    if (_board && !_board->getWindEnable()) {
      if (shouldReply) sendAck(f.master, "GETANEMO", formatFloatComma(0.0f, 1));
      return;
    }

    float kmh = 0.0f;
    if (!_board->getWindSpeedKmh(kmh)) {
      if (shouldReply) sendNak(f.master, "GETANEMO", "NOWIND");
      return;
    }

    // Safety-Clamp (nur um offensichtliche Ausreisser zu begrenzen)
    if (!std::isfinite(kmh)) kmh = 0.0f;
    if (kmh < 0.0f) kmh = 0.0f;
    if (kmh > 250.0f) kmh = 250.0f;

    if (shouldReply) sendAck(f.master, "GETANEMO", formatFloatComma(kmh, 1));
    return;
  }


  // ------------------------------------------------------------------------
  // GETBEAUFORT (Windstaerke in Beaufort 0..12)
  // ------------------------------------------------------------------------
  if (cmd == "GETBEAUFORT") {
    if (!_board) {
      if (shouldReply) sendNak(f.master, "GETBEAUFORT", "NOHW");
      return;
    }

    if (_board && !_board->getWindEnable()) {
      if (shouldReply) sendAck(f.master, "GETBEAUFORT", "0");
      return;
    }

    uint8_t bft = 0;
    if (!_board->getWindBeaufort(bft)) {
      if (shouldReply) sendNak(f.master, "GETBEAUFORT", "NOWIND");
      return;
    }

    char tmp[8];
    snprintf(tmp, sizeof(tmp), "%u", (unsigned)bft);
    if (shouldReply) sendAck(f.master, "GETBEAUFORT", tmp);
    return;
  }
  // ------------------------------------------------------------------------
  // SETANEMO (Offset in km/h setzen)
  // ------------------------------------------------------------------------
  // Parameter: +/- Offset in km/h, mit 1 Nachkommastelle (z.B. -1,5).
  // Wird in Preferences gespeichert (Key: "ano").
  // ------------------------------------------------------------------------
  if (cmd == "SETANEMOOF") {
    float v = parseFloatParam(f.params);

    // Auf 0.1 km/h quantisieren (damit Speicherung stabil bleibt)
    v = roundf(v * 10.0f) / 10.0f;

    // Sinnvolle Begrenzung, damit man keinen Unsinn speichert
    if (v < -200.0f) v = -200.0f;
    if (v > 200.0f)  v = 200.0f;

    persistPutFloat("ano", _cfg.anemoOffsetKmh, v);

    // Sofort in den Wind-Sensor uebernehmen
    if (_board) {
      _board->setWindSpeedOffsetKmh(v);
    }

    if (shouldReply) sendAck(f.master, "SETANEMOOF", "1");
    serialEventState("SETANEMOOF");
    return;
  }

  // ------------------------------------------------------------------------
  // GETANEMOOF (Offset der Windgeschwindigkeit in km/h lesen)
  // ------------------------------------------------------------------------
  // Rueckgabe: Offset in km/h mit 1 Nachkommastelle (Komma), z.B. -1,5
  // Der Wert wurde via SETANEMO im NVS (Key: "ano") gespeichert
  // und liegt zur Laufzeit in _cfg.anemoOffsetKmh.
  // ------------------------------------------------------------------------
  if (cmd == "GETANEMOOF") {
    const float v = (_cfg.anemoOffsetKmh) ? *_cfg.anemoOffsetKmh : 0.0f;
    if (shouldReply) sendAck(f.master, "GETANEMOOF", formatFloatComma(v, 1));
    return;
  }

  // ------------------------------------------------------------------------
  // WINDDIR (Windrichtung in Grad)
  // ------------------------------------------------------------------------
  // Rueckgabe: Grad mit 1 Nachkommastelle (Komma), Bereich 0..359,9
  // ------------------------------------------------------------------------
  if (cmd == "GETWINDDIR") {
    if (!_board) {
      if (shouldReply) sendNak(f.master, "WINDDIR", "NOHW");
      return;
    }

    // Wenn deaktiviert: immer 0 liefern.
    if (_board && !_board->getWindEnable()) {
      if (shouldReply) sendAck(f.master, "WINDDIR", formatFloatComma(0.0f, 1));
      return;
    }

    float deg = 0.0f;
    if (!_board->getWindDirDeg(deg)) {
      if (shouldReply) sendNak(f.master, "WINDDIR", "NOWIND");
      return;
    }

    // Normalisieren (nur zur Sicherheit)
    while (deg < 0.0f) deg += 360.0f;
    while (deg >= 360.0f) deg -= 360.0f;

    if (shouldReply) sendAck(f.master, "WINDDIR", formatFloatComma(deg, 1));
    return;
  }

  // ------------------------------------------------------------------------
  // SETWINDDIROF (Richtungs-Offset in Grad setzen)
  // ------------------------------------------------------------------------
  // Parameter: +/- Offset in Grad (z.B. -12,3).
  // Wird in Preferences gespeichert (Key: "wdo") und sofort angewendet.
  // ------------------------------------------------------------------------
  if (cmd == "SETWINDDIROF") {
    float v = parseFloatParam(f.params);

    // Auf 0.1 Grad quantisieren
    v = roundf(v * 10.0f) / 10.0f;

    // Sinnvolle Begrenzung
    if (v < -360.0f) v = -360.0f;
    if (v >  360.0f) v =  360.0f;

    persistPutFloat("wdo", _cfg.windDirOffsetDeg, v);

    // Sofort anwenden
    if (_board) {
      _board->setWindDirOffsetDeg(v);
    }

    if (shouldReply) sendAck(f.master, "SETWINDDIROF", "1");
    serialEventState("SETWINDDIROF");
    return;
  }

  // ------------------------------------------------------------------------
  // GETWINDDIROF (Richtungs-Offset in Grad lesen)
  // ------------------------------------------------------------------------
  // Rueckgabe: Offset in Grad mit 1 Nachkommastelle (Komma), z.B. -12,3
  // Der Wert wurde via SETWINDDIROF im NVS (Key: "wdo") gespeichert
  // und liegt zur Laufzeit in _cfg.windDirOffsetDeg.
  // ------------------------------------------------------------------------
  if (cmd == "GETWINDDIROF") {
    const float v = (_cfg.windDirOffsetDeg) ? *_cfg.windDirOffsetDeg : 0.0f;
    if (shouldReply) sendAck(f.master, "GETWINDDIROF", formatFloatComma(v, 1));
    return;
  }

  // ------------------------------------------------------------------------
  // Antennen-Versatz 1..3 (nur persistent speichern / bereitstellen)
  // ------------------------------------------------------------------------
  if (cmd == "GETANTOFF1") {
    const float v = (_cfg.antOffset1Deg) ? *_cfg.antOffset1Deg : 0.0f;
    if (shouldReply) sendAck(f.master, "GETANTOFF1", formatFloatComma(v, 1));
    return;
  }
  if (cmd == "SETANTOFF1") {
    float v = parseFloatParam(f.params);
    if (!std::isfinite(v)) v = 0.0f;
    if (v < 0.0f) v = 0.0f;
    if (v > 360.0f) v = 360.0f;
    v = roundf(v * 10.0f) / 10.0f;
    persistPutFloat("ao1", _cfg.antOffset1Deg, v);
    if (shouldReply) sendAck(f.master, "SETANTOFF1", "1");
    serialEventState("SETANTOFF1");
    return;
  }

  if (cmd == "GETANTOFF2") {
    const float v = (_cfg.antOffset2Deg) ? *_cfg.antOffset2Deg : 0.0f;
    if (shouldReply) sendAck(f.master, "GETANTOFF2", formatFloatComma(v, 1));
    return;
  }
  if (cmd == "SETANTOFF2") {
    float v = parseFloatParam(f.params);
    if (!std::isfinite(v)) v = 0.0f;
    if (v < 0.0f) v = 0.0f;
    if (v > 360.0f) v = 360.0f;
    v = roundf(v * 10.0f) / 10.0f;
    persistPutFloat("ao2", _cfg.antOffset2Deg, v);
    if (shouldReply) sendAck(f.master, "SETANTOFF2", "1");
    serialEventState("SETANTOFF2");
    return;
  }

  if (cmd == "GETANTOFF3") {
    const float v = (_cfg.antOffset3Deg) ? *_cfg.antOffset3Deg : 0.0f;
    if (shouldReply) sendAck(f.master, "GETANTOFF3", formatFloatComma(v, 1));
    return;
  }
  if (cmd == "SETANTOFF3") {
    float v = parseFloatParam(f.params);
    if (!std::isfinite(v)) v = 0.0f;
    if (v < 0.0f) v = 0.0f;
    if (v > 360.0f) v = 360.0f;
    v = roundf(v * 10.0f) / 10.0f;
    persistPutFloat("ao3", _cfg.antOffset3Deg, v);
    if (shouldReply) sendAck(f.master, "SETANTOFF3", "1");
    serialEventState("SETANTOFF3");
    return;
  }

  // ------------------------------------------------------------------------
  // Frei gespeicherte Winkel 1..3 (nur persistent speichern / bereitstellen)
  // ------------------------------------------------------------------------
  if (cmd == "GETANGLE1") {
    const float v = (_cfg.angle1Deg) ? *_cfg.angle1Deg : 0.0f;
    if (shouldReply) sendAck(f.master, "GETANGLE1", formatFloatComma(v, 1));
    return;
  }
  if (cmd == "SETANGLE1") {
    float v = parseFloatParam(f.params);
    if (!std::isfinite(v)) v = 0.0f;
    if (v < 0.0f) v = 0.0f;
    if (v > 360.0f) v = 360.0f;
    v = roundf(v * 10.0f) / 10.0f;
    persistPutFloat("ag1", _cfg.angle1Deg, v);
    if (shouldReply) sendAck(f.master, "SETANGLE1", "1");
    serialEventState("SETANGLE1");
    return;
  }

  if (cmd == "GETANGLE2") {
    const float v = (_cfg.angle2Deg) ? *_cfg.angle2Deg : 0.0f;
    if (shouldReply) sendAck(f.master, "GETANGLE2", formatFloatComma(v, 1));
    return;
  }
  if (cmd == "SETANGLE2") {
    float v = parseFloatParam(f.params);
    if (!std::isfinite(v)) v = 0.0f;
    if (v < 0.0f) v = 0.0f;
    if (v > 360.0f) v = 360.0f;
    v = roundf(v * 10.0f) / 10.0f;
    persistPutFloat("ag2", _cfg.angle2Deg, v);
    if (shouldReply) sendAck(f.master, "SETANGLE2", "1");
    serialEventState("SETANGLE2");
    return;
  }

  if (cmd == "GETANGLE3") {
    const float v = (_cfg.angle3Deg) ? *_cfg.angle3Deg : 0.0f;
    if (shouldReply) sendAck(f.master, "GETANGLE3", formatFloatComma(v, 1));
    return;
  }
  if (cmd == "SETANGLE3") {
    float v = parseFloatParam(f.params);
    if (!std::isfinite(v)) v = 0.0f;
    if (v < 0.0f) v = 0.0f;
    if (v > 360.0f) v = 360.0f;
    v = roundf(v * 10.0f) / 10.0f;
    persistPutFloat("ag3", _cfg.angle3Deg, v);
    if (shouldReply) sendAck(f.master, "SETANGLE3", "1");
    serialEventState("SETANGLE3");
    return;
  }

  // ------------------------------------------------------------------------
  // Antennen-Flags 1..3 (bool 0/1, nur persistent / fuer Master)
  // GETANTDP1-3 / SETANTDP1-3 — NVS Keys ad1, ad2, ad3
  // ------------------------------------------------------------------------
  if (cmd == "GETANTDP1") {
    const bool v = (_cfg.antDp1) ? *_cfg.antDp1 : false;
    if (shouldReply) sendAck(f.master, "GETANTDP1", v ? "1" : "0");
    return;
  }
  if (cmd == "SETANTDP1") {
    const bool v = parseBoolParam(f.params);
    persistPutBool("ad1", _cfg.antDp1, v);
    if (shouldReply) sendAck(f.master, "SETANTDP1", "1");
    serialEventState("SETANTDP1");
    return;
  }

  if (cmd == "GETANTDP2") {
    const bool v = (_cfg.antDp2) ? *_cfg.antDp2 : false;
    if (shouldReply) sendAck(f.master, "GETANTDP2", v ? "1" : "0");
    return;
  }
  if (cmd == "SETANTDP2") {
    const bool v = parseBoolParam(f.params);
    persistPutBool("ad2", _cfg.antDp2, v);
    if (shouldReply) sendAck(f.master, "SETANTDP2", "1");
    serialEventState("SETANTDP2");
    return;
  }

  if (cmd == "GETANTDP3") {
    const bool v = (_cfg.antDp3) ? *_cfg.antDp3 : false;
    if (shouldReply) sendAck(f.master, "GETANTDP3", v ? "1" : "0");
    return;
  }
  if (cmd == "SETANTDP3") {
    const bool v = parseBoolParam(f.params);
    persistPutBool("ad3", _cfg.antDp3, v);
    if (shouldReply) sendAck(f.master, "SETANTDP3", "1");
    serialEventState("SETANTDP3");
    return;
  }

  // ------------------------------------------------------------------------
  // GETMASTHEIGHT / SETMASTHEIGHT — Masthoehe in Metern (0..9999)
  // Nur Identifikation fuer den Controller; persistent (FRAM Runtime + NVS "mast").
  // Checksumme: (src+dst)*100 + hoehe*100
  // Beispiel Master=0 Slave=20 Hoehe=25: #0:20:SETMASTHEIGHT:25:45$
  // ------------------------------------------------------------------------
  if (cmd == "GETMASTHEIGHT") {
    float v = (_cfg.mastHeightM) ? *_cfg.mastHeightM : 0.0f;
    if (!(v == v) || v < 0.0f) v = 0.0f;
    if (v > 9999.0f) v = 9999.0f;
    if (shouldReply) sendAck(f.master, "GETMASTHEIGHT", formatFloatComma(v, 1));
    return;
  }
  if (cmd == "SETMASTHEIGHT") {
    if (!_cfg.mastHeightM) {
      if (shouldReply) sendNak(f.master, "SETMASTHEIGHT", "NOHW");
      return;
    }
    float v = parseFloatParam(f.params);
    if (!(v == v) || v < 0.0f || v > 9999.0f) {
      if (shouldReply) sendNak(f.master, "SETMASTHEIGHT", "BADVAL");
      return;
    }
    persistPutFloat("mast", _cfg.mastHeightM, v);
    if (shouldReply) sendAck(f.master, "SETMASTHEIGHT", "1");
    serialEventState("SETMASTHEIGHT");
    return;
  }

  // ------------------------------------------------------------------------
  // Antennen-Display-Werte 1..3 (uint32 0..99999, nur persistent)
  // GETANTDIS1-3 / SETANTDIS1-3 — NVS Keys di1, di2, di3
  // ------------------------------------------------------------------------
  if (cmd == "GETANTDIS1") {
    const uint32_t v = safeU32(_cfg.antDis1, 0);
    if (shouldReply) sendAck(f.master, "GETANTDIS1", String(v));
    return;
  }
  if (cmd == "SETANTDIS1") {
    uint32_t v = parseU32Param(f.params);
    if (v > 99999u) v = 99999u;
    persistPutU32("di1", _cfg.antDis1, v);
    if (shouldReply) sendAck(f.master, "SETANTDIS1", "1");
    serialEventState("SETANTDIS1");
    return;
  }

  if (cmd == "GETANTDIS2") {
    const uint32_t v = safeU32(_cfg.antDis2, 0);
    if (shouldReply) sendAck(f.master, "GETANTDIS2", String(v));
    return;
  }
  if (cmd == "SETANTDIS2") {
    uint32_t v = parseU32Param(f.params);
    if (v > 99999u) v = 99999u;
    persistPutU32("di2", _cfg.antDis2, v);
    if (shouldReply) sendAck(f.master, "SETANTDIS2", "1");
    serialEventState("SETANTDIS2");
    return;
  }

  if (cmd == "GETANTDIS3") {
    const uint32_t v = safeU32(_cfg.antDis3, 0);
    if (shouldReply) sendAck(f.master, "GETANTDIS3", String(v));
    return;
  }
  if (cmd == "SETANTDIS3") {
    uint32_t v = parseU32Param(f.params);
    if (v > 99999u) v = 99999u;
    persistPutU32("di3", _cfg.antDis3, v);
    if (shouldReply) sendAck(f.master, "SETANTDIS3", "1");
    serialEventState("SETANTDIS3");
    return;
  }

  // ------------------------------------------------------------------------
  // Antennennamen 1..3 (max. 9 Zeichen, nur persistent speichern / bereitstellen)
  // GETANTNAME1-3 / SETANTNAME1-3 — NVS Keys an1, an2, an3
  // ------------------------------------------------------------------------
  // Reine Identifikation fuer den Controller/Master (z.B. Anzeige "YAGI-20M").
  // Der Rotor selbst wertet diese Namen nicht aus.
  // ':' und ';' sind im RS485-Protokoll Trennzeichen und daher in Namen
  // nicht zulaessig; laenger als 9 Zeichen -> NAK BADLEN.
  if (cmd == "GETANTNAME1") {
    const String v = (_cfg.antName1) ? *_cfg.antName1 : String("");
    if (shouldReply) sendAck(f.master, "GETANTNAME1", v);
    return;
  }
  if (cmd == "SETANTNAME1") {
    String v = f.params;
    v.trim();
    if (v.length() > 9) {
      if (shouldReply) sendNak(f.master, "SETANTNAME1", "BADLEN");
      return;
    }
    if (v.indexOf(':') >= 0 || v.indexOf(';') >= 0) {
      if (shouldReply) sendNak(f.master, "SETANTNAME1", "BADVAL");
      return;
    }
    persistPutString("an1", _cfg.antName1, v);
    if (shouldReply) sendAck(f.master, "SETANTNAME1", v);
    serialEventState("SETANTNAME1");
    return;
  }

  if (cmd == "GETANTNAME2") {
    const String v = (_cfg.antName2) ? *_cfg.antName2 : String("");
    if (shouldReply) sendAck(f.master, "GETANTNAME2", v);
    return;
  }
  if (cmd == "SETANTNAME2") {
    String v = f.params;
    v.trim();
    if (v.length() > 9) {
      if (shouldReply) sendNak(f.master, "SETANTNAME2", "BADLEN");
      return;
    }
    if (v.indexOf(':') >= 0 || v.indexOf(';') >= 0) {
      if (shouldReply) sendNak(f.master, "SETANTNAME2", "BADVAL");
      return;
    }
    persistPutString("an2", _cfg.antName2, v);
    if (shouldReply) sendAck(f.master, "SETANTNAME2", v);
    serialEventState("SETANTNAME2");
    return;
  }

  if (cmd == "GETANTNAME3") {
    const String v = (_cfg.antName3) ? *_cfg.antName3 : String("");
    if (shouldReply) sendAck(f.master, "GETANTNAME3", v);
    return;
  }
  if (cmd == "SETANTNAME3") {
    String v = f.params;
    v.trim();
    if (v.length() > 9) {
      if (shouldReply) sendNak(f.master, "SETANTNAME3", "BADLEN");
      return;
    }
    if (v.indexOf(':') >= 0 || v.indexOf(';') >= 0) {
      if (shouldReply) sendNak(f.master, "SETANTNAME3", "BADVAL");
      return;
    }
    persistPutString("an3", _cfg.antName3, v);
    if (shouldReply) sendAck(f.master, "SETANTNAME3", v);
    serialEventState("SETANTNAME3");
    return;
  }

  // ------------------------------------------------------------------------
  // GETWINDENABLE / SETWINDENABLE (Wind-/Richtungssensor aktivieren)
  // ------------------------------------------------------------------------
  // 1 = Sensor wird gepollt, GETANEMO/GETWINDDIR liefern echte Werte
  // 0 = keine Abfragen, GETANEMO/GETWINDDIR liefern immer 0
  //
  // Speicherung:
  //   Preferences Key: "wen" (bool)
  // ------------------------------------------------------------------------
  if (cmd == "GETWINDENABLE") {
    if (isWindExcludedEncType(_cfg)) {
      if (shouldReply) sendAck(f.master, "GETWINDENABLE", "0");
      return;
    }
    const bool v = (_board) ? _board->getWindEnable() : ((_cfg.windEnable) ? *_cfg.windEnable : true);
    if (shouldReply) sendAck(f.master, "GETWINDENABLE", v ? "1" : "0");
    return;
  }

  if (cmd == "SETWINDENABLE") {
    if (isInclinoEncType(_cfg)) {
      if (shouldReply) sendNak(f.master, "SETWINDENABLE", "ENCTYPE");
      return;
    }
    if (isWindExcludedEncType(_cfg)) {
      if (shouldReply) sendNak(f.master, "SETWINDENABLE", "NOHW");
      return;
    }
    const bool v = parseBoolParam(f.params);

    // Persistenter Wert aktualisieren
    persistPutBool("wen", _cfg.windEnable, v);

    // Sofort anwenden
    if (_board) {
      _board->setWindEnable(v);
    }

    if (shouldReply) sendAck(f.master, "SETWINDENABLE", "1");
    serialEventState("SETWINDENABLE");
    return;
  }

  // ------------------------------------------------------------------------
  // GETTEMPAW / GETTEMPMW (Temperatur-Warnschwellen)
  // ------------------------------------------------------------------------
  // Liefert die aktuell eingestellte Warnschwelle in GradC.
  // <= 0 deaktiviert die jeweilige Warnung.
  // ------------------------------------------------------------------------
  if (cmd == "GETTEMPAW") {
    const float thr = (_cfg.tempWarnAmbientC) ? *_cfg.tempWarnAmbientC : 0.0f;
    if (shouldReply) sendAck(f.master, "GETTEMPAW", formatFloatComma(thr, 2));
    return;
  }

  if (cmd == "GETTEMPMW") {
    const float thr = (_cfg.tempWarnMotorC) ? *_cfg.tempWarnMotorC : 0.0f;
    if (shouldReply) sendAck(f.master, "GETTEMPMW", formatFloatComma(thr, 2));
    return;
  }

  // ------------------------------------------------------------------------
  // SETTEMPA / SETTEMPM (Temperatur-Warnschwellen setzen)
  // ------------------------------------------------------------------------
  // Speichert die Warnschwelle in Preferences.
  // ------------------------------------------------------------------------
  if (cmd == "SETTEMPA") {
    const float v = parseFloatParam(f.params);
    persistPutFloat("twa", _cfg.tempWarnAmbientC, v);
    if (shouldReply) sendAck(f.master, "SETTEMPA", "1");
    serialEventState("SETTEMPA");
    return;
  }

  if (cmd == "SETTEMPM") {
    const float v = parseFloatParam(f.params);
    persistPutFloat("twm", _cfg.tempWarnMotorC, v);
    if (shouldReply) sendAck(f.master, "SETTEMPM", "1");
    serialEventState("SETTEMPM");
    return;
  }

  // ------------------------------------------------------------------------
  // Kaelte-Kompensation (Reibung darf bei niedriger Temperatur hoeher sein)
  // ------------------------------------------------------------------------
  // SETCOLDT: Temperaturgrenze (GradC)
  // SETCOLDP: zusaetzlich erlaubte Reibung in Prozent
  // ------------------------------------------------------------------------
  if (cmd == "GETCOLDT") {
    const float v = (_cfg.coldTempDegC) ? *_cfg.coldTempDegC : 5.0f;
    if (shouldReply) sendAck(f.master, "GETCOLDT", formatFloatComma(v, 2));
    return;
  }

  if (cmd == "SETCOLDT") {
    const float v = parseFloatParam(f.params);
    persistPutFloat("cth", _cfg.coldTempDegC, v);
    if (shouldReply) sendAck(f.master, "SETCOLDT", "1");
    serialEventState("SETCOLDT");
    return;
  }

  if (cmd == "GETCOLDP") {
    const float v = (_cfg.coldExtraDragPct) ? *_cfg.coldExtraDragPct : 10.0f;
    if (shouldReply) sendAck(f.master, "GETCOLDP", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "SETCOLDP") {
    const float v = parseFloatParam(f.params);
    persistPutFloat("cpx", _cfg.coldExtraDragPct, v);
    if (shouldReply) sendAck(f.master, "SETCOLDP", "1");
    serialEventState("SETCOLDP");
    return;
  }

  // ------------------------------------------------------------------------
  // Statistiken/Schwellwerte fuer LoadMonitor (wie Etappe2: ramp/cal/acc/smm)
  // ------------------------------------------------------------------------
  if (cmd == "GETCALIGNDG") {
    const float v = (_cfg.calIgnoreRampDeg) ? *_cfg.calIgnoreRampDeg : 10.0f;
    if (shouldReply) sendAck(f.master, "GETCALIGNDG", formatFloatComma(v, 2));
    return;
  }

  if (cmd == "SETCALIGNDG") {
    const float v = parseFloatParam(f.params);
    persistPutFloat("cig", _cfg.calIgnoreRampDeg, v);
    if (shouldReply) sendAck(f.master, "SETCALIGNDG", "1");
    serialEventState("SETCALIGNDG");
    return;
  }

  if (cmd == "GETSTATMINDG") {
    const float v = (_cfg.statMinMoveDeg) ? *_cfg.statMinMoveDeg : 5.0f;
    if (shouldReply) sendAck(f.master, "GETSTATMINDG", formatFloatComma(v, 2));
    return;
  }

  if (cmd == "SETSTATMINDG") {
    const float v = parseFloatParam(f.params);
    persistPutFloat("smm", _cfg.statMinMoveDeg, v);
    if (shouldReply) sendAck(f.master, "SETSTATMINDG", "1");
    serialEventState("SETSTATMINDG");
    return;
  }

  if (cmd == "GETRAPDG") {
    const float v = (_cfg.accIgnoreRampDeg) ? *_cfg.accIgnoreRampDeg : 5.0f;
    if (shouldReply) sendAck(f.master, "GETRAPDG", formatFloatComma(v, 2));
    return;
  }

  if (cmd == "SETRAPDG") {
    float v = parseFloatParam(f.params);
    if (v < 0.0f) v = 0.0f;
    persistPutFloat("rap", _cfg.accIgnoreRampDeg, v);
    if (shouldReply) sendAck(f.master, "SETRAPDG", "1");
    serialEventState("SETRAPDG");
    return;
  }

  if (cmd == "GETDRAG") {
    const float v = (_cfg.dragWarnPct) ? *_cfg.dragWarnPct : 25.0f;
    if (shouldReply) sendAck(f.master, "GETDRAG", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "SETDRAG") {
    const float v = parseFloatParam(f.params);
    persistPutFloat("drw", _cfg.dragWarnPct, v);
    if (shouldReply) sendAck(f.master, "SETDRAG", "1");
    serialEventState("SETDRAG");
    return;
  }

  if (cmd == "GETDRAGBINS") {
    const float v = (_cfg.dragWarnBinsPct) ? *_cfg.dragWarnBinsPct : 30.0f;
    if (shouldReply) sendAck(f.master, "GETDRAGBINS", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "SETDRAGBINS") {
    const float v = parseFloatParam(f.params);
    persistPutFloat("drb", _cfg.dragWarnBinsPct, v);
    if (shouldReply) sendAck(f.master, "SETDRAGBINS", "1");
    serialEventState("SETDRAGBINS");
    return;
  }

  if (cmd == "GETDRAGPERSIST") {
    const uint8_t v = (_cfg.dragPersistMoves) ? *_cfg.dragPersistMoves : 3;
    if (shouldReply) sendAck(f.master, "GETDRAGPERSIST", String(v));
    return;
  }

  if (cmd == "SETDRAGPERSIST") {
    const uint8_t v = parseU8Param(f.params);
    persistPutU8("drn", _cfg.dragPersistMoves, v);
    if (shouldReply) sendAck(f.master, "SETDRAGPERSIST", "1");
    serialEventState("SETDRAGPERSIST");
    return;
  }

  if (cmd == "GETWINDPEAK") {
    const float v = (_cfg.windPeakPct) ? *_cfg.windPeakPct : 60.0f;
    if (shouldReply) sendAck(f.master, "GETWINDPEAK", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "SETWINDPEAK") {
    const float v = parseFloatParam(f.params);
    persistPutFloat("wpk", _cfg.windPeakPct, v);
    if (shouldReply) sendAck(f.master, "SETWINDPEAK", "1");
    serialEventState("SETWINDPEAK");
    return;
  }

  if (cmd == "GETWINDCOH") {
    const float v = (_cfg.windCoherenceMin) ? *_cfg.windCoherenceMin : 55.0f;
    if (shouldReply) sendAck(f.master, "GETWINDCOH", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "SETWINDCOH") {
    const float v = parseFloatParam(f.params);
    persistPutFloat("wco", _cfg.windCoherenceMin, v);
    if (shouldReply) sendAck(f.master, "SETWINDCOH", "1");
    serialEventState("SETWINDCOH");
    return;
  }

  // ------------------------------------------------------------------------
  // GETCALVALID (Baseline vorhanden?)
  // ------------------------------------------------------------------------
  if (cmd == "GETCALVALID") {
    uint8_t v = 0;
    if (_loadMon && _loadMon->hasCalibration()) v = 1;
    if (shouldReply) sendAck(f.master, "GETCALVALID", String(v));
    return;
  }

  // ------------------------------------------------------------------------
  // GETCALPWM1-3 / SETCALPWM1-3 (Ziel-PWM der 3 automatischen Kalibrierstufen)
  // ------------------------------------------------------------------------
  // Stellt die PWM-Werte ein, mit denen SETCAL seine 3 automatischen
  // Kalibrierfahrten durchfuehrt (Default 45% / 75% / 100%, siehe SETCAL).
  // Muessen aufsteigend bleiben (Stufe1 < Stufe2 < Stufe3, Mindestabstand
  // 5%), sonst funktioniert die PWM-Interpolation der Baseline nicht mehr
  // sinnvoll -> wird bei jedem SETCALPWMx gegen die jeweiligen Nachbarstufen
  // geprueft (NAK ...:ORDER bei Verstoss).
  // Wertebereich: 1,0 .. 100,0 %. Persistent (NVS cpw1/cpw2/cpw3).
  // Waehrend einer laufenden Kalibrierfahrt (SETCAL) nicht aenderbar
  // (NAK ...:BUSY_CAL), da die Firmware die Stufen dann selbst durchfaehrt.
  // ------------------------------------------------------------------------
  if (cmd == "GETCALPWM1") {
    const float v = (_cfg.calStagePwm1) ? *_cfg.calStagePwm1 : 45.0f;
    if (shouldReply) sendAck(f.master, "GETCALPWM1", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "GETCALPWM2") {
    const float v = (_cfg.calStagePwm2) ? *_cfg.calStagePwm2 : 75.0f;
    if (shouldReply) sendAck(f.master, "GETCALPWM2", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "GETCALPWM3") {
    const float v = (_cfg.calStagePwm3) ? *_cfg.calStagePwm3 : 100.0f;
    if (shouldReply) sendAck(f.master, "GETCALPWM3", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "SETCALPWM1") {
    if (_loadMon && _loadMon->isCalibrationRunning()) {
      if (shouldReply) sendNak(f.master, "SETCALPWM1", "BUSY_CAL");
      return;
    }

    float v = parseFloatParam(f.params);
    if (v < 1.0f) v = 1.0f;
    if (v > 100.0f) v = 100.0f;

    const float s2 = (_cfg.calStagePwm2) ? *_cfg.calStagePwm2 : 75.0f;
    if (v > (s2 - 5.0f)) {
      if (shouldReply) sendNak(f.master, "SETCALPWM1", "ORDER");
      return;
    }

    persistPutFloat("cpw1", _cfg.calStagePwm1, v);
    if (shouldReply) sendAck(f.master, "SETCALPWM1", formatFloatComma(v, 1));
    serialEventState("SETCALPWM1");
    return;
  }

  if (cmd == "SETCALPWM2") {
    if (_loadMon && _loadMon->isCalibrationRunning()) {
      if (shouldReply) sendNak(f.master, "SETCALPWM2", "BUSY_CAL");
      return;
    }

    float v = parseFloatParam(f.params);
    if (v < 1.0f) v = 1.0f;
    if (v > 100.0f) v = 100.0f;

    const float s1 = (_cfg.calStagePwm1) ? *_cfg.calStagePwm1 : 45.0f;
    const float s3 = (_cfg.calStagePwm3) ? *_cfg.calStagePwm3 : 100.0f;
    if (v < (s1 + 5.0f) || v > (s3 - 5.0f)) {
      if (shouldReply) sendNak(f.master, "SETCALPWM2", "ORDER");
      return;
    }

    persistPutFloat("cpw2", _cfg.calStagePwm2, v);
    if (shouldReply) sendAck(f.master, "SETCALPWM2", formatFloatComma(v, 1));
    serialEventState("SETCALPWM2");
    return;
  }

  if (cmd == "SETCALPWM3") {
    if (_loadMon && _loadMon->isCalibrationRunning()) {
      if (shouldReply) sendNak(f.master, "SETCALPWM3", "BUSY_CAL");
      return;
    }

    float v = parseFloatParam(f.params);
    if (v < 1.0f) v = 1.0f;
    if (v > 100.0f) v = 100.0f;

    const float s2 = (_cfg.calStagePwm2) ? *_cfg.calStagePwm2 : 75.0f;
    if (v < (s2 + 5.0f)) {
      if (shouldReply) sendNak(f.master, "SETCALPWM3", "ORDER");
      return;
    }

    persistPutFloat("cpw3", _cfg.calStagePwm3, v);
    if (shouldReply) sendAck(f.master, "SETCALPWM3", formatFloatComma(v, 1));
    serialEventState("SETCALPWM3");
    return;
  }

  // ------------------------------------------------------------------------
  // SETCAL (Kalibrierfahrt starten)
  // ------------------------------------------------------------------------
  // Fuehrt automatisch 3 komplette Kalibrierfahrten (je 0 -> 360 -> 0) bei
  // 3 verschiedenen PWM-Stufen durch (einstellbar per SETCALPWM1-3, Default
  // 45% / 75% / 100%). Dabei werden je Stufe geglaettete Stromwerte
  // pro Winkel-Bin (72) gespeichert.
  //
  // Die Anfahrt auf Position 0 ("Endschalter"/Referenz) am Anfang jeder
  // SETCAL-Fahrt erfolgt immer mit voller PWM (100%) - das ist nur eine
  // Positionierfahrt (keine Messfahrt) und soll daher zuegig gehen. Erst
  // danach wird auf die (ggf. deutlich langsamere) Ziel-PWM der jeweiligen
  // Kalibrierstufe gewechselt, bevor die eigentliche Messfahrt beginnt.
  //
  // Hintergrund: Der gemessene Motorstrom ist nicht PWM-unabhaengig - bei
  // gleicher mechanischer Last zieht der Motor bei kleinerer PWM (SETPWM/
  // SETMAXPWM) weniger Strom. Mit nur einer Baseline wuerde Betrieb bei
  // abweichender PWM faelschlich SW_DRAG_INCREASE/SW_DRAG_DECREASE ausloesen.
  // Die 3 Stufen erlauben eine PWM-abhaengige Interpolation der Baseline zur
  // Laufzeit (siehe GETDELTABINS/getDeltaPct()).
  //
  // Waehrend SETCAL steuert die Firmware die Laufzeit-PWM (SETPWM/SETMAXPWM-
  // Sollwert) selbst - der Master sollte daher waehrend einer laufenden
  // Kalibrierung keine SETPWM/SETMAXPWM-Befehle senden (werden mit
  // NAK ...:BUSY_CAL abgewiesen). Nach Abschluss (oder ABORTCAL) wird der
  // zuvor aktive PWM-Sollwert automatisch wiederhergestellt.
  //
  // Da der Rotor i.d.R. nur einmal (oder nach einem Lastwechsel) kalibriert
  // werden muss, dauert SETCAL entsprechend laenger (3x Hin-/Rueckfahrt statt
  // 1x) - Fortschritt via GETCALSTATE (STATE;PROGRESS;STAGE).
  //
  // Voraussetzungen:
  // - REFF muss bereits gemacht sein.
  // - Keine Homing-Aktion aktiv.
  // - Keine Positionsfahrt aktiv.
  // ------------------------------------------------------------------------
  if (cmd == "SETCAL") {
    if (!_loadMon) {
      if (shouldReply) sendNak(f.master, "SETCAL", "NOLOAD");
      return;
    }

    if (!_homing || !isRotorReferencedLocal(_cfg, _homing)) {
      if (shouldReply) sendNak(f.master, "SETCAL", "NOREF");
      return;
    }

    if (_homing && _homing->isActive()) {
      if (shouldReply) sendNak(f.master, "SETCAL", "BUSY_HOME");
      return;
    }

    if (_motion && _motion->isPosActive()) {
      if (shouldReply) sendNak(f.master, "SETCAL", "BUSY_POS");
      return;
    }

    const bool ok = _loadMon->startCalibration(nowMs);
    if (shouldReply) {
      if (ok) sendAck(f.master, "SETCAL", "1");
      else    sendNak(f.master, "SETCAL", "BUSY");
    }

    serialEventState("SETCAL");
    return;
  }

  // ------------------------------------------------------------------------
  // ABORTCAL (Kalibrierfahrt abbrechen)
  // ------------------------------------------------------------------------
  if (cmd == "ABORTCAL") {
    if (!_loadMon) {
      if (shouldReply) sendNak(f.master, "ABORTCAL", "NOLOAD");
      return;
    }

    _loadMon->abortCalibration(nowMs);
    if (shouldReply) sendAck(f.master, "ABORTCAL", "1");
    serialEventState("ABORTCAL");
    return;
  }

  // ------------------------------------------------------------------------
  // DELCAL (gespeichertes Kalibrierprofil loeschen)
  // ------------------------------------------------------------------------
  if (cmd == "DELCAL") {
    if (!_loadMon) {
      if (shouldReply) sendNak(f.master, "DELCAL", "NOLOAD");
      return;
    }

    const bool ok = _loadMon->deleteCalibration();
    if (shouldReply) sendAck(f.master, "DELCAL", ok ? "1" : "0");
    serialEventState("DELCAL");
    return;
  }

  // ------------------------------------------------------------------------
  // CLRSTAT (laufende Statistik loeschen)
  // ------------------------------------------------------------------------
  if (cmd == "CLRSTAT") {
    if (!_loadMon) {
      if (shouldReply) sendNak(f.master, "CLRSTAT", "NOLOAD");
      return;
    }

    _loadMon->clearStats();
    if (shouldReply) sendAck(f.master, "CLRSTAT", "1");
    serialEventState("CLRSTAT");
    return;
  }

  if (cmd == "SETACCBINSRST") {
    if (!_loadMon) {
      if (shouldReply) sendNak(f.master, "SETACCBINSRST", "NOLOAD");
      return;
    }

    _loadMon->clearAccStats();
    if (shouldReply) sendAck(f.master, "SETACCBINSRST", "1");
    serialEventState("SETACCBINSRST");
    return;
  }

  // ------------------------------------------------------------------------
  // GETCALSTATE (Kalibrierstatus)
  // ------------------------------------------------------------------------
  // Antwort:
  //   #<DEV>:<MASTER>:ACK_GETCALSTATE:<STATE>;<PROGRESS>;<STAGE>:<CS>$
  //
  // STATE:
  //   0=IDLE, 1=RUNNING, 2=DONE, 3=ABORT, 4=ERROR
  // PROGRESS: 0..100 (ueber alle 3 PWM-Stufen hinweg)
  // STAGE: 0 = keine Stufe aktiv (IDLE/DONE/ABORT/ERROR)
  //        1..3 = aktuell laufende PWM-Kalibrierstufe (siehe SETCAL)
  // ------------------------------------------------------------------------
  if (cmd == "GETCALSTATE") {
    if (!_loadMon) {
      if (shouldReply) sendNak(f.master, "GETCALSTATE", "NOLOAD");
      return;
    }

    String payload;
    payload.reserve(32);
    payload += String(_loadMon->getCalState());
    payload += ";";
    payload += String(_loadMon->getCalProgress());
    payload += ";";
    payload += String(_loadMon->getCalStageIdx());

    if (shouldReply) sendAck(f.master, "GETCALSTATE", payload);
    return;
  }

  // ------------------------------------------------------------------------
  // GETLOADSTAT (Summenstatistik)
  // ------------------------------------------------------------------------
  // Antwort:
  //   #<DEV>:<MASTER>:ACK_GETLOADSTAT:<MEAN_PCT>;<PEAKABS_PCT>;<COH_PCT>;<MOVES>:<CS>$
  // ------------------------------------------------------------------------
  if (cmd == "GETLOADSTAT") {
    if (!_loadMon) {
      if (shouldReply) sendNak(f.master, "GETLOADSTAT", "NOLOAD");
      return;
    }

    int16_t meanPct = 0;
    int16_t peakAbsPct = 0;
    int16_t cohPct = 0;
    uint16_t movesUsed = 0;

    _loadMon->getLoadStat(meanPct, peakAbsPct, cohPct, movesUsed);

    String payload;
    payload.reserve(48);
    payload += String(meanPct);
    payload += ";";
    payload += String(peakAbsPct);
    payload += ";";
    payload += String(cohPct);
    payload += ";";
    payload += String(movesUsed);

    if (shouldReply) sendAck(f.master, "GETLOADSTAT", payload);
    return;
  }

  // ------------------------------------------------------------------------
  // GETWIND (Wind-Schaetzung)
  // ------------------------------------------------------------------------
  // Antwort:
  //   #<DEV>:<MASTER>:ACK_GETWIND:<WINDDIR_DEG>;<PEAKDEG>;<PEAKPCT>;<COH_PCT>:<CS>$
  // ------------------------------------------------------------------------
  if (cmd == "GETWIND") {
    if (!_loadMon) {
      if (shouldReply) sendNak(f.master, "GETWIND", "NOLOAD");
      return;
    }

    uint16_t windDirDeg = 0;
    uint16_t peakDeg = 0;
    int16_t peakPct = 0;
    uint16_t cohPct = 0;

    _loadMon->getWindInfo(windDirDeg, peakDeg, peakPct, cohPct);

    String payload;
    payload.reserve(48);
    payload += String(windDirDeg);
    payload += ";";
    payload += String(peakDeg);
    payload += ";";
    payload += String(peakPct);
    payload += ";";
    payload += String(cohPct);

    if (shouldReply) sendAck(f.master, "GETWIND", payload);
    return;
  }

  // ------------------------------------------------------------------------
  // GETCALBINS (Paging, 12 Werte pro Page, je PWM-Kalibrierstufe)
  // ------------------------------------------------------------------------
  // Request Params:
  //   <STAGE>;<DIR>;<START>;<COUNT>
  //     STAGE: 1..3 (siehe SETCAL / GETCALSTATE, Default 45%/75%/100% PWM)
  //     DIR: 1=CW(positiv/IS1)  2=CCW(negativ/IS2)
  //
  // Antwort:
  //   #<DEV>:<MASTER>:ACK_GETCALBINS:<STAGE>;<DIR>;<START>;<COUNT>;<V0>;...;<Vn>:<CS>$
  //
  // Werte: Strom in mV (unkalibrierte Rohwerte dieser einzelnen Stufe).
  // Hinweis: Die tatsaechlich fuer die Drag-Warnung verwendete, PWM-
  // interpolierte Baseline liefert GETDELTABINS (dort nicht stufenbezogen).
  // ------------------------------------------------------------------------
  if (cmd == "GETCALBINS") {
    if (!_loadMon) {
      if (shouldReply) sendNak(f.master, "GETCALBINS", "NOLOAD");
      return;
    }

    int32_t stage = 0;
    int32_t dir = 0;
    int32_t start = 0;
    int32_t count = 0;
    if (!parseSemiColon4I32Params(f.params, stage, dir, start, count)) {
      if (shouldReply) sendNak(f.master, "GETCALBINS", "PARAM");
      return;
    }

    if (!(stage == 1 || stage == 2 || stage == 3)) {
      if (shouldReply) sendNak(f.master, "GETCALBINS", "STAGE");
      return;
    }

    if (!(dir == 1 || dir == 2)) {
      if (shouldReply) sendNak(f.master, "GETCALBINS", "DIR");
      return;
    }

    if (start < 0) start = 0;
    if (start > (int32_t)(LOAD_BINS - 1)) start = (int32_t)(LOAD_BINS - 1);

    if (count < 1) count = 1;
    if (count > 12) count = 12;

    int32_t maxCount = (int32_t)LOAD_BINS - start;
    if (count > maxCount) count = maxCount;

    String payload;
    payload.reserve(24 + (uint32_t)count * 7);
    payload += (int)stage;
    payload += ";";
    payload += (int)dir;
    payload += ";";
    payload += (int)start;
    payload += ";";
    payload += (int)count;

    for (int32_t i = 0; i < count; i++) {
      payload += ";";
      const uint8_t idx = (uint8_t)(start + i);
      const uint16_t v = _loadMon->getCalBin((uint8_t)(stage - 1), (uint8_t)dir, idx);
      payload += (unsigned int)v;
    }

    if (shouldReply) sendAck(f.master, "GETCALBINS", payload);
    return;
  }

  // ------------------------------------------------------------------------
  // GETLIVEBINS / GETACCBINS / GETDELTABINS (Paging, 12 Werte pro Page)
  // ------------------------------------------------------------------------
  // Request Params:
  //   <DIR>;<START>;<COUNT>
  //     DIR: 1=CW(positiv/IS1)  2=CCW(negativ/IS2)
  //
  // Antwort:
  //   #<DEV>:<MASTER>:ACK_GETLIVEBINS:<DIR>;<START>;<COUNT>;<V0>;...;<Vn>:<CS>$
  //   #<DEV>:<MASTER>:ACK_GETACCBINS:<DIR>;<START>;<COUNT>;<V0>;...;<Vn>:<CS>$
  //   #<DEV>:<MASTER>:ACK_GETDELTABINS:<DIR>;<START>;<COUNT>;<V0>;...;<Vn>:<CS>$
  //
  // Werte:
  //   - LIVE: Strom in mV
  //   - DELTA: Prozent (int, kann negativ sein) - live vs. PWM-interpolierte
  //     Baseline (siehe LoadMonitor::calBinInterp/getDeltaPct). Das ist genau
  //     der Wert, der auch fuer SW_DRAG_INCREASE/SW_DRAG_DECREASE verwendet wird.
  // ------------------------------------------------------------------------
  auto handleBins = [&](const char* cmdName, uint8_t which) {
    // which: 1=live, 2=acc, 3=delta
    if (!_loadMon) {
      if (shouldReply) sendNak(f.master, cmdName, "NOLOAD");
      return;
    }

    int32_t dir = 0;
    int32_t start = 0;
    int32_t count = 0;
    if (!parseSemiColon3I32Params(f.params, dir, start, count)) {
      if (shouldReply) sendNak(f.master, cmdName, "PARAM");
      return;
    }

    if (!(dir == 1 || dir == 2)) {
      if (shouldReply) sendNak(f.master, cmdName, "DIR");
      return;
    }

    if (start < 0) start = 0;
    if (start > (int32_t)(LOAD_BINS - 1)) start = (int32_t)(LOAD_BINS - 1);

    if (count < 1) count = 1;
    if (count > 12) count = 12;

    // Clamping auf LOAD_BINS
    int32_t maxCount = (int32_t)LOAD_BINS - start;
    if (count > maxCount) count = maxCount;

    // Schritt 7.3: += mit Integer statt String(v) pro Bin (weniger Heap/CPU, schnelleres ACK).
    String payload;
    payload.reserve(16 + (uint32_t)count * 7);
    payload += (int)dir;
    payload += ";";
    payload += (int)start;
    payload += ";";
    payload += (int)count;

    for (int32_t i = 0; i < count; i++) {
      payload += ";";
      const uint8_t idx = (uint8_t)(start + i);

      if (which == 1) {
        const uint16_t v = _loadMon->getLiveBin((uint8_t)dir, idx);
        payload += (unsigned int)v;
      } else if (which == 2) {
        const uint16_t v = _loadMon->getAccBin((uint8_t)dir, idx);
        payload += (unsigned int)v;
      } else {
        const int16_t v = _loadMon->getDeltaPct((uint8_t)dir, idx);
        payload += (int)v;
      }
    }

    if (shouldReply) sendAck(f.master, cmdName, payload);
  };

  if (cmd == "GETLIVEBINS") {
    handleBins("GETLIVEBINS", 1);
    return;
  }

  if (cmd == "GETACCBINS") {
    handleBins("GETACCBINS", 2);
    return;
  }

  if (cmd == "GETDELTABINS") {
    handleBins("GETDELTABINS", 3);
    return;
  }

  // GETWARN (gesammelte Warnungen)
  // ------------------------------------------------------------------------
  // Antwort wie bei allen anderen GET-Befehlen: ACK_GETWARN (nicht ACK_WARN),
  // damit generische Master/Parser dasselbe Muster wie ACK_GETTEMPA etc. nutzen koennen.
  //   #<DEVICEID>:<MASTERID>:ACK_GETWARN:<WARNID>;<WARNID>;...:<CS>$
  //
  // Hinweise:
  // - Warnungen werden von Safety gesammelt (max 8) und NICHT automatisch geloescht.
  // - Warnungen werden NUR ueber DELWARN geloescht.
  // - Bei 0 Warnungen senden wir "0".
  // ------------------------------------------------------------------------
  if (cmd == "GETWARN") {
    String payload;
    payload.reserve(64);

    uint8_t n = 0;
    if (_safety) n = _safety->getWarnCount();

    if (n == 0) {
      payload = "0";
    } else {
      for (uint8_t i = 0; i < n; i++) {
        if (i > 0) payload += ";";
        payload += String(_safety->getWarnAt(i));
      }
    }

    if (shouldReply) sendAck(f.master, "GETWARN", payload);
    return;
  }



  // ------------------------------------------------------------------------
  // DELWARN (Warnungen loeschen)
  // ------------------------------------------------------------------------
  // Master kann Warnungen explizit quittieren.
  // Antwort:
  //   #<DEVICEID>:<MASTERID>:ACK_DELWARN:1:<CS>$
  //
  // Hinweis:
  // - Warnungen werden NICHT mehr implizit durch STOP/SETPOSDG/SETREF geloescht.
  // - Dadurch kann der Master Warnungen einsammeln und bewusst zur passenden Zeit quittieren.
  // ------------------------------------------------------------------------
  if (cmd == "DELWARN") {
    if (!_safety) {
      if (shouldReply) sendNak(f.master, "DELWARN", "NOHW");
      return;
    }

    _safety->clearWarnings();

    if (shouldReply) sendAck(f.master, "DELWARN", "1");
    serialEventState("DELWARN");
    return;
  }

  // ------------------------------------------------------------------------
  // GETERR (aktueller Fehler, falls gelatched)
  // ------------------------------------------------------------------------
  // Antwortformat (mit CMD, wie bei allen anderen ACKs):
  //   #<DEVICEID>:<MASTERID>:ACK_ERR:<ERRID>:<CS>$
  //
  // Hinweise:
  // - Ein Fehler fuehrt immer zum Stillstand -> es ist praktisch immer nur EIN Code aktiv.
  // - Wenn kein Fehler aktiv ist, senden wir "0".
  // ------------------------------------------------------------------------
  if (cmd == "GETERR") {
    uint8_t err = 0;
    if (_safety && _safety->isFault()) {
      err = _safety->getErrorCode();
    }

    if (shouldReply) {
      // Wichtig: Master sendet GETERR, wir antworten bewusst mit ACK_ERR
      // (kurz/lesbar und konsistent zu anderen ACKs).
      if (_localCapture) {
        _localWasNak = false;
        _localParams = String(err);
      } else if (_rs485) {
        const uint8_t own = safeU8(_cfg.ownSlaveId, 0);
        _rs485->sendFrame(own, f.master, "ACK_ERR", String(err));
      }
    }
    return;
  }

  // ------------------------------------------------------------------------
  // SETREF
  // ------------------------------------------------------------------------
  // SETREF quittiert Fehler (ERR) und startet (wie frueher) das Homing.
  // Steuerung ueber Parameter:
  //   SETREF:0  -> nur ERR quittieren (kein Homing)
  //   SETREF:1  -> Homing starten (Standard/Legacy)
  // Hinweis: Der Master soll vor SETPOSDG nur dann SETREF schicken, wenn wirklich ein Fault quittiert
  // werden muss oder wenn bewusst homed werden soll.
  if (cmd == "SETREF") {
    // Fehler quittieren: laut Spezifikation werden ERR nur bei SETREF geloescht.
    // Warnungen bleiben bestehen (werden nur ueber DELWARN geloescht).
    _safety->clearFault();

    // Bei SETPOSDG werden ERR/WARN NICHT automatisch quittiert.
    // ERR nur ueber SETREF, WARN nur ueber DELWARN.
    _safety->notifyMotionEdge(nowMs);

    // Kalibrierung/Live-Tracking beenden (SETREF ist eine "harte" Zustandskante)
    if (_loadMon) {
      _loadMon->abortLiveMoveTracking();
      if (_loadMon->isCalibrationRunning()) {
        _loadMon->abortCalibration(nowMs);
      }
    }

    // Motion immer sauber stoppen/resetten
    _motion->commandClearMotionForSetRef(nowMs);

    const uint32_t mode = parseU32Param(f.params);
    const bool startHoming = (mode >= 1);

    if (startHoming && isInclinoEncType(_cfg)) {
      // Typ 4: kein Homing — nur ACK wenn Inklinometer gueltig, sonst NAK.
      if (!isRotorReferencedLocal(_cfg, _homing)) {
        if (shouldReply) sendNak(f.master, "SETREF", "NOABS");
        return;
      }
      if (_homing) _homing->setReferenced(true);
      if (shouldReply) sendAck(f.master, "SETREF", "1");
      serialEventState("SETREF_INCLINO");
      return;
    }

    if (startHoming && isHh12EncType(_cfg)) {
      // Typ 5: kein Homing — Soft-Zero Absolutlage.
      if (!isRotorReferencedLocal(_cfg, _homing)) {
        if (shouldReply) sendNak(f.master, "SETREF", "NOABS");
        return;
      }
      if (_homing) _homing->setReferenced(true);
      if (shouldReply) sendAck(f.master, "SETREF", "1");
      serialEventState("SETREF_HH12");
      return;
    }

    if (startHoming && !isAbsoluteEncType(_cfg)) {
      const uint8_t esc = safeU8(_cfg.endstopCount, 2);

      if (esc == 0) {
        // Keine Endschalter: manuelle Referenz (CPR aus SETENCCAX/SETENCCRI).
        const uint8_t ect = safeU8(_cfg.encTypeU8, 1);
        const int32_t cpr = (ect == (uint8_t)ENCTYPE_MOTOR_AXIS)
            ? safeI32(_cfg.homeExpectedCountsMotor, 0)
            : safeI32(_cfg.homeExpectedCountsRing, 0);
        if (cpr <= 100) {
          if (shouldReply) sendNak(f.master, "SETREF", "BADCPR");
          return;
        }
        if (!_cfg.encoderAxis || !_homing) {
          if (shouldReply) sendNak(f.master, "SETREF", "NOHW");
          return;
        }

        _cfg.encoderAxis->setCountsPerRevActual(cpr);
        _cfg.encoderAxis->setCountsZero();
        if (_cfg.backlashDeg01) *_cfg.backlashDeg01 = 0;
        _homing->setReferenced(true);

        if (_cfg.store) {
          int32_t deg01 = 0;
          (void)_cfg.encoderAxis->getPositionDeg01(deg01);
          _cfg.store->savePosHome(
              ect, cpr, 0, 0,
              (int32_t)_cfg.encoderAxis->getCountsDefault(), deg01);
        }

        if (shouldReply) sendAck(f.master, "SETREF", "1");
        serialEventState("SETREF_MANUAL");
        return;
      }

      // Vor clearHomeValid: Runden-Hinweis sichern (2. Runde -> Unwind)
      _homingLastKnownDeg01 = resolveHomingLastDeg01();
      // FRAM-POS: gespeicherte Referenz verwerfen, volles Homing erzwingen
      if (_cfg.store) {
        _cfg.store->clearHomeValid();
      }
      // Homing starten (Legacy) — nicht bei ENCTYPE=3 (SSI absolut)
      startHomingWithUnwindHint();

      requestHomingKick(nowMs, "SETREF");
      serialEventState("SETREF_HOME");
    } else {
      // Nur quittieren, Referenzstatus bleibt unveraendert
      // (Wenn Homing gerade aktiv war, lassen wir es bewusst in Ruhe - dafuer gibt es STOP/NSTOP.)
      serialEventState("SETREF_ACK");
    }

    if (shouldReply) sendAck(f.master, "SETREF", "1");
    return;
  }

  // ------------------------------------------------------------------------
  // JOG (Dauer-Richtungsfahrt) — eigene Motion-Logik, nicht SETPOSDG/STOP
  // ------------------------------------------------------------------------
  // Protokoll: JOG:<DIR>
  //   DIR 0 = Abbremsen (Weg proportional zur aktuellen PWM * rampDistDeg)
  //   DIR 1 = Richtung axisMinDeg01 (typisch 0°)
  //   DIR 2 = Richtung axisMaxDeg01 (typisch 360°, bis 720° bei SETMAXDG)
  //
  // Master sendet JOG:1/2 alle paar ms. Hochrampe ueber rampDistDeg.
  // Kein JOG:1/2 innerhalb jogTimeoutMs (Default 500, SETJOGTOUT) oder
  // JOG:0 -> proportional abbremsen (lange Fahrt = langer Bremsweg,
  // kurzer Tip = kurzer/kein Bremsweg). An Achsgrenzen ebenfalls Abbremsen.
  // ------------------------------------------------------------------------
  if (cmd == "JOG") {
    const uint32_t dir = parseU32Param(f.params);
    if (!(dir == 0 || dir == 1 || dir == 2)) {
      if (shouldReply) sendNak(f.master, "JOG", "PARAM");
      return;
    }

    // Ohne Endschalter / Service-JOG / Setup: JOG auch unreferenziert.
    const bool allowUnrefJog = (safeU8(_cfg.endstopCount, 2) == 0);
    const bool serviceJog = (_cfg.serviceJog && *_cfg.serviceJog);
    const bool setupMode = (_cfg.setupMode && *_cfg.setupMode);
    if (!isRotorReferencedLocal(_cfg, _homing) && !allowUnrefJog && !serviceJog && !setupMode) {
      if (shouldReply) sendNak(f.master, "JOG", "NOREF");
      serialEventState("JOG_NOREF");
      return;
    }

    if (_homing && _homing->isActive()) {
      if (shouldReply) sendNak(f.master, "JOG", "BUSY_HOME");
      return;
    }

    if (_loadMon && _loadMon->isCalibrationRunning()) {
      if (shouldReply) sendNak(f.master, "JOG", "BUSY_CAL");
      return;
    }

    if (dir == 0) {
      if (_motion) _motion->commandJogStop(nowMs);
      _jogActive = false;
      _jogDir = 0;
      if (shouldReply) sendAck(f.master, "JOG", "0");
      serialEventState("JOG_STOP");
      return;
    }

    _safety->notifyMotionEdge(nowMs);

    if (!_motion->commandJog((uint8_t)dir, nowMs)) {
      if (shouldReply) sendNak(f.master, "JOG", "NOREF");
      serialEventState("JOG_NOREF");
      return;
    }

    _jogActive = true;
    _jogDir = (uint8_t)dir;
    _lastJogCmdMs = nowMs;

    if (shouldReply) sendAck(f.master, "JOG", String((int)dir));
    serialEventState("JOG");
    return;
  }

  // ------------------------------------------------------------------------
  // SETPOSDG (Positionsfahrt in Grad)
  // ------------------------------------------------------------------------
  if (cmd == "SETPOSDG") {
    if (!isRotorReferencedLocal(_cfg, _homing)) {
      if (shouldReply) sendNak(f.master, "SETPOSDG", "NOREF");
      serialEventState("SETPOSDG_NOREF");
      return;
    }

    // JOG-Ownership beenden (Positionsfahrt uebernimmt)
    _jogActive = false;
    _jogDir = 0;

    // Bei SETPOSDG werden ERR/WARN NICHT automatisch quittiert.
    // ERR nur ueber SETREF, WARN nur ueber DELWARN.
    _safety->notifyMotionEdge(nowMs);

    // Master sendet in Kalibrier-Koordinaten; intern physisch = cal - DGCAL.
    const int32_t calZielDeg01 = parseDeg01NoClamp(f.params);
    int32_t deg01 = toPhysDeg01(_cfg, calZielDeg01);
    const int32_t amin = safeI32(_cfg.axisMinDeg01, 0);
    const int32_t amax = safeI32(_cfg.axisMaxDeg01, 36000);
    if (deg01 < amin) deg01 = amin;
    if (deg01 > amax) deg01 = amax;

    int32_t startDeg01 = 0;
    if (_motion) (void)_motion->getCurrentPositionDeg01(startDeg01);

    if (!_motion->commandSetPosDeg01(deg01, nowMs)) {
      if (shouldReply) sendNak(f.master, "SETPOSDG", "NOREF");
      serialEventState("SETPOSDG_NOREF");
      return;
    }

    // Start der Bewegung fuer Live-Statistik melden (nur grosse Bewegungen werden spaeter ausgewertet)
    if (_loadMon) {
      _loadMon->notifyMoveStarted(startDeg01, deg01, nowMs);
    }

    // ACK: akzeptiertes Ziel in Kalibrier-Koordinaten (nach amin/amax-Clamp physisch).
    if (shouldReply) sendAck(f.master, "SETPOSDG", formatDeg01ToString(toCalDeg01(_cfg, deg01)));
    serialEventState("SETPOSDG");
    return;
  }

  // ------------------------------------------------------------------------
  // GETHOMEPOS / SETHOMEPOS (Home-/Parkposition)
  // ------------------------------------------------------------------------
  // Reine Speicherung: Die Firmware wertet diesen Wert nur beim Kommando HOME
  // aus (Ziel der Fahrt), sonst nirgends. Koordinatensystem/Format identisch
  // zu GETPOSDG/SETPOSDG (Kalibrier-Koordinaten, Deg01 = Grad*100), intern
  // aber physisch persistiert (NVS "hpos") — bleibt also bei einer spaeteren
  // DGCAL-Aenderung weiterhin dieselbe physische Stelle.
  if (cmd == "GETHOMEPOS") {
    const int32_t v = safeI32(_cfg.homePosDeg01, 0);
    if (shouldReply) sendAck(f.master, "GETHOMEPOS", formatDeg01ToString(toCalDeg01(_cfg, v)));
    return;
  }

  if (cmd == "SETHOMEPOS") {
    const int32_t calDeg01 = parseDeg01NoClamp(f.params);
    int32_t deg01 = toPhysDeg01(_cfg, calDeg01);

    const int32_t amin = safeI32(_cfg.axisMinDeg01, 0);
    const int32_t amax = safeI32(_cfg.axisMaxDeg01, 36000);
    if (deg01 < amin) deg01 = amin;
    if (deg01 > amax) deg01 = amax;

    persistPutI32("hpos", _cfg.homePosDeg01, deg01);

    // ACK: akzeptierter Wert in Kalibrier-Koordinaten (nach amin/amax-Clamp physisch).
    if (shouldReply) sendAck(f.master, "SETHOMEPOS", formatDeg01ToString(toCalDeg01(_cfg, deg01)));
    serialEventState("SETHOMEPOS");
    return;
  }

  // ------------------------------------------------------------------------
  // HOME (Fahrt zur gespeicherten Home-/Parkposition, siehe SETHOMEPOS)
  // ------------------------------------------------------------------------
  // Faehrt exakt zu der Position, die zuletzt per SETHOMEPOS gespeichert
  // wurde (Default 0,00°, siehe g_homePosDeg01). Kein Endschalter-Homing —
  // dafuer weiterhin SETREF verwenden. Erfordert daher wie SETPOSDG eine
  // gueltige Referenz.
  if (cmd == "HOME") {
    if (!isRotorReferencedLocal(_cfg, _homing)) {
      if (shouldReply) sendNak(f.master, "HOME", "NOREF");
      serialEventState("HOME_NOREF");
      return;
    }

    // JOG-Ownership beenden (HOME uebernimmt)
    _jogActive = false;
    _jogDir = 0;

    _safety->notifyMotionEdge(nowMs);

    int32_t deg01 = safeI32(_cfg.homePosDeg01, 0);
    const int32_t amin = safeI32(_cfg.axisMinDeg01, 0);
    const int32_t amax = safeI32(_cfg.axisMaxDeg01, 36000);
    if (deg01 < amin) deg01 = amin;
    if (deg01 > amax) deg01 = amax;

    int32_t startDeg01 = 0;
    if (_motion) (void)_motion->getCurrentPositionDeg01(startDeg01);

    if (!_motion->commandSetPosDeg01(deg01, nowMs)) {
      if (shouldReply) sendNak(f.master, "HOME", "NOREF");
      serialEventState("HOME_NOREF");
      return;
    }

    if (_loadMon) {
      _loadMon->notifyMoveStarted(startDeg01, deg01, nowMs);
    }

    if (shouldReply) sendAck(f.master, "HOME", formatDeg01ToString(toCalDeg01(_cfg, deg01)));
    serialEventState("HOME");
    return;
  }

  // ============================================================================
  // Persistente Parameter (Preferences) + Laufzeitparameter
  // ============================================================================
  // Alle SET... Kommandos:
  // - setzen den Wert SOFORT (wirksam ohne Neustart)
  // - schreiben NUR bei Aenderung in Preferences (Flash schonen)
  // - verwenden die gleichen Keys wie loadPreferencesIntoGlobals() in der .ino
  // ============================================================================

  // ------------------------------------------------------------------------
  // GETID / SETID
  // ------------------------------------------------------------------------
  if (cmd == "GETID") {
    const uint8_t id = safeU8(_cfg.ownSlaveId, 0);
    if (shouldReply) sendAck(f.master, "GETID", String(id));
    return;
  }

  if (cmd == "SETID") {
    const uint8_t newId = parseU8Param(f.params);
    // 0 und 255 sind ungueltig (255 = Broadcast-Adresse).
    if (newId == 0 || newId == 255) {
      if (shouldReply) sendNak(f.master, "SETID", "BADVAL");
      return;
    }
    const uint8_t oldId = safeU8(_cfg.ownSlaveId, 0);

    const bool changed = (_cfg.ownSlaveId && (*_cfg.ownSlaveId != newId));
    if (changed) {
      // ACK mit der adressierten ID (alte bzw. Alias), bevor wir umschalten
      if (shouldReply && _rs485) {
        _rs485->sendFrame(_replySrc ? _replySrc : oldId, f.master, "ACK_SETID", "1");
      }

      armIdAlias(oldId, nowMs);
      persistPutU8("id", _cfg.ownSlaveId, newId);
      // NVS-Spiegel als Boot-Fallback (auch wenn FRAM ok)
      {
        Preferences p;
        if (p.begin("rotor", false)) {
          p.putUChar("id", newId);
          p.end();
        }
      }
      if (_rs485) _rs485->setOwnSlaveId(newId);

      Serial.print("[ID] SETID ");
      Serial.print((int)oldId);
      Serial.print(" -> ");
      Serial.println((int)newId);
      serialEventState("SETID");
      return;
    }

    if (shouldReply) sendAck(f.master, "SETID", "1");
    serialEventState("SETID");
    return;
  }

  // ------------------------------------------------------------------------
  // GETROTORTYPE / SETROTORTYPE
  // ------------------------------------------------------------------------
  // Reine Identifikation fuer die Steuerung (Master) — wird in dieser Firmware
  // nicht weiter ausgewertet, nur persistent gespeichert (NVS "rty").
  // Werte:
  // - 1 = Rotation/Azimut (Default)
  // - 2 = Elevation 90 Grad
  // - 3 = Elevation 180 Grad
  if (cmd == "GETROTORTYPE") {
    uint8_t v = safeU8(_cfg.rotorType, 1);
    if (v < 1 || v > 3) v = 1;
    if (shouldReply) sendAck(f.master, "GETROTORTYPE", String((int)v));
    return;
  }

  if (cmd == "SETROTORTYPE") {
    const uint8_t nv = parseU8Param(f.params);
    if (nv < 1 || nv > 3) {
      if (shouldReply) sendNak(f.master, "SETROTORTYPE", "BADVAL");
      return;
    }

    persistPutU8("rty", _cfg.rotorType, nv);

    if (shouldReply) sendAck(f.master, "SETROTORTYPE", String((int)nv));
    serialEventState("SETROTORTYPE");
    return;
  }

  // ------------------------------------------------------------------------
  // GETASELECT / SETASELECT (Antennen-Auswahl)
  // ------------------------------------------------------------------------
  // Reine Identifikation/Zustand fuer den Controller (Master) — wird in dieser
  // Firmware nicht weiter ausgewertet, nur persistent gespeichert (NVS "asel").
  // Werte: 1, 2 oder 3 (welche der drei Antennen, siehe SETANTNAME1-3, aktuell
  // gewaehlt ist). Default 1.
  //
  // Antennenauswahl gehoert konzeptionell zum AZ-Rotor (RotorType 1 = Rotation/
  // Azimut). Ist dieser konkrete Rotor als EL-Rotor konfiguriert (RotorType
  // 2 = Elevation 90°, 3 = Elevation 180°), macht eine eigene Antennenauswahl
  // an diesem Geraet keinen Sinn -> deaktiviert (NAK DISABLED).
  if (cmd == "GETASELECT" || cmd == "SETASELECT") {
    uint8_t rty = safeU8(_cfg.rotorType, 1);
    if (rty < 1 || rty > 3) rty = 1;
    if (rty != 1) {
      if (shouldReply) sendNak(f.master, cmd, "DISABLED");
      return;
    }
  }

  if (cmd == "GETASELECT") {
    uint8_t v = safeU8(_cfg.antSelect, 1);
    if (v < 1 || v > 3) v = 1;
    if (shouldReply) sendAck(f.master, "GETASELECT", String((int)v));
    return;
  }

  if (cmd == "SETASELECT") {
    const uint8_t nv = parseU8Param(f.params);
    if (nv < 1 || nv > 3) {
      if (shouldReply) sendNak(f.master, "SETASELECT", "BADVAL");
      return;
    }

    persistPutU8("asel", _cfg.antSelect, nv);

    if (shouldReply) sendAck(f.master, "SETASELECT", String((int)nv));
    serialEventState("SETASELECT");
    return;
  }

  // ------------------------------------------------------------------------
  // SETROTORID (nur Broadcast 255)
  // ------------------------------------------------------------------------
  // Wenn die Slave-ID unbekannt ist: Master sendet an 255, Payload = neue ID.
  // ACK von der ALTEN ID (Inbetriebnahme: genau ein Slave am Bus). Danach GETID
  // an die NEUE Adresse. Alte ID bleibt ~5 s als Alias (SETID an alte Adresse).
  // Checksumme: (src+255)*100 + newId*100.
  // Beispiel Master=0, neue ID=21: #0:255:SETROTORID:21:276$
  if (cmd == "SETROTORID") {
    if (f.slave != 255) {
      if (shouldReply) sendNak(f.master, "SETROTORID", "NBCAST");
      return;
    }

    const uint8_t newId = parseU8Param(f.params);
    if (newId == 0 || newId == 255) {
      // Kein NAK bei Broadcast (Kollision) — still verwerfen.
      serialEventState("SETROTORID_BADVAL");
      return;
    }
    if (!_cfg.ownSlaveId) {
      serialEventState("SETROTORID_NOHW");
      return;
    }
    const uint8_t oldId = *_cfg.ownSlaveId;
    const bool changed = (oldId != newId);
    if (changed) {
      // ACK zuerst von alter ID, dann umschalten (Master sieht Bestaetigung)
      if (_rs485 && !_localCapture) {
        _rs485->sendFrame(oldId, f.master, "ACK_SETROTORID", "1");
      } else if (_localCapture) {
        _localWasNak = false;
        _localParams = "1";
      }

      armIdAlias(oldId, nowMs);
      persistPutU8("id", _cfg.ownSlaveId, newId);
      {
        Preferences p;
        if (p.begin("rotor", false)) {
          p.putUChar("id", newId);
          p.end();
        }
      }
      if (_rs485) _rs485->setOwnSlaveId(newId);

      Serial.print("[ID] SETROTORID ");
      Serial.print((int)oldId);
      Serial.print(" -> ");
      Serial.println((int)newId);
      serialEventState("SETROTORID");
      return;
    }

    // Bereits diese ID: trotzdem ACK von aktueller ID (Inbetriebnahme-Feedback)
    if (_rs485 && !_localCapture) {
      _rs485->sendFrame(oldId, f.master, "ACK_SETROTORID", "1");
    } else if (_localCapture) {
      _localWasNak = false;
      _localParams = "1";
    }
    serialEventState("SETROTORID");
    return;
  }

  // ------------------------------------------------------------------------
  // Achsgrenzen (deg01)
  // ------------------------------------------------------------------------
  if (cmd == "GETBEGINDG") {
    const int32_t v = safeI32(_cfg.axisMinDeg01, 0);
    if (shouldReply) sendAck(f.master, "GETBEGINDG", formatDeg01ToString(v));
    return;
  }

  if (cmd == "SETBEGINDG") {
    int32_t newMin = parseDeg01NoClamp(f.params);
    const int32_t lim = encTypeAxisMaxLimitDeg01(_cfg);
    if (newMin < 0) newMin = 0;
    if (newMin > lim) newMin = lim;

    // Konsistenz: min <= max
    int32_t curMax = safeI32(_cfg.axisMaxDeg01, newMin);
    if (curMax > lim) curMax = lim;
    if (newMin > curMax) curMax = newMin;

    persistPutI32("amin", _cfg.axisMinDeg01, newMin);
    persistPutI32("amax", _cfg.axisMaxDeg01, curMax);
    if (_cfg.encoderAxis) {
      _cfg.encoderAxis->setAxisMaxDeg01(curMax);
    }

    if (shouldReply) sendAck(f.master, "SETBEGINDG", "1");
    serialEventState("SETBEGINDG");
    return;
  }

  if (cmd == "GETMAXDG") {
    const int32_t v = safeI32(_cfg.axisMaxDeg01, 0);
    if (shouldReply) sendAck(f.master, "GETMAXDG", formatDeg01ToString(v));
    return;
  }

  if (cmd == "SETMAXDG") {
    int32_t newMax = parseDeg01NoClamp(f.params);
    const int32_t lim = encTypeAxisMaxLimitDeg01(_cfg);
    if (newMax < 0) newMax = 0;
    if (newMax > lim) newMax = lim;

    // Konsistenz: min <= max
    int32_t curMin = safeI32(_cfg.axisMinDeg01, newMax);
    if (curMin < 0) curMin = 0;
    if (newMax < curMin) curMin = newMax;

    persistPutI32("amin", _cfg.axisMinDeg01, curMin);
    persistPutI32("amax", _cfg.axisMaxDeg01, newMax);
    if (_cfg.encoderAxis) {
      _cfg.encoderAxis->setAxisMaxDeg01(newMax);
    }

    if (shouldReply) sendAck(f.master, "SETMAXDG", "1");
    serialEventState("SETMAXDG");
    return;
  }

  // ------------------------------------------------------------------------
  // DGOFFSET (rechter Endschalter-Versatz in Deg01)
  //
  // Ziel (nur Typ 1/2):
  // - Rechter Endschalter kann mechanisch zu spaet ausloesen (z.B. erst bei 362,50deg).
  // - Bei amax<=360: logischer Arbeitsbereich 0..amax; Offset symmetrisch auf Basis amax.
  // - Bei amax>360 (Multi-Turn): Offset auf Basis 360° (CPR = eine Umdrehung).
  // Typ 3 (SSI): DGOFFSET wird ignoriert (kein Endschalter-Offset).
  //
  // Umsetzung:
  // - Offset wird als Deg01 gespeichert und in EncoderAxis als Skalierungs-Korrektur genutzt.
  // - Aenderung soll sofort wirken + persistent gespeichert werden.
  // ------------------------------------------------------------------------
  if (cmd == "GETDGOFFSET") {
    const int32_t v = safeI32(_cfg.dgOffsetDeg01, 0);
    if (shouldReply) sendAck(f.master, "GETDGOFFSET", formatDeg01ToString(v));
    return;
  }

  if (cmd == "SETDGOFFSET") {
    int32_t nv = parseDeg01NoClamp(f.params);
    if (nv < 0) nv = -nv;
    // Grobe Begrenzung: mehr als 90 Grad Offset macht praktisch keinen Sinn.
    if (nv > 9000) nv = 9000;

    persistPutI32("dgo", _cfg.dgOffsetDeg01, nv);

    if (shouldReply) sendAck(f.master, "SETDGOFFSET", "1");
    serialEventState("SETDGOFFSET");
    return;
  }

  // ------------------------------------------------------------------------
  // DGCAL (Feinjustage-Offset fuer RS485-Winkel, -360..+360)
  // GETPOSDG = physisch + DGCAL; SETPOSDG-Ziel = cal - DGCAL (intern physisch).
  // ------------------------------------------------------------------------
  if (cmd == "GETDGCAL") {
    const int32_t v = dgCalNow(_cfg);
    if (shouldReply) sendAck(f.master, "GETDGCAL", formatDeg01ToString(v));
    return;
  }

  if (cmd == "SETDGCAL") {
    int32_t nv = parseDeg01NoClamp(f.params);
    if (nv < -36000) nv = -36000;
    if (nv > 36000) nv = 36000;
    persistPutI32("dgcal", _cfg.dgCalDeg01, nv);
    if (shouldReply) sendAck(f.master, "SETDGCAL", "1");
    serialEventState("SETDGCAL");
    return;
  }

  // ------------------------------------------------------------------------
  // Homing PWM / Backoff / Return / Timeout
  // ------------------------------------------------------------------------
  if (cmd == "GETHOMEPWM") {
    const float v = (_cfg.homeFastPwmPercent) ? *_cfg.homeFastPwmPercent : 0.0f;
    if (shouldReply) sendAck(f.master, "GETHOMEPWM", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "SETHOMEPWM") {
    const float v = clampPercent(parseFloatParam(f.params));
    persistPutFloat("hfp", _cfg.homeFastPwmPercent, v);
    applyHomingUpdate();
    if (shouldReply) sendAck(f.master, "SETHOMEPWM", "1");
    serialEventState("SETHOMEPWM");
    return;
  }

  // SEEK-MIN PWM (konstante PWM nach der Anfahr-Rampe Richtung END_MIN)
  // RS485:
  // - GETHOMESEEKPPWM
  // - SETHOMESEEKPPWM
  if (cmd == "GETHOMESEEKPPWM") {
    const float v = (_cfg.homeSeekMinPwmPercent) ? *_cfg.homeSeekMinPwmPercent : 0.0f;
    if (shouldReply) sendAck(f.master, "GETHOMESEEKPPWM", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "SETHOMESEEKPPWM") {
    const float v = clampPercent(parseFloatParam(f.params));
    persistPutFloat("hsm", _cfg.homeSeekMinPwmPercent, v);
    applyHomingUpdate();
    if (shouldReply) sendAck(f.master, "SETHOMESEEKPPWM", "1");
    serialEventState("SETHOMESEEKPPWM");
    return;
  }

  if (cmd == "GETHOMEBACKOFF") {
    const float v = (_cfg.homeBackoff) ? *_cfg.homeBackoff : 0.0f;
    if (shouldReply) sendAck(f.master, "GETHOMEBACKOFF", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "SETHOMEBACKOFF") {
    const float v = clampPercent(parseFloatParam(f.params));
    persistPutFloat("hbo", _cfg.homeBackoff, v);
    applyHomingUpdate();
    if (shouldReply) sendAck(f.master, "SETHOMEBACKOFF", "1");
    serialEventState("SETHOMEBACKOFF");
    return;
  }

  if (cmd == "GETHOMRETURN") {
    const bool v = (_cfg.homeReturnToZero) ? *_cfg.homeReturnToZero : false;
    if (shouldReply) sendAck(f.master, "GETHOMRETURN", v ? "1" : "0");
    return;
  }

  if (cmd == "SETHOMERETURN") {
    const bool v = parseBoolParam(f.params);
    persistPutBool("hrz", _cfg.homeReturnToZero, v);
    applyHomingUpdate();
    if (shouldReply) sendAck(f.master, "SETHOMERETURN", "1");
    serialEventState("SETHOMERETURN");
    return;
  }

  // GETENDSTC / SETENDSTC — Anzahl Endschalter (0/1/2)
  if (cmd == "GETENDSTC") {
    uint8_t v = safeU8(_cfg.endstopCount, 2);
    if (v > 2) v = 2;
    if (shouldReply) sendAck(f.master, "GETENDSTC", String((int)v));
    return;
  }

  if (cmd == "SETENDSTC") {
    const uint8_t nv = parseU8Param(f.params);
    if (nv > 2) {
      if (shouldReply) sendNak(f.master, "SETENDSTC", "BADVAL");
      return;
    }
    // Typ 4/5: nur 0 oder 2 Endschalter (kein Ein-Kontakt-Modus)
    if ((isInclinoEncType(_cfg) || isHh12EncType(_cfg)) && nv == 1) {
      if (shouldReply) sendNak(f.master, "SETENDSTC", "BADVAL");
      return;
    }

    persistPutU8("esc", _cfg.endstopCount, nv);
    if (_board) {
      _board->setEndstopCount(nv);
    }
    if (_safety) {
      // Count 0: Endschalter-Sperre aus; sonst an (wie g_restrictEndstops Default).
      _safety->setRestrictEndstops(nv > 0);
    }
    if (shouldReply) sendAck(f.master, "SETENDSTC", "1");
    serialEventState("SETENDSTC");
    return;
  }

  // GETENDSTAT — Live Endschalter L;R (0/1, nach ENDSWAP logisch)
  if (cmd == "GETENDSTAT") {
    if (!_board) {
      if (shouldReply) sendNak(f.master, "GETENDSTAT", "NOHW");
      return;
    }
    const int l = _board->readEndLeft() ? 1 : 0;
    const int r = _board->readEndRight() ? 1 : 0;
    if (shouldReply) {
      sendAck(f.master, "GETENDSTAT", String(l) + ";" + String(r));
    }
    return;
  }

  // GETENDSWAP / SETENDSWAP — Endschalter L/R logisch tauschen
  if (cmd == "GETENDSWAP") {
    const bool v = (_cfg.endSwap) ? *_cfg.endSwap : false;
    if (shouldReply) sendAck(f.master, "GETENDSWAP", v ? "1" : "0");
    return;
  }

  if (cmd == "SETENDSWAP") {
    const bool v = parseBoolParam(f.params);
    persistPutBool("esw", _cfg.endSwap, v);
    if (_board) {
      _board->setEndstopSwap(v);
    }
    if (shouldReply) sendAck(f.master, "SETENDSWAP", "1");
    serialEventState("SETENDSWAP");
    return;
  }

  // GETENDINV / SETENDINV — Pegel: 0=aktiv LOW (Default), 1=aktiv HIGH
  if (cmd == "GETENDINV") {
    const bool v = (_cfg.endInv) ? *_cfg.endInv : false;
    if (shouldReply) sendAck(f.master, "GETENDINV", v ? "1" : "0");
    return;
  }

  if (cmd == "SETENDINV") {
    const bool v = parseBoolParam(f.params);
    persistPutBool("eivl", _cfg.endInv, v);
    if (_board) {
      _board->setEndstopActiveHigh(v);
    }
    if (shouldReply) sendAck(f.master, "SETENDINV", "1");
    serialEventState("SETENDINV");
    return;
  }

  // GETENCINV / SETENCINV — Encoder-Richtung (nur Typ 1/2/3)
  if (cmd == "GETENCINV") {
    if (isInclinoEncType(_cfg)) {
      if (shouldReply) sendNak(f.master, "GETENCINV", "ENCTYPE");
      return;
    }
    const bool v = (_cfg.encInvert) ? *_cfg.encInvert : false;
    if (shouldReply) sendAck(f.master, "GETENCINV", v ? "1" : "0");
    return;
  }

  if (cmd == "SETENCINV") {
    if (isInclinoEncType(_cfg)) {
      if (shouldReply) sendNak(f.master, "SETENCINV", "ENCTYPE");
      return;
    }
    const bool v = parseBoolParam(f.params);
    persistPutBool("eiv", _cfg.encInvert, v);
    if (_cfg.encoderAxis) {
      _cfg.encoderAxis->setInvertDirection(v);
    }
    if (shouldReply) sendAck(f.master, "SETENCINV", "1");
    serialEventState("SETENCINV");
    return;
  }

  // GETMOTINV / SETMOTINV — Motor-PWM-Polaritaet
  if (cmd == "GETMOTINV") {
    const bool v = (_cfg.motInvert) ? *_cfg.motInvert : false;
    if (shouldReply) sendAck(f.master, "GETMOTINV", v ? "1" : "0");
    return;
  }

  if (cmd == "SETMOTINV") {
    const bool v = parseBoolParam(f.params);
    persistPutBool("miv", _cfg.motInvert, v);
    if (_cfg.motor) {
      _cfg.motor->setPolarityInvert(v);
    }
    if (shouldReply) sendAck(f.master, "SETMOTINV", "1");
    serialEventState("SETMOTINV");
    return;
  }

  if (cmd == "GETHOMETIMEOUT") {
    const uint32_t v = safeU32(_cfg.homeTimeoutMs, 0);
    if (shouldReply) sendAck(f.master, "GETHOMETIMEOUT", String(v));
    return;
  }

  if (cmd == "SETHOMETIMEOUT") {
    const uint32_t v = parseU32Param(f.params);
    persistPutU32("hto", _cfg.homeTimeoutMs, v);
    applyHomingUpdate();
    if (shouldReply) sendAck(f.master, "SETHOMETIMEOUT", "1");
    serialEventState("SETHOMETIMEOUT");
    return;
  }

  // Homing: Skalierung gemessenes Umkehrspiel -> effektives b (0.1..1.0, Default 0.5)
  if (cmd == "GETHOMEBLSCALE") {
    const float v = (_cfg.homeBacklashMeasScale) ? *_cfg.homeBacklashMeasScale : 0.5f;
    if (shouldReply) sendAck(f.master, "GETHOMEBLSCALE", formatFloatComma(v, 2));
    return;
  }

  if (cmd == "SETHOMEBLSCALE") {
    float v = parseFloatParam(f.params);
    if (v < 0.1f) v = 0.1f;
    if (v > 1.0f) v = 1.0f;
    persistPutFloat("bms", _cfg.homeBacklashMeasScale, v);
    applyHomingUpdate();
    if (shouldReply) sendAck(f.master, "SETHOMEBLSCALE", "1");
    serialEventState("SETHOMEBLSCALE");
    return;
  }

  // ------------------------------------------------------------------------
  // Positionsfahrt Timeout
  // ------------------------------------------------------------------------
  if (cmd == "GETPOSTIMEOUT") {
    const uint32_t v = safeU32(_cfg.posTimeoutMs, 0);
    if (shouldReply) sendAck(f.master, "GETPOSTIMEOUT", String(v));
    return;
  }

  if (cmd == "SETPOSTIMEOUT") {
    const uint32_t v = parseU32Param(f.params);
    persistPutU32("pto", _cfg.posTimeoutMs, v);
    if (shouldReply) sendAck(f.master, "SETPOSTIMEOUT", "1");
    serialEventState("SETPOSTIMEOUT");
    return;
  }

  // ------------------------------------------------------------------------
  // Hand-Speed (z.B. fuer manuelle Fahrten / UI)
  // ------------------------------------------------------------------------
  if (cmd == "GETHANDSPEED") {
    const float v = (_cfg.handSpeedPercent) ? *_cfg.handSpeedPercent : 0.0f;
    if (shouldReply) sendAck(f.master, "GETHANDSPEED", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "SETHANDSPEED") {
    const float v = clampPercent(parseFloatParam(f.params));
    persistPutFloat("hsp", _cfg.handSpeedPercent, v);
    if (shouldReply) sendAck(f.master, "SETHANDSPEED", "1");
    serialEventState("SETHANDSPEED");
    return;
  }

  // ------------------------------------------------------------------------
  // JOG-Watchdog Timeout (ms): kein neuer JOG:1/2 -> weich stoppen
  // ------------------------------------------------------------------------
  // Default 500ms, Bereich 100..5000. Persistent NVS "jogt".
  // ------------------------------------------------------------------------
  if (cmd == "GETJOGTOUT") {
    const uint32_t v = safeU32(_cfg.jogTimeoutMs, 500);
    if (shouldReply) sendAck(f.master, "GETJOGTOUT", String(v));
    return;
  }

  if (cmd == "SETJOGTOUT") {
    uint32_t v = parseU32Param(f.params);
    if (v < 100) v = 100;
    if (v > 5000) v = 5000;
    persistPutU32("jogt", _cfg.jogTimeoutMs, v);
    if (shouldReply) sendAck(f.master, "SETJOGTOUT", String(v));
    serialEventState("SETJOGTOUT");
    return;
  }

  // ------------------------------------------------------------------------
  // Deadman / Command Timeout
  // ------------------------------------------------------------------------
  if (cmd == "GETDEADMAN") {
    const uint32_t v = safeU32(_cfg.cmdTimeoutMs, 0);
    if (shouldReply) sendAck(f.master, "GETDEADMAN", String(v));
    return;
  }

  if (cmd == "SETDEADMAN") {
    const uint32_t v = parseU32Param(f.params);
    persistPutU32("dman", _cfg.cmdTimeoutMs, v);
    applySafetyUpdate();
    if (shouldReply) sendAck(f.master, "SETDEADMAN", "1");
    serialEventState("SETDEADMAN");
    return;
  }

  // ------------------------------------------------------------------------
  // Stromueberwachung (IS)
  // ------------------------------------------------------------------------
  if (cmd == "GETIWARN") {
    const uint32_t v = safeU32(_cfg.isSoftWarnMv, 0);
    if (shouldReply) sendAck(f.master, "GETIWARN", String(v));
    return;
  }

  if (cmd == "SETIWARN") {
    const uint32_t v = parseU32Param(f.params);
    persistPutU32("iw", _cfg.isSoftWarnMv, v);
    applySafetyUpdate();
    if (shouldReply) sendAck(f.master, "SETIWARN", "1");
    serialEventState("SETIWARN");
    return;
  }

  if (cmd == "GETIMAX") {
    const uint32_t v = safeU32(_cfg.isHardStopMv, 0);
    if (shouldReply) sendAck(f.master, "GETIMAX", String(v));
    return;
  }

  if (cmd == "SETIMAX") {
    const uint32_t v = parseU32Param(f.params);
    persistPutU32("imax", _cfg.isHardStopMv, v);
    applySafetyUpdate();
    if (shouldReply) sendAck(f.master, "SETIMAX", "1");
    serialEventState("SETIMAX");
    return;
  }

  // ------------------------------------------------------------------------
  // Stromueberwachung: Details (Grace/Hold/Filter)
  // ------------------------------------------------------------------------
  // GETGRACEMS / SETISGRACEMS
  if (cmd == "GETGRACEMS") {
    const uint32_t v = safeU32(_cfg.isGraceMs, 0);
    if (shouldReply) sendAck(f.master, "GETGRACEMS", String(v));
    return;
  }

  if (cmd == "SETISGRACEMS") {
    const uint32_t v = parseU32Param(f.params);
    persistPutU32("igm", _cfg.isGraceMs, v);
    applySafetyUpdate();
    if (shouldReply) sendAck(f.master, "SETISGRACEMS", "1");
    serialEventState("SETISGRACEMS");
    return;
  }

  // GETISHOLDMS / SETISHOLDMS
  if (cmd == "GETISHOLDMS") {
    const uint32_t v = safeU32(_cfg.isHardHoldMs, 0);
    if (shouldReply) sendAck(f.master, "GETISHOLDMS", String(v));
    return;
  }

  if (cmd == "SETISHOLDMS") {
    const uint32_t v = parseU32Param(f.params);
    persistPutU32("ihm", _cfg.isHardHoldMs, v);
    applySafetyUpdate();
    if (shouldReply) sendAck(f.master, "SETISHOLDMS", "1");
    serialEventState("SETISHOLDMS");
    return;
  }

  // GETFILTERLEN / SETISFILTERLEN
  if (cmd == "GETFILTERLEN") {
    const uint8_t v = safeU8(_cfg.isFilterLen, 0);
    if (shouldReply) sendAck(f.master, "GETFILTERLEN", String((int)v));
    return;
  }

  if (cmd == "SETISFILTERLEN") {
    uint8_t v = parseU8Param(f.params);
    if (v < 1) v = 1;
    if (v > 32) v = 32;
    persistPutU8("ifl", _cfg.isFilterLen, v);
    applySafetyUpdate();
    if (shouldReply) sendAck(f.master, "SETISFILTERLEN", "1");
    serialEventState("SETISFILTERLEN");
    return;
  }

  // ------------------------------------------------------------------------
  // Arrival-Toleranz (deg01)
  // ------------------------------------------------------------------------
  if (cmd == "GETARRTOL") {
    const int32_t v = (_cfg.arriveTolDeg01) ? *_cfg.arriveTolDeg01 : 0;
    if (shouldReply) sendAck(f.master, "GETARRTOL", formatDeg01ToString(v));
    return;
  }

  if (cmd == "SETARRTOL") {
    int32_t v = parseDeg01NoClamp(f.params);
    if (v < 0) v = 0;
    persistPutI32("atol", _cfg.arriveTolDeg01, v);
    if (shouldReply) sendAck(f.master, "SETARRTOL", "1");
    serialEventState("SETARRTOL");
    return;
  }

  // ------------------------------------------------------------------------
  // Rampenlaenge (Grad): Regler; Live-Bins: max(ramp, SETCALIGNDG). GETACCBINS: SETRAPDG.
  // ------------------------------------------------------------------------
  if (cmd == "GETRAMP") {
    const float v = (_cfg.rampDistDeg) ? *_cfg.rampDistDeg : 0.0f;
    if (shouldReply) sendAck(f.master, "GETRAMP", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "SETRAMP") {
    float v = parseFloatParam(f.params);
    if (v < 0.0f) v = 0.0f;
    persistPutFloat("ramp", _cfg.rampDistDeg, v);
    if (shouldReply) sendAck(f.master, "SETRAMP", "1");
    serialEventState("SETRAMP");
    return;
  }

  // ------------------------------------------------------------------------
  // Min PWM
  // ------------------------------------------------------------------------
  if (cmd == "GETMINPWM") {
    const float v = (_cfg.minPwm) ? *_cfg.minPwm : 0.0f;
    if (shouldReply) sendAck(f.master, "GETMINPWM", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "SETMINPWM") {
    const float v = clampPercent(parseFloatParam(f.params));
    persistPutFloat("minp", _cfg.minPwm, v);
    if (shouldReply) sendAck(f.master, "SETMINPWM", "1");
    serialEventState("SETMINPWM");
    return;
  }

  // ------------------------------------------------------------------------
  // Stall Timeout
  // ------------------------------------------------------------------------
  if (cmd == "GETSTALLTIMEOUT") {
    const uint32_t v = safeU32(_cfg.stallTimeoutMs, 0);
    if (shouldReply) sendAck(f.master, "GETSTALLTIMEOUT", String(v));
    return;
  }

  if (cmd == "SETSTALLTIMEOUT") {
    const uint32_t v = parseU32Param(f.params);
    persistPutU32("stto", _cfg.stallTimeoutMs, v);
    applySafetyUpdate();
    if (shouldReply) sendAck(f.master, "SETSTALLTIMEOUT", "1");
    serialEventState("SETSTALLTIMEOUT");
    return;
  }

  // ------------------------------------------------------------------------
  // Stall-Erkennung: Enable / Arm-PWM / Min-Counts
  // ------------------------------------------------------------------------
  // GETSTALLEN / SETSTALLEN
  if (cmd == "GETSTALLEN") {
    const bool v = safeBool(_cfg.stallMonitorEnabled, false);
    if (shouldReply) sendAck(f.master, "GETSTALLEN", v ? "1" : "0");
    return;
  }

  if (cmd == "SETSTALLEN") {
    const bool v = parseBoolParam(f.params);
    persistPutBool("sten", _cfg.stallMonitorEnabled, v);
    applySafetyUpdate();
    if (shouldReply) sendAck(f.master, "SETSTALLEN", "1");
    serialEventState("SETSTALLEN");
    return;
  }

  // GETMINSTALLPWM / SETMINSTALLPWM
  if (cmd == "GETMINSTALLPWM") {
    const float v = (_cfg.minStallPwm) ? *_cfg.minStallPwm : 0.0f;
    if (shouldReply) sendAck(f.master, "GETMINSTALLPWM", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "SETMINSTALLPWM") {
    const float v = clampPercent(parseFloatParam(f.params));
    persistPutFloat("msp", _cfg.minStallPwm, v);
    applySafetyUpdate();
    if (shouldReply) sendAck(f.master, "SETMINSTALLPWM", "1");
    serialEventState("SETMINSTALLPWM");
    return;
  }

  // GETSTALLMINCOUNTS / SETSTALLMINCOUNTS
  if (cmd == "GETSTALLMINCOUNTS") {
    const uint32_t v = safeU32(_cfg.stallMinCounts, 0);
    if (shouldReply) sendAck(f.master, "GETSTALLMINCOUNTS", String(v));
    return;
  }

  if (cmd == "SETSTALLMINCOUNTS") {
    const uint32_t v = parseU32Param(f.params);
    persistPutU32("smc", _cfg.stallMinCounts, v);
    applySafetyUpdate();
    if (shouldReply) sendAck(f.master, "SETSTALLMINCOUNTS", "1");
    serialEventState("SETSTALLMINCOUNTS");
    return;
  }

  // ------------------------------------------------------------------------
  // EncoderType / Encoder-ExpectedCounts (erfordern Neustart)
  // ------------------------------------------------------------------------
  // GETENCTYPE / SETENCTYPE
  // Werte:
  // - 1 = ENCTYPE_MOTOR_AXIS
  // - 2 = ENCTYPE_RING_OUTPUT
  // - 3 = ENCTYPE_ABSOLUTE_SSI
  // - 4 = ENCTYPE_INCLINOMETER
  // - 5 = ENCTYPE_HH12
  if (cmd == "GETENCTYPE") {
    uint8_t v = safeU8(_cfg.encTypeU8, 1);
    if (v != 1 && v != 2 && v != 3 && v != 4 && v != 5) v = 1;
    if (shouldReply) sendAck(f.master, "GETENCTYPE", String((int)v));
    return;
  }

  if (cmd == "SETENCTYPE") {
    const uint8_t nv = parseU8Param(f.params);
    if (nv != 1 && nv != 2 && nv != 3 && nv != 4 && nv != 5) {
      if (shouldReply) sendNak(f.master, "SETENCTYPE", "BADVAL");
      return;
    }

    const uint8_t old = safeU8(_cfg.encTypeU8, 1);
    persistPutU8("ect", _cfg.encTypeU8, nv);

    if (shouldReply) sendAck(f.master, "SETENCTYPE", "1");
    serialEventState("SETENCTYPE");

    // Nur dann reboot, wenn sich wirklich etwas aendert.
    if (old != nv) {
      requestRestart(250);
    }
    return;
  }

  // GETENCCRI / SETENCCRI (ExpectedCounts Ring)
  if (cmd == "GETENCCRI") {
    const int32_t v = safeI32(_cfg.homeExpectedCountsRing, 0);
    if (shouldReply) sendAck(f.master, "GETENCCRI", String((long)v));
    return;
  }

  if (cmd == "SETENCCRI") {
    const int32_t nv = parseI32Param(f.params);
    if (nv <= 0) {
      if (shouldReply) sendNak(f.master, "SETENCCRI", "BADVAL");
      return;
    }
    const int32_t old = safeI32(_cfg.homeExpectedCountsRing, 0);
    persistPutI32("ecr", _cfg.homeExpectedCountsRing, nv);
    // Ohne Endschalter: CPR live uebernehmen, kein Neustart.
    const bool noEndstops = (safeU8(_cfg.endstopCount, 2) == 0);
    if (noEndstops && _cfg.encoderAxis &&
        safeU8(_cfg.encTypeU8, 1) == (uint8_t)ENCTYPE_RING_OUTPUT) {
      _cfg.encoderAxis->setCountsPerRevActual(nv);
    }
    if (shouldReply) sendAck(f.master, "SETENCCRI", "1");
    serialEventState("SETENCCRI");
    if (old != nv && !noEndstops) {
      requestRestart(250);
    }
    return;
  }

  // GETENCCAX / SETENCCAX (ExpectedCounts Motorachse)
  if (cmd == "GETENCCAX") {
    const int32_t v = safeI32(_cfg.homeExpectedCountsMotor, 0);
    if (shouldReply) sendAck(f.master, "GETENCCAX", String((long)v));
    return;
  }

  if (cmd == "SETENCCAX") {
    const int32_t nv = parseI32Param(f.params);
    if (nv <= 0) {
      if (shouldReply) sendNak(f.master, "SETENCCAX", "BADVAL");
      return;
    }
    const int32_t old = safeI32(_cfg.homeExpectedCountsMotor, 0);
    persistPutI32("ecm", _cfg.homeExpectedCountsMotor, nv);
    // Ohne Endschalter: CPR live uebernehmen, kein Neustart.
    const bool noEndstops = (safeU8(_cfg.endstopCount, 2) == 0);
    if (noEndstops && _cfg.encoderAxis &&
        safeU8(_cfg.encTypeU8, 1) == (uint8_t)ENCTYPE_MOTOR_AXIS) {
      _cfg.encoderAxis->setCountsPerRevActual(nv);
    }
    if (shouldReply) sendAck(f.master, "SETENCCAX", "1");
    serialEventState("SETENCCAX");
    if (old != nv && !noEndstops) {
      requestRestart(250);
    }
    return;
  }

  // GETENCCOUNT — aktuelle Encoder-Counts (Typ 1/2/3)
  if (cmd == "GETENCCOUNT") {
    if (!_cfg.encoderAxis) {
      if (shouldReply) sendNak(f.master, "GETENCCOUNT", "NOHW");
      return;
    }
    const long c = _cfg.encoderAxis->getCountsDefault();
    if (shouldReply) sendAck(f.master, "GETENCCOUNT", String((long)c));
    return;
  }

  // Persistenz nach Count-/Winkel-Setzen (Typ 1/2 FRAM-POS; SSI Turn)
  auto persistEncoderPosAfterSet = [&](long actualCounts) {
    int32_t deg01 = 0;
    // Ungeklemmt speichern, damit FRAM zum Count passt (auch 0 bei Count 0).
    if (!_cfg.encoderAxis->getPositionDeg01(deg01, false)) deg01 = 0;

    if (isSsiEncType(_cfg)) {
      if (_cfg.store) {
        (void)_cfg.store->saveSsiTurn(_cfg.encoderAxis->getSsiTurn(), deg01);
      }
      return deg01;
    }

    if (_cfg.store) {
      if (_cfg.store->isPosHomeValid()) {
        (void)_cfg.store->savePosSnapshot((int32_t)actualCounts, deg01);
      } else {
        const uint8_t ect = safeU8(_cfg.encTypeU8, 1);
        const int32_t cpr = (ect == (uint8_t)ENCTYPE_MOTOR_AXIS)
            ? safeI32(_cfg.homeExpectedCountsMotor, 0)
            : safeI32(_cfg.homeExpectedCountsRing, 0);
        const int32_t bl = safeI32(_cfg.backlashDeg01, 0);
        (void)_cfg.store->savePosHome(
            ect, cpr > 0 ? cpr : 0, bl, 0, (int32_t)actualCounts, deg01);
      }
    }
    if (_homing) _homing->setReferenced(true);
    return deg01;
  };

  auto applyEncoderCounts = [&](int32_t nv, const char* nakCmd) -> bool {
    if (isSsiEncType(_cfg)) {
      const int32_t cpr = _cfg.encoderAxis->getCountsPerRevActual();
      if (nv < 0 || cpr <= 0 || nv >= (int32_t)(2 * cpr)) {
        if (shouldReply) sendNak(f.master, nakCmd, "BADVAL");
        return false;
      }
      const uint8_t turn = (nv >= cpr) ? 1 : 0;
      const long pos = (long)(nv - (int32_t)turn * cpr);
      _cfg.encoderAxis->loadSsiTurn(turn);
      _cfg.encoderAxis->setCounts(pos);
      return true;
    }
    _cfg.encoderAxis->setCounts((long)nv);
    return true;
  };

  // SETENCCOUNT — Counts live setzen; Winkel folgt aus CPR; beides in FRAM
  // Checksumme: (src+dst)*100 + count*100
  // Beispiel Master=0, Slave=20, Counts=12345: #0:20:SETENCCOUNT:12345:12365$
  if (cmd == "SETENCCOUNT") {
    if (!_cfg.encoderAxis) {
      if (shouldReply) sendNak(f.master, "SETENCCOUNT", "NOHW");
      return;
    }
    if (isInclinoEncType(_cfg) || isHh12EncType(_cfg)) {
      if (shouldReply) sendNak(f.master, "SETENCCOUNT", "ENCTYPE");
      return;
    }

    const int32_t nv = parseI32Param(f.params);
    if (!applyEncoderCounts(nv, "SETENCCOUNT")) return;

    const long actual = isSsiEncType(_cfg)
        ? _cfg.encoderAxis->getCountsExtended()
        : _cfg.encoderAxis->getCountsDefault();
    (void)persistEncoderPosAfterSet(actual);

    // ACK = gesetzte Counts; Winkel folgt aus CPR → mit GETPOSDG prüfen
    if (shouldReply) sendAck(f.master, "SETENCCOUNT", String((long)actual));
    serialEventState("SETENCCOUNT");
    return;
  }

  // SETPOSHERE — "Hier ist Winkel X": passende Counts setzen + FRAM
  // Typ 5: Soft-Zero so setzen, dass aktuelle Rohposition = X°.
  // Braucht gültiges CPR (SETENCCRI/SETENCCAX) und SETMAXDG.
  // Checksumme wie SETPOSDG. Beispiel 0° Master=0 Slave=20: #0:20:SETPOSHERE:0,00:20$
  if (cmd == "SETPOSHERE") {
    if (!_cfg.encoderAxis) {
      if (shouldReply) sendNak(f.master, "SETPOSHERE", "NOHW");
      return;
    }
    if (isInclinoEncType(_cfg)) {
      if (shouldReply) sendNak(f.master, "SETPOSHERE", "ENCTYPE");
      return;
    }

    const int32_t wantDeg01 = parseDeg01FromParam(f.params);

    if (isHh12EncType(_cfg)) {
      if (!_cfg.encoderAxis->isHh12Valid()) {
        if (shouldReply) sendNak(f.master, "SETPOSHERE", "NOABS");
        return;
      }
      uint16_t raw = 0;
      uint8_t st = 0;
      if (!_cfg.encoderAxis->getHh12Raw(raw, st)) {
        if (shouldReply) sendNak(f.master, "SETPOSHERE", "NOABS");
        return;
      }
      // deltaRaw = wantDeg01 * 4096 / 36000, auf 0..4095
      int32_t want = wantDeg01;
      // Normalisiere in -18000..18000 dann auf 0..36000 für Delta
      while (want < 0) want += 36000;
      while (want >= 36000) want -= 36000;
      const uint16_t delta =
          (uint16_t)(((int64_t)want * 4096LL + 18000LL) / 36000LL) % 4096;
      const bool inv = _cfg.encoderAxis->getInvertDirection();
      uint16_t zero;
      if (inv) {
        // delta = (zero - raw) mod 4096 → zero = (raw + delta) mod 4096
        zero = (uint16_t)((raw + delta) % 4096);
      } else {
        // delta = (raw - zero) mod 4096 → zero = (raw - delta) mod 4096
        zero = (uint16_t)((raw + 4096 - delta) % 4096);
      }
      _cfg.encoderAxis->setHh12ZeroRaw(zero);
      persistHh12Zero(_cfg);
      int32_t deg01 = 0;
      if (!_cfg.encoderAxis->getPositionDeg01(deg01, false)) deg01 = wantDeg01;
      if (shouldReply) sendAck(f.master, "SETPOSHERE", formatDeg01ToString(deg01));
      serialEventState("SETPOSHERE_HH12");
      return;
    }

    int32_t counts = 0;
    if (!_cfg.encoderAxis->deg01ToCountsExtended(wantDeg01, counts)) {
      if (shouldReply) sendNak(f.master, "SETPOSHERE", "BADCPR");
      return;
    }
    if (!applyEncoderCounts(counts, "SETPOSHERE")) return;

    const long actual = isSsiEncType(_cfg)
        ? _cfg.encoderAxis->getCountsExtended()
        : _cfg.encoderAxis->getCountsDefault();
    const int32_t deg01 = persistEncoderPosAfterSet(actual);

    if (shouldReply) sendAck(f.master, "SETPOSHERE", formatDeg01ToString(deg01));
    serialEventState("SETPOSHERE");
    return;
  }

  // SETENCZERO — Typ 1/2 Soft-Zero; Typ 3 SSI-HW-Zero; Typ 4 NAK; Typ 5 Soft-Zero
  if (cmd == "SETENCZERO") {
    if (!_cfg.encoderAxis) {
      if (shouldReply) sendNak(f.master, "SETENCZERO", "NOHW");
      return;
    }
    if (isInclinoEncType(_cfg)) {
      if (shouldReply) sendNak(f.master, "SETENCZERO", "ENCTYPE");
      return;
    }
    if (isHh12EncType(_cfg)) {
      if (!_cfg.encoderAxis->setEncZero()) {
        if (shouldReply) sendNak(f.master, "SETENCZERO", "NOABS");
        return;
      }
      persistHh12Zero(_cfg);
      if (shouldReply) sendAck(f.master, "SETENCZERO", "1");
      serialEventState("SETENCZERO_HH12");
      return;
    }
    if (isSsiEncType(_cfg)) {
      if (!_cfg.encoderAxis->setEncZero()) {
        if (shouldReply) sendNak(f.master, "SETENCZERO", "NOHW");
        return;
      }
      // Turn-Zaehler mit zuruecksetzen und in FRAM persistieren
      _cfg.encoderAxis->loadSsiTurn(0);
      if (_cfg.store) {
        int32_t deg01 = 0;
        if (!_cfg.encoderAxis->getPositionDeg01(deg01)) deg01 = 0;
        _cfg.store->saveSsiTurn(0, deg01);
      }
    } else {
      _cfg.encoderAxis->setCountsZero();
    }
    if (shouldReply) sendAck(f.master, "SETENCZERO", "1");
    serialEventState("SETENCZERO");
    return;
  }

  // GETHH12STAT — Diagnose Typ 5: raw;status;valid;errCount;zeroRaw
  if (cmd == "GETHH12STAT") {
    if (!isHh12EncType(_cfg) || !_cfg.encoderAxis) {
      if (shouldReply) sendNak(f.master, "GETHH12STAT", "NOTHH12");
      return;
    }
    uint16_t raw = 0;
    uint8_t st = 0;
    (void)_cfg.encoderAxis->getHh12Raw(raw, st);
    const int valid = _cfg.encoderAxis->isHh12Valid() ? 1 : 0;
    const uint32_t err = _cfg.encoderAxis->getHh12ErrCount();
    const uint16_t zero = _cfg.encoderAxis->getHh12ZeroRaw();
    if (shouldReply) {
      sendAck(f.master, "GETHH12STAT",
              String((unsigned)raw) + ";" + String((unsigned)st) + ";" +
                  String(valid) + ";" + String((unsigned long)err) + ";" +
                  String((unsigned)zero));
    }
    return;
  }

  // GETENCTURN / SETENCTURN — SSI-Umdrehungszähler (0/1) für Bereich >360°
  if (cmd == "GETENCTURN") {
    if (!isSsiEncType(_cfg) || !_cfg.encoderAxis) {
      if (shouldReply) sendNak(f.master, "GETENCTURN", "NOTSSI");
      return;
    }
    if (shouldReply) sendAck(f.master, "GETENCTURN", String((int)_cfg.encoderAxis->getSsiTurn()));
    return;
  }

  if (cmd == "SETENCTURN") {
    if (!isSsiEncType(_cfg) || !_cfg.encoderAxis) {
      if (shouldReply) sendNak(f.master, "SETENCTURN", "NOTSSI");
      return;
    }
    const uint32_t v = parseU32Param(f.params);
    if (v > 1) {
      if (shouldReply) sendNak(f.master, "SETENCTURN", "BADVAL");
      return;
    }
    _cfg.encoderAxis->loadSsiTurn((uint8_t)v);
    if (_cfg.store) {
      int32_t deg01 = 0;
      if (_cfg.encoderAxis->getPositionDeg01(deg01)) {
        _cfg.store->saveSsiTurn((uint8_t)v, deg01);
      } else {
        _cfg.store->saveSsiTurn((uint8_t)v, 0);
      }
    }
    if (shouldReply) sendAck(f.master, "SETENCTURN", "1");
    serialEventState("SETENCTURN");
    return;
  }

  // ------------------------------------------------------------------------
  // PWM-Max persistent + runtime
  // ------------------------------------------------------------------------
  if (cmd == "GETMAXPWM") {
    const float v = (_cfg.pwmMaxAbsStored) ? *_cfg.pwmMaxAbsStored : 0.0f;
    if (shouldReply) sendAck(f.master, "GETMAXPWM", formatFloatComma(v, 1));
    return;
  }

  if (cmd == "SETMAXPWM") {
    // Waehrend einer laufenden SETCAL-Kalibrierfahrt steuert die Firmware die
    // Laufzeit-PWM selbst (3 Stufen) - ein SETMAXPWM wuerde das stoeren.
    if (_loadMon && _loadMon->isCalibrationRunning()) {
      if (shouldReply) sendNak(f.master, "SETMAXPWM", "BUSY_CAL");
      return;
    }

    const float v = clampPercent(parseFloatParam(f.params));

    // persistent speichern
    persistPutFloat("maxp", _cfg.pwmMaxAbsStored, v);

    // runtime ebenfalls sofort uebernehmen
    if (_cfg.pwmMaxAbsRuntime) *_cfg.pwmMaxAbsRuntime = v;

    if (shouldReply) sendAck(f.master, "SETMAXPWM", "1");
    serialEventState("SETMAXPWM");
    return;
  }

  // ------------------------------------------------------------------------
// PWM runtime-only (nicht speichern)
// ------------------------------------------------------------------------
// GETPWM: aktueller Laufzeitwert fuer PWM-Max (kann ueber SETPWM geaendert werden).
// Hinweis: Dieser Wert wird NICHT in Preferences gespeichert und geht nach Neustart verloren.
if (cmd == "GETPWM") {
  float v = 0.0f;
  if (_cfg.pwmMaxAbsRuntime) {
    v = *_cfg.pwmMaxAbsRuntime;
  } else if (_cfg.pwmMaxAbsStored) {
    // Fallback: falls keine Runtime-Variable konfiguriert wurde.
    v = *_cfg.pwmMaxAbsStored;
  }
  if (shouldReply) sendAck(f.master, "GETPWM", formatFloatComma(v, 1));
  serialEventState("GETPWM");
  return;
}

// SETPWM: setzt nur den Laufzeitwert (ohne Speichern).
if (cmd == "SETPWM") {
  // Waehrend einer laufenden SETCAL-Kalibrierfahrt steuert die Firmware die
  // Laufzeit-PWM selbst (3 Stufen) - ein SETPWM wuerde das stoeren.
  if (_loadMon && _loadMon->isCalibrationRunning()) {
    if (shouldReply) sendNak(f.master, "SETPWM", "BUSY_CAL");
    return;
  }

  const float v = clampPercent(parseFloatParam(f.params));

  if (!_cfg.pwmMaxAbsRuntime) {
    if (shouldReply) sendNak(f.master, "SETPWM", "NORUNTIME");
    serialEventState("SETPWM");
    return;
  }

  // Nur Laufzeitwert, nicht speichern (geht nach Neustart verloren)
  *_cfg.pwmMaxAbsRuntime = v;

  if (shouldReply) sendAck(f.master, "SETPWM", formatFloatComma(v, 1));
  serialEventState("SETPWM");
  return;
}

  // ------------------------------------------------------------------------
  // Unbekannt
  // ------------------------------------------------------------------------
  if (shouldReply) sendNak(f.master, cmd, "NOTIMPL");
}
