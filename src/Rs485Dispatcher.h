#pragma once

#include <Arduino.h>

#include "EncoderAxis.h"
#include "Rs485Proto.h"

// Vorwaertsdeklarationen, damit wir die Header nicht unnoetig ueberall ziehen.
class HalBoard;
class SafetyMonitor;
class HomingController;
class MotionController;
class MotorMcpwm;
class RotorStore;
class LoadMonitor;
class TempSensors;

// ============================================================================
// Rs485DispatcherConfig
// ============================================================================
// Diese Struktur kapselt alle "externen" Parameter, die der Dispatcher braucht.
// Ziel: Der Dispatcher bleibt in .h/.cpp und die .ino bleibt schlank.
//
// WICHTIG:
// - Viele Werte sind absichtlich als Zeiger implementiert.
//   Damit kann man spaeter (z.B. per EEPROM/RS485) Parameter zur Laufzeit aendern,
//   ohne dass der Dispatcher neue Werte kopieren muss.
// ============================================================================
struct Rs485DispatcherConfig {
  // Eigene Slave-ID (Zeiger auf z.B. g_slaveId)
  uint8_t* ownSlaveId = nullptr;

  // Rotor-Typ: reine Identifikation fuer die Steuerung.
  // - 1 = Rotation/Azimut (Default)
  // - 2 = Elevation 90 Grad
  // - 3 = Elevation 180 Grad
  // Wird aktuell in dieser Firmware nicht ausgewertet, nur persistiert (NVS "rty")
  // und per GETROTORTYPE/SETROTORTYPE gelesen/geschrieben.
  uint8_t* rotorType = nullptr;

  // Antennen-Auswahl: reine Identifikation/Zustand fuer den Controller,
  // welche der drei Antennen (SETANTNAME1-3) aktuell gewaehlt ist.
  // Werte 1/2/3 (Default 1). Wird von dieser Firmware nicht ausgewertet,
  // nur persistiert (NVS "asel") und per GETASELECT/SETASELECT gelesen/geschrieben.
  uint8_t* antSelect = nullptr;

  // Debug-Schalter (Zeiger auf z.B. g_debug)
  bool* debug = nullptr;

  // Frame-Logging-Schalter (Zeiger auf z.B. g_logRs485Frames)
  bool* logFrames = nullptr;

  // Achsgrenzen (deg01) fuer SETPOSDG-Clamping
  int32_t* axisMinDeg01 = nullptr;
  int32_t* axisMaxDeg01 = nullptr;

  // Bereichs-Offset (Deg01) fuer rechten Endschalter-Versatz (DGOFFSET)
  int32_t* dgOffsetDeg01 = nullptr;

  // Feinjustage-Offset (Deg01) fuer RS485-Winkel (DGCAL): Anzeige = phys + cal
  int32_t* dgCalDeg01 = nullptr;

  // Home-Position (Deg01, PHYSISCH). Ziel, das beim Kommando HOME angefahren
  // wird. Wird per GETHOMEPOS/SETHOMEPOS in Kalibrier-Koordinaten (wie
  // GETPOSDG/SETPOSDG) gelesen/geschrieben, NVS-Key "hpos".
  int32_t* homePosDeg01 = nullptr;

  // Homing-Kick-Retry (optional)
  // - tries/nextMs werden vom Dispatcher gesetzt, die Loop-Logik bleibt in der .ino.
  uint8_t*  homingKickTries = nullptr;
  uint32_t* homingKickNextMs = nullptr;
  uint32_t* homingKickSpacingMs = nullptr;
  uint8_t*  homingKickMaxTries = nullptr;

  // ----------------------------------------------------------
  // Persistente Parameter (werden per RS485 SET/GET gesetzt/gelesen)
  // ----------------------------------------------------------
  RotorStore* store = nullptr;    // FRAM-Persistenz (RotorStore)

  float*    homeFastPwmPercent = nullptr;
  float*    homeBackoff        = nullptr;
  bool*     homeReturnToZero   = nullptr;
  uint32_t* homeTimeoutMs      = nullptr;
  // Homing: Skalierung Backlash-Messung -> Motion b (0.1..1.0, typ. 0.5). NVS bms.
  float*    homeBacklashMeasScale = nullptr;

  uint32_t* posTimeoutMs      = nullptr;

  float*    handSpeedPercent   = nullptr;

  uint32_t* cmdTimeoutMs      = nullptr;

  // JOG-Watchdog: wenn innerhalb dieser Zeit (ms) kein neuer JOG:1/JOG:2
  // kommt, wird weich gestoppt (wie STOP). Default 500, NVS "jogt".
  uint32_t* jogTimeoutMs      = nullptr;

  uint32_t* isSoftWarnMv      = nullptr;
  uint32_t* isHardStopMv      = nullptr;

  // Details Stromueberwachung
  uint32_t* isGraceMs         = nullptr;
  uint32_t* isHardHoldMs      = nullptr;
  uint8_t*  isFilterLen       = nullptr;

  int32_t*  arriveTolDeg01    = nullptr;

  float*    rampDistDeg        = nullptr;

  float*    minPwm             = nullptr;

  uint32_t* stallTimeoutMs    = nullptr;

  // Stall-Parameter (Blockade-Erkennung)
  bool*     stallMonitorEnabled = nullptr;
  float*    minStallPwm         = nullptr;
  uint32_t* stallMinCounts      = nullptr;

  // Homing: SEEK-MIN PWM (separat, weil nicht identisch zu Fast/Backoff)
  float*    homeSeekMinPwmPercent = nullptr;

  // Homing/Encoder: Erwartete Counts fuer 360deg (je Encoder-Variante)
  // Hinweis:
  // - Diese Parameter wirken beim aktuellen Projekt erst nach einem Neustart,
  //   weil sie in setup() in die Homing-Rampen-Skalierung einfliessen.
  int32_t*  homeExpectedCountsRing  = nullptr;
  int32_t*  homeExpectedCountsMotor = nullptr;

  // EncoderType (1=MOTOR_AXIS, 2=RING_OUTPUT, 3=ABSOLUTE_SSI, 4=INCLINO, 5=HH12).
  uint8_t*  encTypeU8 = nullptr;

  // Anzahl Endschalter: 0=keine, 1=ein Kontakt (L||R), 2=zwei Kontakte.
  uint8_t*  endstopCount = nullptr;

  // Encoder-/Motor-/Endschalter-Invert (FRAM flags bit2..4)
  bool*     encInvert = nullptr;  // Typ 1/2/3/5; Typ 4 → NAK ENCTYPE
  bool*     motInvert = nullptr;  // PWM-Polaritaet (alle Typen)
  bool*     endSwap   = nullptr;  // Endschalter L/R logisch tauschen
  bool*     endInv    = nullptr;  // Endschalter aktiv HIGH (1) / aktiv LOW (0, Default)

  // Typ 5 Soft-Zero / INC-Pipeline (FRAM Runtime)
  uint16_t* hh12ZeroRaw = nullptr;
  bool*     hh12ZeroValid = nullptr;
  uint16_t* hh12MountDeg = nullptr;  // 0/90/180/270
  int32_t*  hh12CalDeg01 = nullptr;
  bool*     hh12Lim180 = nullptr;

  // Getriebespiel (Deg01), fuer manuelle Referenz ohne Homing.
  int32_t*  backlashDeg01 = nullptr;

  // EncoderAxis (fuer SSI-/HH12-Referenzpruefung bei ENCTYPE=3/5)
  EncoderAxis* encoderAxis = nullptr;

  // Motor (SETMOTINV → setPolarityInvert)
  MotorMcpwm* motor = nullptr;

  // Neustart-Anforderung (z.B. nach Aenderung EncoderType/EncoderCounts).
  // Wird von Rs485Dispatcher gesetzt, der eigentliche ESP.restart() erfolgt in loop().
  bool*     restartRequested = nullptr;
  uint32_t* restartAtMs      = nullptr;

  // SoftAP-Web-UI (nicht persistent; nach Reboot aus).
  // SETWLAN:1/0 setzt *wlanWanted; GETWLAN liest *wlanActive (webUiIsActive).
  bool*     wlanWanted = nullptr;
  bool*     wlanActive = nullptr;

  // Service-JOG (nicht persistent): JOG ohne Ref/Encoder-Gueltigkeit, Stall aus.
  // SETSRVJOG/GETSRVJOG; Web-Setup nutzt denselben Flag.
  bool*     serviceJog = nullptr;

  // Setup-Modus (nicht persistent): SETSETUP/GETSETUP.
  // JOG auch unter Amin / ueber Amax; Unref + Stall aus (wie Service-JOG).
  bool*     setupMode = nullptr;

  // PWM-Max: runtime (SETPWM) und persistent (SETMAXPWM)
  float*    pwmMaxAbsRuntime   = nullptr;  // wird von Motion genutzt (Geschwindigkeit)
  float*    pwmMaxAbsStored    = nullptr;  // in Preferences gespeichert (Default nach Neustart)

  // ----------------------------------------------------------
  // Anemometer (Windmesser)
  // ----------------------------------------------------------
  // Offset in km/h (kann negativ/positiv sein), wird in Preferences gespeichert.
  float*    anemoOffsetKmh     = nullptr;

  // Masthoehe in Metern (0..9999), persistent FRAM Runtime + NVS-Migration "mast".
  // GETMASTHEIGHT / SETMASTHEIGHT
  float*    mastHeightM        = nullptr;

  // ----------------------------------------------------------
  // Windrichtung (RS485 Sensor)
  // ----------------------------------------------------------
  // Global Enable/Disable fuer Wind- & Richtungssensor.
  // - true : Sensor wird gepollt, GETANEMO/GETWINDDIR liefern echte Werte
  // - false: keine Abfragen, GETANEMO/GETWINDDIR liefern immer 0
  bool*     windEnable         = nullptr;

  // Offset in Grad (kann negativ/positiv sein), wird in Preferences gespeichert.
  // Wird in HalBoard direkt in die RS485_Anemometer-Lib durchgereicht.
  float*    windDirOffsetDeg   = nullptr;

  // Antennen-Versatz 1..3 in Grad.
  // Diese Werte werden nur im Rotor persistent gespeichert und per RS485 bereitgestellt.
  // Zulaessiger Bereich: 0,0 .. 360,0 Grad.
  float*    antOffset1Deg      = nullptr;
  float*    antOffset2Deg      = nullptr;
  float*    antOffset3Deg      = nullptr;

  // Frei gespeicherte Winkel 1..3 in Grad.
  // Diese Werte werden nur im Rotor persistent gespeichert und per RS485 bereitgestellt.
  // Zulaessiger Bereich: 0,0 .. 360,0 Grad.
  float*    angle1Deg          = nullptr;
  float*    angle2Deg          = nullptr;
  float*    angle3Deg          = nullptr;

  // Antennen-Display-Preset (o.ae.) 1..3: nur persistent, 0/1.
  // NVS Keys: ad1, ad2, ad3
  bool*     antDp1             = nullptr;
  bool*     antDp2             = nullptr;
  bool*     antDp3             = nullptr;

  // Antennen-Display-Zahlen 1..3 (0..99999), NVS Keys di1, di2, di3
  uint32_t* antDis1            = nullptr;
  uint32_t* antDis2            = nullptr;
  uint32_t* antDis3            = nullptr;

  // Antennennamen 1..3 (max. 9 Zeichen), NVS Keys an1, an2, an3.
  // Reine Identifikation fuer den Controller/Master, wird vom Rotor selbst
  // nicht ausgewertet. Abfragbar/setzbar per GETANTNAME1-3/SETANTNAME1-3.
  String* antName1             = nullptr;
  String* antName2             = nullptr;
  String* antName3             = nullptr;

  // ----------------------------------------------------------
  // Temperatur / LoadMonitor / Kalibrierung
  // ----------------------------------------------------------
  float*   tempWarnAmbientC = nullptr;
  float*   tempWarnMotorC   = nullptr;

  // Temperatur-Sensoren: logische Zuordnung tauschen (Device0/Device1)
  // - false: Umgebung=Device0, Motor=Device1
  // - true : Umgebung=Device1, Motor=Device0
  bool*    tempSwapSensors = nullptr;

  float*   calIgnoreRampDeg = nullptr;
  float*   calRampDeg       = nullptr;
  float*   statMinMoveDeg   = nullptr;
  float*   accIgnoreRampDeg = nullptr;

  float*   coldTempDegC       = nullptr;
  float*   coldExtraDragPct   = nullptr;

  float*   dragWarnPct        = nullptr;
  float*   dragWarnBinsPct    = nullptr;
  uint8_t* dragPersistMoves   = nullptr;

  float*   windPeakPct        = nullptr;
  float*   windCoherenceMin   = nullptr;

  // Ziel-PWM der 3 automatischen Kalibrierstufen (SETCAL), einstellbar per
  // SETCALPWM1-3/GETCALPWM1-3. NVS Keys cpw1/cpw2/cpw3. Default 40/70/100.
  // Muessen aufsteigend bleiben (Mindestabstand 5%), siehe SETCALPWM1-3 in
  // Rs485Dispatcher.cpp.
  float*   calStagePwm1       = nullptr;
  float*   calStagePwm2       = nullptr;
  float*   calStagePwm3       = nullptr;
};

// ============================================================================
// Rs485Dispatcher
// ============================================================================
// Nimmt eingehende RS485-Frames entgegen und verteilt sie auf die Module
// (Safety/Homing/Motion/Load/Temp).
// ==========================================================================
class Rs485Dispatcher {
public:
  Rs485Dispatcher() = default;

  // Muss in setup() einmalig aufgerufen werden.
  void begin(Rs485Proto* proto,
             HalBoard* board,
             SafetyMonitor* safety,
             HomingController* homing,
             MotionController* motion,
             LoadMonitor* loadMon,
             TempSensors* temps,
             const Rs485DispatcherConfig& cfg);

  // Pollt RS485 und dispatcht anstehende Frames (pro Aufruf begrenzt, damit loop()/Motion
  // nicht durch Busflut verhungern).
  void update(uint32_t nowMs);

  // Optional: Homing-Kick-Retry State-Maschine.
  void updateHomingKickRetry(uint32_t nowMs);

  // Verarbeitung eines einzelnen Frames (loggen + dispatchen).
  void onFrame(const Rs485Frame& f, uint32_t nowMs);

  // Lokaler Dispatch (SoftAP-Web): kein Bus-TX, Antwort in outParams.
  // Rueckgabe true = ACK, false = NAK (outParams = Reason bzw. ACK-Payload).
  bool dispatchLocal(const char* cmd, const char* params, String& outParams, uint32_t nowMs);

  // Fehlermeldung als Broadcast senden (z.B. bei Safety-Fault).
  void sendErrBroadcast(uint8_t errCode);

  // ----------------------------------------------------------
  // Deadman / Keepalive
  // ----------------------------------------------------------
  // Zeitpunkt des letzten gueltigen Kommandos vom Master (jede Anfrage zaehlt als Keepalive).
  // Wird in der .ino fuer die Safety-Timeout-Ueberwachung verwendet.
  uint32_t getLastGetPosCmdMs() const { return _lastGetPosCmdMs; }

private:
  // Kommandos
  void handleCommand(const Rs485Frame& f, uint32_t nowMs);

  // Senden (Antwort-SRC: _replySrc, sonst ownSlaveId)
  void sendAck(uint8_t master, const String& cmd, const String& params);
  void sendNak(uint8_t master, const String& cmd, const String& params);

  // Nach ID-Wechsel: alte Adresse kurz weiter akzeptieren (Master-SETID an alte ID).
  bool isIdAliasActive(uint8_t id, uint32_t nowMs) const;
  void armIdAlias(uint8_t oldId, uint32_t nowMs);

  // Debug / Logging
  void logRs485FrameToSerial(const Rs485Frame& f);
  void serialEventState(const char* tag);

  // Homing-Kick
  void requestHomingKick(uint32_t nowMs, const char* reason);
  void processErrBroadcastRetry(uint32_t nowMs);

  // Letzte logische Position fuer Multi-Turn-Unwind (FRAM + Encoder), -1 = unbekannt.
  int32_t resolveHomingLastDeg01() const;
  void startHomingWithUnwindHint();

  // JOG: wenn innerhalb jogTimeoutMs kein neuer JOG:1/2 kommt -> weich stoppen
  void updateJogWatchdog(uint32_t nowMs);

  // Parser
  int32_t parseDeg01FromParam(const String& p) const;

  // Formatter
  String formatDeg01ToString(int32_t deg01) const;

private:
  Rs485Proto* _rs485 = nullptr;
  HalBoard* _board = nullptr;
  SafetyMonitor* _safety = nullptr;
  HomingController* _homing = nullptr;
  MotionController* _motion = nullptr;
  LoadMonitor* _loadMon = nullptr;
  TempSensors* _temps = nullptr;
  Rs485DispatcherConfig _cfg;

  // Deadman: letzter gueltiger Befehl vom Master (jedes Kommando zaehlt als Keepalive)
  uint32_t _lastGetPosCmdMs = 0;

  // JOG Dauer-Richtungsfahrt: aktiv solange Master JOG:1/JOG:2 wiederholt sendet
  bool     _jogActive = false;
  uint8_t  _jogDir = 0;           // 1 = Richtung amin, 2 = Richtung amax
  uint32_t _lastJogCmdMs = 0;

  // SoftAP/local dispatch: ACK/NAK abfangen, RS485-TX unterdruecken
  bool   _localCapture = false;
  bool   _localWasNak = false;
  String _localParams;

  // ERR-Retry: nach Fault-Eintritt 3x senden (sofort + 2 Retries)
  uint8_t _errRetryCode = 0;
  uint8_t _errRetriesRemaining = 0;
  uint32_t _errRetryNextMs = 0;

  // Merker fuer Kick-Retry: clearHomeValid() loescht FRAM-deg01, Unwind-Hinweis bleibt.
  int32_t _homingLastKnownDeg01 = -1;

  // ID-Alias nach SETID/SETROTORID (ms absolut, 0 = inaktiv)
  uint8_t  _idAliasPrev = 0;
  uint32_t _idAliasUntilMs = 0;
  // Antwort-SRC fuer gerichtete Frames (inkl. Alias-Adresse)
  uint8_t  _replySrc = 0;
};
