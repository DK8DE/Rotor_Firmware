#include <Arduino.h>
#include <cmath>
#include <math.h>
#include <string.h>

#include <Preferences.h>
#include <Wire.h>

#include "HalBoard.h"
#include "MotorMcpwm.h"
#include "Rs485Proto.h"
#include "Rs485Dispatcher.h"
#include "Version.h"

#include "EncoderAxis.h"
#include "TempSensors.h"
#include "LoadMonitor.h"
#include "RotorStore.h"
#include "Fm24cl16b.h"

#include "HomingController.h"
#include "SafetyMonitor.h"
#include "MotionController.h"
#include "web_ui.h"
#include "web_app_api.h"
#include <WiFi.h>
#include <esp_mac.h>

// ============================================================================
// Hardware
// ============================================================================
#define PWM_GPIO_IN1 6
#define PWM_GPIO_IN2 7
#define ENABLE_GPIO 21
#define PWM_FREQUENCY_HZ 21000

#define ENC_PIN_A 10
#define ENC_PIN_B 11
#define ENC_PIN_Z 5
#define ENC_Z_ACTIVE_HIGH true

// SSI-Absolutencoder (ENCTYPE=3) — RD130 TWK KBE58
#define ENC_SSI_CLOCK_PIN 8
#define ENC_SSI_DATA_PIN  9
#define ENC_SSI_ZERO_PIN  4

// HH12 / AS5045 (ENCTYPE=5) — nutzt dieselben GPIOs wie PCNT A/B/Z (exklusiv)
#define ENC_HH12_CLK_PIN  10
#define ENC_HH12_DATA_PIN 11
#define ENC_HH12_CS_PIN   5

// ============================================================================
// RS485
// ============================================================================
// RS485 Slave-ID dieses Geraets.
// Muss zum Master passen. Beispiel: Master erwartet Slave 20 -> hier 20 setzen.
static uint8_t g_slaveId = 20;

// Persistenz auf FM24CL16B (I2C-FRAM). NVS nur noch fuer einmalige Migration.
static RotorStore g_store;
static bool g_storeOk = false;

// RS485 UART Baudrate. Muss bei Master und Slave identisch sein.
// 115200 ist ein guter Standard; hoeher = weniger Latenz, aber stoeranfaelliger bei schlechter Leitung.
static const uint32_t RS485_BAUD = 115200;

// RS485 Sende-Timing (Bus-Ruhe vor/nach TX).
// THVD1406DR schaltet TX/RX automatisch; TPRE/TPOST bleiben als kurze
// Inter-Frame-Pausen gegen Kollisionen auf dem Halbduplex-Bus.
static const uint16_t RS485_TPRE_US  = 550;
static const uint16_t RS485_TPOST_US = 550;

// Groesserer HardwareSerial-RX-Puffer fuer Serial1.
// Der Wert wird absichtlich VOR rs485.begin() gesetzt, damit die UART auch bei
// kurzen Burst-Phasen mehrere Telegramme puffern kann, waehrend der RX-Task sie
// in Ruhe in die Software-Queue uebernimmt.
static const size_t RS485_RX_BUFFER_BYTES = 2048;

// RS485 Frames mitloggen (Serial Debug). Zum Tuning/Fehlersuche sinnvoll, spaeter ggf. false setzen.
static bool g_logRs485Frames = false;

// ============================================================================
// Debug
// ============================================================================
// Debug-Ausgaben auf Serial (USB).
// true = viele Statuszeilen; kann Loop verlangsamen.
// Wenn Regelung komisch wirkt: testweise false setzen (Debug kann Timing beeinflussen).
static bool g_debug = false;

// ============================================================================
// Neustart (wird durch RS485 SET-Kommandos angefordert)
// ============================================================================
// Manche Parameter wirken erst sauber nach setup() (EncoderType / ExpectedCounts).
// Der Rs485Dispatcher setzt diese Flags, der eigentliche Neustart passiert in loop()
// (mit kurzer Verzoegerung, damit die ACK-Nachricht sicher rausgeht).
static bool g_restartRequested = false;
static uint32_t g_restartAtMs = 0;

// SoftAP-Web-UI (SETWLAN); nach Reboot immer aus, nicht in FRAM/NVS.
static bool g_wlanWanted = false;
static bool g_wlanActive = false;

// Service-JOG (nicht persistent): JOG ohne Ref/Stall; nach Reboot/SoftAP-Ende aus.
static bool g_serviceJog = false;

// Setup-Modus (nicht persistent): SETSETUP — JOG ohne Achsgrenzen (auch negativ).
static bool g_setupMode = false;

// ============================================================================
// Einheiten-Konventionen (wichtig fuer alle Einstellwerte)
// ============================================================================
// - "Deg01" bedeutet Grad * 100  ->  1 Deg01 = 0,01deg
//   Beispiel: 2000 Deg01 = 20,00deg
// - PWM/Speed in Prozent (%):
//   * Bei den PWM-Werten sind 0..100 gemeint (Vorzeichen kommt durch Fahrtrichtung).
// - Geschwindigkeiten sind in deg/s (Grad pro Sekunde).
//
// Tipp zum Tuning:
// - Wenn Bewegungen "hart" wirken: Rampenlaenge (g_rampDistDeg) erhoehen und/oder g_posKpSpeedPerDeg senken.
// - Wenn es zu traege wird: Rampenlaenge verringern oder Kp erhoehen (vorsichtig, sonst Schwingen).

// ============================================================================
// Achsenbereich / Wrap
// ============================================================================
// Wrap/Modulo-Verhalten der Achse.
// FALSE (gewuenscht): Achse hat harte Grenzen (g_axisMinDeg01..g_axisMaxDeg01), keine 0/360deg-Ueberlaeufe.
// TRUE waere nur sinnvoll bei Endlos-Achse ohne Endschalter/Anschlaege.
static bool g_axisWrapEnabled = false;

// Gueltiger Positionsbereich (in Deg01) fuer Plausibilisierung/Endstop-Restrict.
// Beispiel: 0..36000 = 0..360deg.
// Bei mechanischen Limits entsprechend enger setzen.
static int32_t g_axisMinDeg01 = 0;

// Oberes Achsenlimit (in Deg01). Siehe g_axisMinDeg01.
static int32_t g_axisMaxDeg01 = 36000;
// Aktuelle logische Position fuer Safety Multi-Turn-Endschalter (Typ 1/2, amax>360).
static int32_t g_safetyPosDeg01 = 0;

// Bereichs-Offset (Deg01) fuer mechanischen Versatz des rechten Endschalters.
//
// Problem:
// - Linker Endschalter definiert 0,00deg.
// - Rechter Endschalter kann mechanisch zu spaet ausloesen, z.B. erst bei 362,50deg.
//
// Ziel:
// - Reale Endschalterstrecke kann z.B. 362,50deg betragen.
// - Logischer Arbeitsbereich soll jedoch 0..360,00deg bleiben.
// - UND: "0" soll nicht in den linken Endschalter fahren.
//
// Umsetzung:
// - Wir legen den logischen Bereich symmetrisch in die reale Endschalterstrecke.
//   Beispiel off=2,50deg:
//     links 1,25deg Abstand, rechts 1,25deg Abstand.
// - Das passiert rein in der Umrechnung Counts<->Deg01 (EncoderAxis), Homing
//   selbst arbeitet weiterhin in Counts.
//
// Konvention:
// - Deg01: Grad * 100  ->  2,50deg = 250
//
// Wirkung:
// - Der Offset wird in EncoderAxis als Skalierungs-Korrektur umgesetzt
//   (Counts<->Deg01) und ist damit unabhaengig vom verwendeten Encoder (160k/50k).
//
// RS485:
// - SETDGOFFSET:<wert> (z.B. 2,50)  -> sofort wirksam + persistiert (Preferences)
// - GETDGOFFSET -> aktuellen Wert
static int32_t g_dgOffsetDeg01 = 250;

// Feinjustage-Offset (Deg01) fuer RS485-Winkel (GETPOSDG/SETPOSDG).
// Anzeige = physisch + dgCal; SETPOSDG-Ziel wird intern um dgCal zurueckgerechnet.
// Bereich: -360,00 .. +360,00. NVS-Key: "dgcal".
// - SETDGCAL:<wert> / GETDGCAL
static int32_t g_dgCalDeg01 = 0;

// Umkehrspiel/Backlash (in Deg01).
// Wird nach erfolgreichem Homing automatisch gemessen und hier gespeichert.
// Wird bei jedem Richtungswechsel als Offset auf das Ziel addiert, damit die Position nach dem Umkehren stimmt.
// Hinweis: Vor Homing ist der Wert 0, danach typischerweise einige Deg01 (z.B. 10..200).
static int32_t g_backlashDeg01 = 0;

// ============================================================================
// Homing
// ============================================================================
// Homing-PWM (in %):
// - Fast: zuegig Richtung Endschalter fahren, um ihn sicher zu finden.
// - Approach: langsamer, damit der Schaltpunkt reproduzierbar ist.
// - Backoff: vom Endschalter wegfahren (loesen).
// Beispiel: Fast 80..100%, Approach 20..40%, Backoff 20..40%.
static float g_homeFastPwmPercent     = 100.0f;
// SEEK MIN (linker Endschalter) - Fast-Segment:
// Wir wissen am Start nicht, wie weit der linke Endschalter entfernt ist.
// Daher fahren wir nach einer kurzen Anfahr-Rampe mit einem separaten,
// konstanten PWM-Wert weiter, bis der Endschalter erreicht ist.
// Typischer Wert: 50..70% (hier Default 60%).
static float g_homeSeekMinPwmPercent = 60.0f;
// g_homeBackoff (PWM in %)
// Dieser Wert wird fuer den Rueckzug vom Endschalter UND fuer die "Touch"-Fahrten
// (erneutes Einfahren in den Endschalter) verwendet.
//
// Idee:
// - g_minPwm ist die allgemeine Mindest-PWM (Creep/Anlauf), wird auch als Approach genutzt.
// - g_homeBackoff darf (wenn noetig) hoeher sein, damit der Endschalter bei hoher Haftreibung
//   sicher wieder ausgeloest und erneut sauber gedrueckt werden kann.
//
// Typische Werte: 20..40% (je nach Mechanik)
static float g_homeBackoff = 35.0f;

// Homing: nach Referenzfahrt auf 0deg zurueckfahren?
// true = nach Homing ist Position 0deg (Referenz = Nullpunkt).
// false = Position bleibt am Referenzpunkt (Endschalter-Position).
static bool g_homeReturnToZero = true;

// Homing: Skalierung der gemessenen MIN-Backlash-Strecke auf Motion-b (0.1..1.0, typ. 0.5).
// NVS bms; RS485 GETHOMEBLSCALE / SETHOMEBLSCALE. Nach Aenderung SETREF erneut fahren.
static float g_homeBacklashMeasScale = 0.35f;

// Homing-Timeout pro Segment (ms).
// Zu klein -> Homing bricht ab, zu gross -> Fehler wird spaet erkannt.
// Beispiel: bei langsamer Mechanik 60000 ms.
static uint32_t g_homeTimeoutMs = 120000;

// ------------------------------------------------------------
// Homing-Rampen in COUNTS (Encoder-unabhaengig ueber Skalierung)
// ------------------------------------------------------------
// Wir unterscheiden zwei typische Encoder:
// - Ring/Abtrieb: ca. 160000 Counts pro 360deg
// - Motorachse:   ca.  50000 Counts pro 360deg
// Diese Erwartungswerte sollen leicht anpassbar bleiben.
static int32_t g_homeExpectedCountsRing  = 160000;
static int32_t g_homeExpectedCountsMotor = 28600;

// Basiswerte fuer Ring-Encoder (160000 Counts):
// - SEEK MIN: Anfahr-Rampe nach links (minPWM -> g_homeSeekMinPwmPercent)
// - SEEK MAX: Beschleunigungsrampe nach rechts (minPWM -> g_homeFastPwmPercent)
// - SEEK MAX: ab dieser Count-Position wieder auf minPWM abbremsen
static int32_t g_homeSeekMinRampCountsRing     = 5000;
// SEEK MIN: zusaetzliche Abbrems-Rampe NACH Ausloesen von END_MIN.
// Viele Endschalter lassen sich ein Stueck ueberfahren, bevor ein harter Anschlag kommt.
// Dieser Wert ist das "sichere" Ueberfahr-Stueck fuer den Ring-Encoder (160000 Counts/360deg).
// Bei Motor-Encoder wird automatisch skaliert.
// Default: 2000 Counts (Ring) -> ca. 625 Counts bei 50000 Counts/360deg.
static int32_t g_homeSeekMinOverrunCountsRing = 2000;
static int32_t g_homeSeekMaxAccelRampCountsRing = 13300;
static int32_t g_homeSeekMaxDecelStartCountsRing = 150000;

static int32_t g_homeSeekMaxDecelRampCountsRing = 10000;

// Feste CPR-Referenz fuer Skalierung der Homing-Rampen (*_Ring-Werte oben).
// SETENCCRI/SETENCCAX skaliert linear: scale = expectedCounts / k_homeRampScaleBasisCountsRing.
static constexpr int32_t k_homeRampScaleBasisCountsRing = 160000;

// Rueckweg zur 0 (Return-to-Zero) - Rampen in Grad.
// 30deg Anfahr-Rampe, 30deg vor Ziel abbremsen.
static float g_homeReturnRampDeg = 30.0f;

// ============================================================================
// Encoder
// ============================================================================
// Encoder-Typ (muss zur Hardware passen!):
// - ENCTYPE_MOTOR_AXIS:
//     Encoder sitzt auf der Motorachse.
//     -> Das mechanische Umkehrspiel (Getriebe/Spiel) liegt NACH dem Encoder und muss softwareseitig
//        beruecksichtigt werden (Backlash-Kompensation macht hier Sinn).
//     -> Z-Signal kann vorhanden sein, ist aber je nach Encoder/Anbau nicht zwingend.
// - ENCTYPE_RING_OUTPUT:
//     Ring-Encoder sitzt auf der Ausgangsachse.
// - ENCTYPE_ABSOLUTE_SSI:
//     TWK KBE58 SSI auf Pin 8/9, SET0 Pin 4 — kein Homing, Position sofort bekannt.
//     Encoder-Welle und Abtriebsachse laufen 1:1 — ssiAngleScaleNum/Den = 1/1.
// - ENCTYPE_INCLINOMETER:
//     Inklinometer am Wind-RS485 (Serial2 @115200, #GETDG$) — kein Homing, kein Wind.
// - ENCTYPE_HH12:
//     HH12/AS5045 magnetisch (CLK 10, DATA 11, CS 5) — Soft-Zero, Elevation Default 0..90°.
static EncoderType g_encType = ENCTYPE_MOTOR_AXIS;

// Typ 5 Soft-Zero / INC-Pipeline, persistiert in FRAM Runtime
static uint16_t g_hh12ZeroRaw = 0;
static bool g_hh12ZeroValid = false;
static uint16_t g_hh12MountDeg = 0;   // 0/90/180/270
static int32_t g_hh12CalDeg01 = 0;    // SETINCCAL
static bool g_hh12Lim180 = false;

// Rotor-Typ: reine Identifikation fuer die Steuerung (Master), wird aktuell
// in dieser Firmware NICHT ausgewertet/verwendet.
// - 1 = Rotation/Azimut (Default)
// - 2 = Elevation 90 Grad
// - 3 = Elevation 180 Grad
// Persistiert in NVS (Key "rty"), abfragbar/setzbar per GETROTORTYPE/SETROTORTYPE.
static uint8_t g_rotorType = 1;

// Home-Position (Deg01, PHYSISCH — wie amin/amax/dgo).
// Das ist die Position, die beim Befehl HOME angefahren wird (z.B. Parkposition
// beim Abschalten). Wird per GETHOMEPOS/SETHOMEPOS in Kalibrier-Koordinaten
// (wie GETPOSDG/SETPOSDG) gelesen/geschrieben, aber physisch persistiert, damit
// sie bei einer spaeteren DGCAL-Aenderung weiterhin dieselbe physische Stelle meint.
// Default: 0,00° (typischerweise amin).
static int32_t g_homePosDeg01 = 0;

// Antennen-Auswahl: rein Identifikation/Zustand fuer den Controller/Master,
// welche der drei Antennen (siehe SETANTNAME1-3) aktuell gewaehlt ist.
// Wird von dieser Firmware NICHT ausgewertet, nur persistent gespeichert
// (NVS "asel") und per GETASELECT/SETASELECT gelesen/geschrieben.
// Werte: 1, 2 oder 3 (Default 1).
static uint8_t g_antSelect = 1;

// Encoder-Modus (Aufloesung / Entstoerung):
// - ULTRA_MODE_SINGLE:
//     zaehlt alle Pulse (maximale Aufloesung).
// - ULTRA_MODE_HALF:
//     zaehlt jeden zweiten Schritt -> halbe Aufloesung.
// - ULTRA_MODE_FULL:
//     Quadratur / "Vollschritt": zaehlt jeden 4. Puls -> geringste Aufloesung, dafuer am unempfindlichsten gegen Stoerungen.
// Wichtig: Muss zur Verdrahtung/Decoder passen. Falscher Modus -> falsche Schritte/Skalierung.
static UltraEncoderMode g_encMode = ULTRA_MODE_SINGLE;

// ============================================================================
// Bedienung / Defaults
// ============================================================================
// Handspeed (% PWM) fuer lokale Tasterbedienung (links/rechts) ohne Rampe.
// Diese Funktion ist bewusst "hart" (keine Beschleunigungsrampe), damit es sich direkt anfuehlt.
// Beispiel: 15% fuer sehr sanft, 30% fuer zuegig.
static float g_handSpeedPercent  = 35.0f;

// ============================================================================
// Timeouts
// ============================================================================
// Timeout fuer Positionsfahrt (ms).
// Wenn Ziel in dieser Zeit nicht erreicht wird -> Fehler/Abbruch (Safety).
// Beispiel: sehr langsame Fahrt: 120000 ms.
static uint32_t g_posTimeoutMs = 120000;

// Deadman / Keepalive fuer RS485-Betrieb (ms).
// 0 = deaktiviert.
// >0 = waehrend Homing oder Positionsfahrt gilt:
//      - Deadman darf NUR dann zuschlagen, wenn WAEHREND EINER BEWEGUNG
//        (PWM != 0 angefordert) laenger als X ms kein gueltiges Kommando
//        vom Master empfangen wurde.
//      - In Haltephasen (PWM ~ 0) soll es keinen Timeout geben.
// Beispiel: 2000 -> 2 Sekunden ohne Poll waehrend Bewegung => SE_TIMEOUT.
static uint32_t g_cmdTimeoutMs = 3000;

// JOG-Watchdog (ms): wenn Master JOG:1/JOG:2 nicht mehr wiederholt sendet,
// stoppt die Dauer-Richtungsfahrt weich (wie STOP). 0 = Watchdog aus.
// Einstellbar per SETJOGTOUT/GETJOGTOUT, NVS "jogt".
static uint32_t g_jogTimeoutMs = 500;

// ============================================================================
// Safety
// ============================================================================
// Endstop-/Achslimit-Restriktion.
// true = Bewegungen werden auf [axisMin..axisMax] begrenzt und Endstop-Zustaende werden sicher behandelt.
// false = nur fuer spezielle Tests (nicht empfohlen).
static bool g_restrictEndstops = true;

// Anzahl Endschalter: 0=keine (Absolutgeber), 1=ein Kontakt (L||R), 2=zwei Kontakte.
// Persistent via SETENDSTC/GETENDSTC (FRAM). Default: 2, bei SSI 0.
static uint8_t g_endstopCount = 2;

// Endschalter-Entprellung / Stoerunterdrueckung (ms)  (EEPROM-tauglich)
//
// Problem:
// - Beim Homing ist ein Endschalter oft gedrueckt und wir fahren anschliessend "Backoff" wieder heraus.
// - Durch EMV/PWM-Schalten koennen Endschalter-Eingaenge sehr kurze Glitches bekommen.
// - Ohne Entprellung kann das zu falschen Endstop-Fehlern (z.B. ERR11) fuehren.
//
// Loesung:
// - Ein Endschalter muss g_endstopDebounceMs lang stabil sein, bevor er als "aktiv" gilt.
// - 0 = Entprellung aus (nicht empfohlen).
//
// Richtwerte:
// - 20..50 ms ist meist ideal.
// - Bei extrem traegen/alten Schaltern: 60..100 ms.
static uint32_t g_endstopDebounceMs = 20;

// ============================================================================
// Stromueberwachung (IS) in mV (EEPROM-tauglich)
// ============================================================================
//
// WICHTIG: Es werden mV-Werte der Strommess-Eingaenge ausgewertet (nicht Ampere!).
// Je nach Board/Hardware entspricht ein bestimmter mV-Wert einem bestimmten Motorstrom.
// Fuer eine sinnvolle Einstellung im Debug beobachten, welche IS-mV-Werte
// bei normaler Fahrt, bei Anlaufspitze und bei Blockade auftreten.
//
// Typisches Vorgehen:
// 1) Strommessung aktiv lassen (DEFAULT: an). Etappe2 hatte g_debug=true -> IS lief mit;
//    hier ist g_currentMonitorEnabled absichtlich NICHT an g_debug gekoppelt, sonst bleiben
//    GETIS/GETACCBINS dauerhaft 0 wenn g_debug=false.
// 2) Normale Fahrten + Richtungswechsel ausfuehren und IS-Werte beobachten (optional g_debug=true).
// 3) g_isHardStopMv so waehlen, dass normale Spitzen NICHT ausloesen, Blockade aber sicher ausloest.
// 4) g_isSoftWarnMv typischerweise bei ca. 70..90% von g_isHardStopMv setzen.
//
static bool     g_currentMonitorEnabled = true;
static uint32_t g_isSoftWarnMv = 250;     // Warnschwelle (mV) -> nur Warnung/Log, KEIN Stop
static uint32_t g_isHardStopMv = 350;    // Abschaltschwelle (mV) -> Fault + Motor aus
static uint32_t g_isGraceMs = 200;        // Schonzeit nach Start/Umkehr (ms): HardStop wird ignoriert
static uint32_t g_isHardHoldMs = 60;      // HardStop muss so lange ueberschritten sein (ms)
static uint8_t  g_isFilterLen = 16;       // Mittelwert-Laenge (1..32). Groesser=ruhiger, aber langsamer
static uint32_t g_isSampleIntervalMs = 5; // Abtastintervall (ms). Kleiner=schneller, kann mehr rauschen

// Viele Boards/Treiber liefern einen Grundoffset (z.B. ~120mV), auch wenn die H-Bruecke AUS ist.
// Damit SoftWarn/HardStop gut einstellbar sind, ziehen wir diesen Offset automatisch ab.
//
// Ablauf:
// - Beim Start (setup) wird bei MOTOR AUS / PWM=0 der IS1/IS2-Grundwert gemessen.
// - Dieser Wert wird waehrend des Betriebs immer abgezogen (Clamp auf 0mV).
//
// Optional zusaetzlich einen kleinen manuellen Trim setzen (z.B. wenn ein Kanal konstant
// 5..10mV daneben liegt). Standard: 0.
static bool     g_isAutoCalEnabled = true;   // true: Offset beim Start automatisch messen
static uint32_t g_isAutoCalSettleMs = 250;   // Wartezeit nach Start (ms), damit ADC/Signale stabil sind
static uint16_t g_isAutoCalSamples = 64;     // Anzahl Samples fuer die Offset-Messung
static uint32_t g_isAutoCalSampleIntervalMs = 5; // Abstand zwischen Samples (ms)

static int32_t  g_isTrim1Mv = 0;             // Manueller Zusatz-Offset fuer IS1 (mV), kann auch negativ sein
static int32_t  g_isTrim2Mv = 0;             // Manueller Zusatz-Offset fuer IS2 (mV)

// Laufzeit: gemessener Offset (wird im setup bestimmt)
static uint32_t g_isAutoOffset1Mv = 0;
static uint32_t g_isAutoOffset2Mv = 0;


// Richtungskonvention der PWM fuer Endschalter-Logik (EEPROM-tauglich)
//
// Safety muss wissen, welches PWM-Vorzeichen mechanisch nach links/rechts faehrt,
// damit ein gedrueckter Endschalter nur die "falsche" Richtung blockiert.
//
// true  (Standard):
//   duty > 0  -> Richtung RIGHT-Endschalter (MAX)
//   duty < 0  -> Richtung LEFT-Endschalter  (MIN)
//
// false (invertiert):
//   duty > 0  -> Richtung LEFT-Endschalter  (MIN)
//   duty < 0  -> Richtung RIGHT-Endschalter (MAX)
//
// Einstellhilfe:
// - Wenn beim Homing das "Backoff" (aus dem gedrueckten Endschalter herausfahren)
//   mit ERR11 (SE_ENDSTOP) blockiert wird, dann ist diese Zuordnung invertiert.
//   -> Wert umschalten.
//
// Hinweis:
// Die Stall-Werte (Timeout + MinCounts) gelten bewusst fuer ALLE Bewegungen (Homing + Positionsfahrt).
// Das vereinfacht das Tuning deutlich. Fuer Sonderfaelle gibt es:
// - Stall-Arming-Schwelle (g_minStallPwm) -> verhindert Fehlalarme bei Mini-Schritten
// - "Micro-Stall" intern -> erkennt echte Blockaden auch bei sehr kleinen Sollschritten

// Safety: Richtungskonvention fuer Endschalter-Logik
// true  : duty > 0 bewegt Richtung RIGHT-Endschalter (MAX)
// false : duty > 0 bewegt Richtung LEFT-Endschalter  (MIN)
// Tuning: Wenn beim Homing das Backoff aus dem gedrueckten Endschalter blockiert wird (ERR11), umschalten.
static bool g_safetyDutyPositiveMovesRightEndstop = true;

// ============================================================================
// Arrival / Zielerkennung
// ============================================================================
// Ziel-Toleranz (Deg01): Innerhalb dieser Abweichung gilt das Zielfenster als erreicht.
// Beispiel: 2 = 0,02deg (sehr genau), 50 = 0,50deg (grober, aber schneller).
//
// Besonderheit (Feinphase):
// - Sobald das Zielfenster erreicht wird, versucht der Controller automatisch genau EINMAL,
//   exakt auf err==0,00deg zu kommen (zweiter "Treffer").
// - Wenn das nicht klappt, bleibt er trotzdem sicher im Zielfenster und meldet nach Haltezeit "fertig".
static int32_t  g_arriveTolDeg01 = 2;          // 0,02deg

 // Haltezeit (ms), die innerhalb der Toleranz erreicht werden muss.
 // Erhoehen bei Vibrationen/Federung, wenn ein Flattern um die Toleranz auftritt.
 // Senken, wenn es schneller "fertig" melden soll.
static uint32_t g_arriveHoldMs = 200;

// Geschwindigkeits-Schwelle (deg/s) fuer "stillstehend" bei Zielerkennung.
// Wenn zu klein -> er wartet lange, wenn zu gross -> er meldet zu frueh fertig.
// Beispiel: 0.20 ist konservativ; 0.40 meldet schneller fertig.

// Speed Messung
// Intervall fuer Geschwindigkeitsmessung aus Encoder-Counts (ms).
// Kleiner = reagiert schneller, kann aber rauschen.
// Groesser = glatter, aber traeger.
// Beispiel: 20..40 ms ist meist gut.

// ============================================================================
// LED (GPIO14, aktiv LOW) — Fehler dauerhaft an; SoftAP: Doppelblitz 200/200/200/600;
// Idle 500/500; Bewegung schneller (siehe Perioden unten).
// ============================================================================
// LED Blinken im Idle (ms pro Periode).
static uint32_t g_ledIdlePeriodMs = 1000;
// LED Blinken waehrend Bewegung (ms pro Periode).
static uint32_t g_ledMovePeriodMs = 200;

// ============================================================================
// Motion / Regler
// ============================================================================
// Grobfahrt (lange Strecken) laeuft im PWM-Profil-Modus:
// - Ramp-Up -> Cruise -> Ramp-Down
// - Profil ist positionsgefuehrt (Encoder), aber OHNE Speed-PI
//
// Stellschrauben sind absichtlich minimal:
// - g_pwmMaxAbs      : maximale PWM in der Grobfahrt
// - g_rampDistDeg    : Rampenlaenge (Grad) fuer Anfahren + Abbremsen
// - g_minPwm         : Mindest-PWM zum sicheren Anlaufen (Haftreibung) + Feinphase-Creep
// - g_minStallPwm    : Stall-Arming-Schwelle (muss etwas ueber g_minPwm liegen)
//
// Feinphase (Zielbereich) bleibt separat: Creep-PWM + aktive Bremse.

// Rampenstrecke in Grad (Beschleunigen *und* Abbremsen).
// - Grosse Werte -> weich, wenig Lastspitzen, mehr Weg bis zur vollen Leistung
// - Kleine Werte -> knackig, kann ruckiger werden
// Diese Rampe gilt auch fuer STOP/Richtungswechsel (virtuelles Bremsziel).
static float  g_rampDistDeg    = 30.0f;

// Feinzone (Deg01): ab dieser Reststrecke schalten wir von Grob auf Fein.
// Beispiel: 200 (2,00deg) .. 1000 (10,00deg)
static int32_t g_fineWindowDeg01 = 200;

// Minimal-PWM (% absolut) - gemeinsamer Basiswert fuer:
// 1) Feinphase: konstantes "Creep-PWM" (damit der Motor in der Feinzone nicht klebt)
// 2) Anlauf/Kick: Mindest-PWM, um Haftreibung sicher zu ueberwinden (kurze Wege starten sauber)
//
// Tuning:
// - Wenn er in der Feinphase stehen bleibt oder kurze Wege nicht anlaufen -> erhoehen.
// - Wenn er in der Feinphase zu aggressiv wirkt -> leicht senken (aber nicht so weit, dass er klebt!).
static float   g_minPwm = 35.0f;

// Stall-Ueberwachung aktiv (gilt fuer Homing + Positionsfahrt)
// true  = Stall aktiv (Blockade wird erkannt)
// false = aus (nur fuer Fehlersuche empfohlen)
static bool g_stallMonitorEnabled = true;

// Stall-Arming PWM (% absolut): ab dieser PWM erwartet die Stall-Erkennung innerhalb g_stallTimeoutMs
// eine "echte" Bewegung (g_stallMinCounts).
//
// Warum getrennt von g_minPwm?
// - Bei extrem kleinen Sollschritten (0,01deg..0,05deg) kann es sein, dass der Motor bewusst nur mit g_minPwm
//   arbeitet. Wuerde der Stall schon bei g_minPwm starten, gaebe es bei diesen Mini-Schritten unnoetig SE_STALL.
//
// Tuning:
// - g_minStallPwm sollte IMMER etwas groesser als g_minPwm sein (typisch +2 .. +5).
// - Wenn bei Mini-Schritten noch SE_STALL kommt -> g_minStallPwm erhoehen.
// - Blockaden auch bei sehr langsamer/kleiner PWM schneller erkennen -> g_minStallPwm senken
//   (aber nicht unter g_minPwm!).
// Default bewusst etwas ueber g_minPwm, damit beim Creep (g_minPwm) keine
// falschen SE_STALL auftreten (z.B. beim rechten Endschalter-Suchlauf im Homing).
static float   g_minStallPwm = 35.0f;

// Stall Timeout (ms): innerhlab dieser Zeit muessen mindestens g_stallMinCounts Encoder-Counts kommen,
// wenn eine Bewegung erwartet wird (Duty >= g_minStallPwm).
//
// Tuning:
// - Hoeher: toleranter bei kleinen/zaehen Bewegungen, reagiert spaeter auf echte Blockaden.
// - Niedriger: schnelleres Fault bei Blockade, kann aber bei sehr zaehem Anlauf frueh ausloesen.
static uint32_t g_stallTimeoutMs = 2000;

// Stall MinCounts: Mindest-Encoder-Counts innerhalb g_stallTimeoutMs, die als "Bewegung" gelten.
//
// Tuning:
// - Hoeher: verlangt mehr Bewegung -> schnelleres Stall bei Blockade, aber kann bei sehr langsamer Bewegung frueh triggern.
// - Niedriger: toleranter, aber erkennt Blockade spaeter.
static uint32_t g_stallMinCounts = 10;


// Feinphase: wie lange die aktive Bremse gehalten wird (ms), wenn wir Ziel erreicht/ueberfahren haben
static uint32_t g_fineBrakeHoldMs = 80;

// Feinphase: optional "vor dem Ziel" bremsen (0,01deg), gueltig fuer + und - Richtung.
// 0 => nur noch bei err<=0 bremsen (spaet, viel Schwung bei kurzen Minus-Schritten).
// ~100..150 (1,0..1,5deg): Vorab-Bremse, weniger Ueberschiessen bei 1..2deg-Schritten.
static int32_t g_fineBrakeLeadDeg01 = 120;


// PWM Max (%): Harte PWM-Grenze fuer Positionsfahrten (SETPOSDG).
// Maximale PWM in der Grobfahrt:
// - g_pwmMaxAbsNv  : persistenter Default aus Preferences (gilt nach Neustart)
// - g_pwmMaxAbsCmd : Laufzeit-Sollwert (SETPWM, wird NICHT gespeichert)
// - g_pwmMaxAbs    : geglaetteter Istwert, den MotionController wirklich nutzt (rampt weich auf Cmd)
static float g_pwmMaxAbs = 100.0f;
static float g_pwmMaxAbsCmd = 100.0f;
static float g_pwmMaxAbsNv = 100.0f;


// ============================================================================
// Temperatur / LoadMonitor (Kalibrierung + Statistik)
// ============================================================================
// DS18B20 OneWire-Pin (Umgebung + optional Motor)
// Hinweis: Sensor wurde an GPIO 2 validiert (Referenz-Hardware).
static uint8_t  g_tempOneWirePin = 2;     // GPIO2
static uint32_t g_tempIntervalMs = 1000;  // Messintervall (ms)

// Motor-Temperatursensor (DS18B20 #1) ist optional.
// - Default: AUS (Sensor nicht vorhanden)
// - Wenn deaktiviert: GETTEMPM liefert 0.
static bool g_motorTempSensorEnabled = true;

// Temperatur-Sensoren (DS18B20) koennen je nach Bus-Reihenfolge vertauscht sein.
// - false: Umgebung=Device0, Motor=Device1
// - true : Umgebung=Device1, Motor=Device0
// Wird in Preferences gespeichert (Key: "tsw") und kann per RS485 gesetzt werden.
static bool g_tempSwapSensors = true;

// Encoder-/Motor-/Endschalter-Invert (FRAM Config.flags bit2..5; RS485 SETENCINV/SETMOTINV/SETENDSWAP/SETENDINV)
static bool g_encInvert = false; // Typ 1/2/3; Typ 4 → SETINCINVROT
static bool g_motInvert = false; // PWM-Polaritaet
static bool g_endSwap   = false; // Endschalter L/R logisch tauschen
static bool g_endInv    = false; // Default aktiv LOW; true=aktiv HIGH (SETENDINV)
// Letzte in FRAM gespeicherte HW-Variante (0=unbekannt, 1=BTN, 2=DRV)
static uint8_t g_hwVariantStored = 0;

// Warnschwellen (GradC). <=0 deaktiviert die jeweilige Warnung.
static float g_tempWarnAmbientC = 0.0f;
static float g_tempWarnMotorC   = 0.0f;

// Kaelte-Kompensation: unterhalb dieser Temperatur darf die Reibung hoeher sein.
// Beispiel: <=5C sind +10% mehr Reibung OK.
static float g_coldTempDegC       = 5.0f;
static float g_coldExtraDragPct   = 10.0f;

// Zusaetzliche Ignorier-Rampe (SETCALIGNDG/cig); effektiv max(ramp, cal) fuer Live-Bins/Kalibrierung.
static float g_calIgnoreRampDeg = 10.0f;

// Mindestweg (Grad) fuer Live/Acc-Bins und GETLOADSTAT/GETWIND (SETSTATMINDG/smm).
static float g_statMinMoveDeg = 15.0f;

// GETACCBINS: separater Ignore (SETRAPDG/rap), Standard 5deg.
static float g_accIgnoreRampDeg = 5.0f;

// Mechanische Reibung / Getriebe: Schwellwerte
static float   g_dragWarnPct      = 25.0f; // Mittelwert-Schwellwert (%)
static float   g_dragWarnBinsPct  = 30.0f; // wie viele Bins muessen drueber sein (%)
static uint8_t g_dragPersistMoves = 3;     // wie viele grosse Fahrten hintereinander

// Wind-Erkennung
static float g_windPeakPct      = 60.0f; // Peak-Schwellwert (%)
static float g_windCoherenceMin = 55.0f; // Kohaerenz-Minimum (%)

// Ziel-PWM der 3 automatischen Kalibrierstufen (SETCAL), per SETCALPWM1-3/
// GETCALPWM1-3 einstellbar (NVS cpw1/cpw2/cpw3). Muessen aufsteigend bleiben
// (Mindestabstand 5%, wird beim SETCALPWMx geprueft) - siehe LoadMonitor.cpp.
static float g_calStagePwm1 = 45.0f;
static float g_calStagePwm2 = 75.0f;
static float g_calStagePwm3 = 100.0f;

// Wind- & Richtungssensor (RS485) aktivieren/deaktivieren
// 1 = aktiv (Sensor wird abgefragt)
// 0 = aus   (keine Abfragen, Rueckgabe immer 0)
static bool g_windEnable = true;

// ============================================================================
// Anemometer (Windmesser, analog 0..2V)
// ============================================================================
// Windmesser an IO9: analog 0..2V.
// - 0V  = 0 km/h (Windstille)
// - 2V  = 200 km/h
//
// GETANEMO liefert den aktuellen km/h-Wert (inkl. Offset) mit 1 Nachkommastelle.
// SETANEMO setzt einen +/- Offset (km/h), ebenfalls mit 1 Nachkommastelle.
//
// Der Offset wird in Preferences gespeichert, damit er nach Neustart erhalten bleibt.
static float g_anemoOffsetKmh = 0.0f;

// Masthoehe in Metern (0..9999), nur Identifikation fuer den Controller — persistent FRAM.
static float g_mastHeightM = 0.0f;

// Windrichtung-Offset (Grad) fuer den RS485 Wind-/Richtungssensor.
// Wird bei Montage einmalig per SETWINDDIROF gesetzt und im NVS gespeichert.
static float g_windDirOffsetDeg = 0.0f;

// Antennen-Versatz 1..3 (Grad).
// Diese drei Werte werden nur im Rotor persistent gespeichert und anderen Controllern
// per RS485 bereitgestellt. Der Rotor selbst nutzt sie nicht aktiv fuer die Regelung.
static float g_antOffset1Deg = 0.0f;
static float g_antOffset2Deg = 0.0f;
static float g_antOffset3Deg = 0.0f;

// Frei gespeicherte Winkel 1..3 (Grad).
// Diese drei Werte werden nur im Rotor persistent gespeichert und per RS485
// fuer den Master bereitgestellt. Der Rotor selbst nutzt sie nicht aktiv.
static float g_angle1Deg = 0.0f;
static float g_angle2Deg = 0.0f;
static float g_angle3Deg = 0.0f;

// Antennen-Display-Preset (o.ae.) 1..3 — bool, nur NVS + RS485 (GETANTDP/SETANTDP).
static bool g_antDp1 = false;
static bool g_antDp2 = false;
static bool g_antDp3 = false;

// Antennen-Display-Zahlen 1..3 (0..99999), NVS GETANTDIS/SETANTDIS, Keys di1..di3
static uint32_t g_antDis1 = 0;
static uint32_t g_antDis2 = 0;
static uint32_t g_antDis3 = 0;

// Antennennamen 1..3 (max. 9 Zeichen).
// Diese drei Werte werden nur im Rotor persistent gespeichert und per RS485
// fuer den Master/Controller bereitgestellt (GETANTNAME/SETANTNAME). Der Rotor
// selbst nutzt sie nicht aktiv, reine Identifikation fuer den Controller.
static String g_antName1 = "";
static String g_antName2 = "";
static String g_antName3 = "";

// ============================================================================
// Homing Kick Retry (optional)
// ============================================================================
// Optionaler Mechanismus, falls der Rotor beim Homing manchmal "klebt" (Haftreibung).
// Idee: Nach einem Homing-Start duerfen einige kurze Kick-Versuche passieren,
// um Bewegung zu erzwingen, falls der Encoder keine Counts liefert.
// Standard: deaktiviert ueber g_homingKickMaxTries=0 oder indem der Dispatcher es nicht triggert.
//
// g_homingKickTries/NextMs sind Laufzeit-Variablen (nicht im EEPROM speichern).
// Einstellwert ist v.a. g_homingKickSpacingMs und g_homingKickMaxTries.
static uint8_t  g_homingKickTries = 0;          // Laufzeit: bisherige Versuche
static uint32_t g_homingKickNextMs = 0;         // Laufzeit: naechster erlaubter Kick-Zeitpunkt
static uint32_t g_homingKickSpacingMs = 150;    // Einstellwert: Mindestabstand zwischen Kicks (ms)
static uint8_t  g_homingKickMaxTries = 3;       // Einstellwert: max. Anzahl Kick-Versuche (0 = aus)

// ============================================================================
// Module
// ============================================================================
HalBoard board;
MotorMcpwm motor;

Rs485Proto rs485;
Rs485Dispatcher rs485Dispatcher;

SafetyMonitor safety;
SafetyConfig safetyCfg;

EncoderAxis encoder;
TempSensors temps;
LoadMonitor loadMon;
HomingController homing;
MotionController motion;

// ============================================================================
// Error Broadcast / LED State
// ============================================================================
static bool g_faultPrev = false;
static uint32_t g_lastErrBroadcastMs = 0;

static bool g_ledState = false;
static uint32_t g_ledLastToggleMs = 0;

// ============================================================================
// Helper
// ============================================================================
static bool isMovingByCommand(bool homingActive, float appliedDuty) {
  // Waehrend Homing ist PWM oft kurz 0 (motorStop zwischen Segmenten) —
  // trotzdem als „Bewegung“ werten, sonst LED/„Kreiseln“ bricht ab.
  if (homingActive) return true;
  return (fabsf(appliedDuty) > 0.01f);
}

static void updateLbLed(uint32_t nowMs, bool moving, bool fault) {
  if (fault) {
    board.setLed(true);
    g_ledState = true;
    return;
  }

  // SoftAP aktiv (SETWLAN / Boot-Taster): Doppelblitz wie Inklinometer
  // 200 ms an → 200 ms aus → 200 ms an → 600 ms Pause
  if (g_wlanActive) {
    constexpr uint32_t BLINK_ON = 200;
    constexpr uint32_t BLINK_GAP = 200;
    constexpr uint32_t PAUSE_MS = 600;
    constexpr uint32_t CYCLE = BLINK_ON + BLINK_GAP + BLINK_ON + PAUSE_MS;  // 1200
    const uint32_t t = nowMs % CYCLE;
    const bool on =
        (t < BLINK_ON) ||
        (t >= (BLINK_ON + BLINK_GAP) && t < (BLINK_ON + BLINK_GAP + BLINK_ON));
    g_ledState = on;
    board.setLed(on);
    return;
  }

  uint32_t period = moving ? g_ledMovePeriodMs : g_ledIdlePeriodMs;
  if ((nowMs - g_ledLastToggleMs) >= (period / 2)) {
    g_ledLastToggleMs = nowMs;
    g_ledState = !g_ledState;
    board.setLed(g_ledState);
  }
}

// ============================================================================
// IS Auto-Offset Messung (ADC-Grundoffset)
// ============================================================================
// Misst den Grundoffset der IS-Eingaenge in mV (bei MOTOR AUS / PWM=0).
// Wir nutzen einen einfachen "trimmed mean": nach Sortierung werden 10% der
// kleinsten/groessten Samples verworfen. Das ist robust gegen Ausreisser.
static int cmpU16(const void* a, const void* b) {
  const uint16_t aa = *(const uint16_t*)a;
  const uint16_t bb = *(const uint16_t*)b;
  return (aa < bb) ? -1 : (aa > bb) ? 1 : 0;
}

static uint32_t measureIsOffsetMv(bool is1) {
  // ADC "warmup": erste Reads koennen (je nach Core/ADC) unplausibel sein.
  // Wir machen ein paar Dummy-Reads auf BEIDEN Kanaelen und verwerfen sie.
  for (uint8_t k = 0; k < 8; k++) {
    (void)board.readIs1mV();
    (void)board.readIs2mV();
    delay(2);
  }

  // Begrenzen, damit wir nicht zu viel RAM/Stack verbraten.
  uint16_t n = g_isAutoCalSamples;
  if (n < 8) n = 8;
  if (n > 128) n = 128;

  static uint16_t buf[128];

  // Wir sammeln "n" gueltige Samples. 0mV zaehlen wir nicht, weil das
  // typischerweise ein ADC-Glitch beim Start ist.
  uint16_t got = 0;
  uint16_t tries = 0;
  const uint16_t maxTries = (uint16_t)(n * 4);
  while (got < n && tries < maxTries) {
    tries++;
    uint32_t mv = is1 ? board.readIs1mV() : board.readIs2mV();
    if (mv == 0) {
      if (g_isAutoCalSampleIntervalMs > 0) delay(g_isAutoCalSampleIntervalMs);
      continue;
    }
    if (mv > 3300) mv = 3300;
    buf[got] = (uint16_t)mv;
    got++;

    if (g_isAutoCalSampleIntervalMs > 0) {
      delay(g_isAutoCalSampleIntervalMs);
    }
  }

  if (got < 8) {
    // Fallback: wenn wir wirklich kaum gueltige Samples bekommen, nutzen wir
    // den letzten Direkt-Read (kann auch 0 sein, aber dann ist ohnehin etwas faul).
    uint32_t mv = is1 ? board.readIs1mV() : board.readIs2mV();
    if (mv > 3300) mv = 3300;
    return mv;
  }

  n = got;

  qsort(buf, n, sizeof(uint16_t), cmpU16);

  uint16_t trim = n / 10; // 10%
  if ((uint16_t)(trim * 2) >= n) trim = 0;

  uint32_t sum = 0;
  uint16_t cnt = 0;
  for (uint16_t i = trim; i < (uint16_t)(n - trim); i++) {
    sum += buf[i];
    cnt++;
  }

  if (cnt == 0) {
    return (uint32_t)buf[n / 2];
  }
  // Rundung
  return (sum + (uint32_t)(cnt / 2)) / (uint32_t)cnt;
}

// ============================================================================
// SSI-Turn Persistenz: turn + letzte logische Position in EINEM Flash-Write
// ============================================================================
// Hintergrund:
// - Jedes Ueberschreiten der 0/360-Grenze (also ca. einmal pro voller Umdrehung)
//   muss "sturn" + "sldeg" sofort persistiert werden (Kabelbruch-Schutz).
// - Ein NVS-Schreibzugriff auf internen Flash blockiert kurz BEIDE Kerne des ESP32
//   (Flash kann waehrend Erase/Write nicht gleichzeitig fuer Instruktions-Fetch
//   genutzt werden). Das ist die Ursache fuer den kurzen "Aussetzer" beim Drehen.
// - Frueher wurden "sturn" und "sldeg" als zwei einzelne Preferences-Keys
//   geschrieben (=2 Flash-Operationen). Hier fassen wir beide in EINEM Blob
//   zusammen, um die Aussetzer-Dauer zu halbieren.
struct SsiTurnPersist {
  uint8_t turn;
  int32_t sldeg;
};

static bool loadSsiTurnState(uint8_t& turnOut, int32_t& sldegOut) {
  if (!g_storeOk) return false;
  return g_store.loadSsiTurn(turnOut, sldegOut);
}

static bool saveSsiTurnState(uint8_t turn, int32_t sldeg) {
  if (!g_storeOk) return false;
  return g_store.saveSsiTurn(turn, sldeg);
}

// ============================================================================
// Setup
// ============================================================================

static RotorStoreRefs makeStoreRefs() {
  RotorStoreRefs r{};
  r.slaveId = &g_slaveId;
  r.rotorType = &g_rotorType;
  r.antSelect = &g_antSelect;
  r.encType = &g_encType;
  r.axisMinDeg01 = &g_axisMinDeg01;
  r.axisMaxDeg01 = &g_axisMaxDeg01;
  r.dgOffsetDeg01 = &g_dgOffsetDeg01;
  r.homePosDeg01 = &g_homePosDeg01;
  r.dgCalDeg01 = &g_dgCalDeg01;
  r.arriveTolDeg01 = &g_arriveTolDeg01;
  r.homeExpectedCountsRing = &g_homeExpectedCountsRing;
  r.homeExpectedCountsMotor = &g_homeExpectedCountsMotor;
  r.homeTimeoutMs = &g_homeTimeoutMs;
  r.posTimeoutMs = &g_posTimeoutMs;
  r.cmdTimeoutMs = &g_cmdTimeoutMs;
  r.jogTimeoutMs = &g_jogTimeoutMs;
  r.isSoftWarnMv = &g_isSoftWarnMv;
  r.isHardStopMv = &g_isHardStopMv;
  r.stallTimeoutMs = &g_stallTimeoutMs;
  r.stallMinCounts = &g_stallMinCounts;
  r.isGraceMs = &g_isGraceMs;
  r.isHardHoldMs = &g_isHardHoldMs;
  r.antDis1 = &g_antDis1;
  r.antDis2 = &g_antDis2;
  r.antDis3 = &g_antDis3;
  r.homeFastPwmPercent = &g_homeFastPwmPercent;
  r.homeBackoff = &g_homeBackoff;
  r.homeBacklashMeasScale = &g_homeBacklashMeasScale;
  r.handSpeedPercent = &g_handSpeedPercent;
  r.rampDistDeg = &g_rampDistDeg;
  r.minPwm = &g_minPwm;
  r.minStallPwm = &g_minStallPwm;
  r.homeSeekMinPwmPercent = &g_homeSeekMinPwmPercent;
  r.tempWarnAmbientC = &g_tempWarnAmbientC;
  r.tempWarnMotorC = &g_tempWarnMotorC;
  r.coldTempDegC = &g_coldTempDegC;
  r.coldExtraDragPct = &g_coldExtraDragPct;
  r.calIgnoreRampDeg = &g_calIgnoreRampDeg;
  r.statMinMoveDeg = &g_statMinMoveDeg;
  r.accIgnoreRampDeg = &g_accIgnoreRampDeg;
  r.dragWarnPct = &g_dragWarnPct;
  r.dragWarnBinsPct = &g_dragWarnBinsPct;
  r.windPeakPct = &g_windPeakPct;
  r.windCoherenceMin = &g_windCoherenceMin;
  r.calStagePwm1 = &g_calStagePwm1;
  r.calStagePwm2 = &g_calStagePwm2;
  r.calStagePwm3 = &g_calStagePwm3;
  r.anemoOffsetKmh = &g_anemoOffsetKmh;
  r.mastHeightM = &g_mastHeightM;
  r.windDirOffsetDeg = &g_windDirOffsetDeg;
  r.antOffset1Deg = &g_antOffset1Deg;
  r.antOffset2Deg = &g_antOffset2Deg;
  r.antOffset3Deg = &g_antOffset3Deg;
  r.angle1Deg = &g_angle1Deg;
  r.angle2Deg = &g_angle2Deg;
  r.angle3Deg = &g_angle3Deg;
  r.pwmMaxAbsNv = &g_pwmMaxAbsNv;
  r.homeReturnToZero = &g_homeReturnToZero;
  r.stallMonitorEnabled = &g_stallMonitorEnabled;
  r.isFilterLen = &g_isFilterLen;
  r.dragPersistMoves = &g_dragPersistMoves;
  r.tempSwapSensors = &g_tempSwapSensors;
  r.windEnable = &g_windEnable;
  r.antDp1 = &g_antDp1;
  r.antDp2 = &g_antDp2;
  r.antDp3 = &g_antDp3;
  r.encInvert = &g_encInvert;
  r.motInvert = &g_motInvert;
  r.endSwap = &g_endSwap;
  r.endInv = &g_endInv;
  r.hwVariantStored = &g_hwVariantStored;
  r.hh12ZeroRaw = &g_hh12ZeroRaw;
  r.hh12ZeroValid = &g_hh12ZeroValid;
  r.hh12MountDeg = &g_hh12MountDeg;
  r.hh12CalDeg01 = &g_hh12CalDeg01;
  r.hh12Lim180 = &g_hh12Lim180;
  r.endstopCount = &g_endstopCount;
  r.antName1 = &g_antName1;
  r.antName2 = &g_antName2;
  r.antName3 = &g_antName3;
  return r;
}

static bool isRotorReferenced() {
  if (g_encType == ENCTYPE_ABSOLUTE_SSI) {
    return encoder.isSsiValid();
  }
  if (g_encType == ENCTYPE_INCLINOMETER) {
    return encoder.isInclinoValid();
  }
  if (g_encType == ENCTYPE_HH12) {
    return encoder.isHh12Valid();
  }
  return homing.isReferenced();
}

// ============================================================================
// SoftAP-Web-UI Bridge (web_app_api.h)
// ============================================================================
void webAppDeviceUid(char* out, size_t outLen) {
  if (!out || outLen < 7) {
    if (out && outLen) out[0] = 0;
    return;
  }
  uint8_t mac[6] = {0};
  if (esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP) != ESP_OK) {
    (void)esp_read_mac(mac, ESP_MAC_WIFI_STA);
  }
  snprintf(out, outLen, "%02X%02X%02X", mac[3], mac[4], mac[5]);
}

const char* webAppFwVersion() {
  return FW_VERSION_STRING;
}

void webAppFillLiveJson(char* buf, size_t buflen, const char* ssid, const char* ip) {
  if (!buf || buflen < 32) return;

  float angle = 0.0f;
  int32_t deg01 = 0;
  if (motion.getCurrentPositionDeg01(deg01)) {
    angle = (float)(deg01 + g_dgCalDeg01) / 100.0f;
  }

  const bool windEn = board.getWindEnable();
  float windKmh = 0.0f;
  float windDir = 0.0f;
  if (windEn) {
    (void)board.getWindSpeedKmh(windKmh);
    (void)board.getWindDirDeg(windDir);
  }

  char uid[16];
  webAppDeviceUid(uid, sizeof(uid));

  // pwm = SETPWM-Soll (g_pwmMaxAbsCmd), nicht Motor-Ist-Duty
  // minPwm/maxPwm: Grenzen fuer SoftAP-Tab Bewegen (SETMINPWM / SETMAXPWM)
  const HwVariant hw = board.getHwVariant();
  const SafetyIsSnapshot isSnap = safety.getIsSnapshot();
  const uint32_t isVal = (hw == HW_DRV8701)
                             ? isSnap.avg1
                             : ((isSnap.avg1 > isSnap.avg2) ? isSnap.avg1 : isSnap.avg2);
  snprintf(buf, buflen,
           "{\"angle\":%.2f,\"tempA\":%.1f,\"tempM\":%.1f,\"fw\":\"%s\","
           "\"homed\":%d,\"encType\":%u,\"pwm\":%.1f,\"minPwm\":%.1f,\"maxPwm\":%.1f,"
           "\"windEn\":%d,\"windKmh\":%.1f,\"windDir\":%.1f,"
           "\"hwVar\":%u,\"is\":%lu,\"isUnit\":\"%s\","
           "\"uptime\":%lu,\"heap\":%u,\"ssid\":\"%s\",\"ip\":\"%s\",\"uid\":\"%s\"}",
           (double)angle, (double)temps.getAmbientC(), (double)temps.getMotorC(),
           FW_VERSION_STRING, isRotorReferenced() ? 1 : 0, (unsigned)g_encType,
           (double)g_pwmMaxAbsCmd, (double)g_minPwm, (double)g_pwmMaxAbsNv,
           windEn ? 1 : 0, (double)windKmh, (double)windDir,
           (unsigned)hw, (unsigned long)isVal, (hw == HW_DRV8701) ? "mA" : "mV",
           (unsigned long)(millis() / 1000UL), (unsigned)ESP.getFreeHeap(),
           ssid ? ssid : "", ip ? ip : "", uid);
}

static bool webJsonGetStr(const char* json, const char* key, char* out, size_t outLen) {
  if (!json || !key || !out || outLen < 2) return false;
  out[0] = 0;
  char pat[48];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(json, pat);
  if (!p) return false;
  p = strchr(p + strlen(pat), ':');
  if (!p) return false;
  p++;
  while (*p == ' ' || *p == '\t') p++;
  if (*p != '"') return false;
  p++;
  size_t i = 0;
  while (*p && *p != '"' && i + 1 < outLen) {
    if (*p == '\\' && p[1]) p++;
    out[i++] = *p++;
  }
  out[i] = 0;
  return true;
}

static bool webJsonGetNumStr(const char* json, const char* key, char* out, size_t outLen) {
  if (!json || !key || !out || outLen < 2) return false;
  out[0] = 0;
  char pat[48];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(json, pat);
  if (!p) return false;
  p = strchr(p + strlen(pat), ':');
  if (!p) return false;
  p++;
  while (*p == ' ' || *p == '\t') p++;
  if (*p == '"') return webJsonGetStr(json, key, out, outLen);
  size_t i = 0;
  while (*p && *p != ',' && *p != '}' && *p != ' ' && i + 1 < outLen) {
    out[i++] = *p++;
  }
  out[i] = 0;
  return i > 0;
}

static void webJsonEscape(const String& in, char* out, size_t outLen) {
  if (!out || outLen < 1) return;
  size_t o = 0;
  for (size_t i = 0; i < in.length() && o + 2 < outLen; i++) {
    const char c = in[i];
    if (c == '"' || c == '\\') {
      if (o + 3 >= outLen) break;
      out[o++] = '\\';
      out[o++] = c;
    } else if ((uint8_t)c < 0x20) {
      continue;
    } else {
      out[o++] = c;
    }
  }
  out[o] = 0;
}

static bool webLocalCmd(const char* cmd, const char* params, String& out) {
  return rs485Dispatcher.dispatchLocal(cmd, params ? params : "", out, millis());
}

void webAppFillSetupStateJson(char* buf, size_t buflen) {
  if (!buf || buflen < 64) return;

  String errS, warnS, verS;
  (void)webLocalCmd("GETERR", "", errS);
  (void)webLocalCmd("GETWARN", "", warnS);
  (void)webLocalCmd("GETVERSION", "", verS);

  float angle = 0.0f;
  int32_t deg01 = 0;
  if (motion.getCurrentPositionDeg01(deg01)) {
    angle = (float)(deg01 + g_dgCalDeg01) / 100.0f;
  }

  const bool windEn = board.getWindEnable();
  float windKmh = 0.0f;
  float windDir = 0.0f;
  if (windEn) {
    (void)board.getWindSpeedKmh(windKmh);
    (void)board.getWindDirDeg(windDir);
  }

  const int32_t cpr = (g_encType == ENCTYPE_MOTOR_AXIS)
                          ? g_homeExpectedCountsMotor
                          : g_homeExpectedCountsRing;
  const long encCount = encoder.getCountsDefault();
  const bool moving =
      motion.isMotionActive() || (homing.isActive());

  char an1[24], an2[24], an3[24];
  webJsonEscape(g_antName1, an1, sizeof(an1));
  webJsonEscape(g_antName2, an2, sizeof(an2));
  webJsonEscape(g_antName3, an3, sizeof(an3));

  char errEsc[48], warnEsc[96], verEsc[24];
  webJsonEscape(errS, errEsc, sizeof(errEsc));
  webJsonEscape(warnS, warnEsc, sizeof(warnEsc));
  webJsonEscape(verS.length() ? verS : String(FW_VERSION_STRING), verEsc, sizeof(verEsc));

  // Typ-4/5 INC Istwerte (best effort; Timeout -> leer)
  char incSwap[8] = "";
  char incCal[24] = "";
  char incMount[8] = "";
  char incFilt[16] = "";
  char incLim[8] = "";
  char incWlan[8] = "";
  char incInvRef[8] = "";
  char incInvSen[8] = "";
  char incInvRot[8] = "";
  if (g_encType == ENCTYPE_INCLINOMETER || g_encType == ENCTYPE_HH12) {
    String s;
    if (g_encType == ENCTYPE_INCLINOMETER) {
      if (webLocalCmd("GETINCSWAPXY", "", s)) { strncpy(incSwap, s.c_str(), sizeof(incSwap) - 1); }
      if (webLocalCmd("GETINCFILT", "", s)) { strncpy(incFilt, s.c_str(), sizeof(incFilt) - 1); }
      if (webLocalCmd("GETINCWLAN", "", s)) { strncpy(incWlan, s.c_str(), sizeof(incWlan) - 1); }
      if (webLocalCmd("GETINCINVREF", "", s)) { strncpy(incInvRef, s.c_str(), sizeof(incInvRef) - 1); }
      if (webLocalCmd("GETINCINVSEN", "", s)) { strncpy(incInvSen, s.c_str(), sizeof(incInvSen) - 1); }
    }
    if (webLocalCmd("GETINCCAL", "", s)) { strncpy(incCal, s.c_str(), sizeof(incCal) - 1); }
    if (webLocalCmd("GETINCMOUNT", "", s)) { strncpy(incMount, s.c_str(), sizeof(incMount) - 1); }
    if (webLocalCmd("GETINCLIM180", "", s)) { strncpy(incLim, s.c_str(), sizeof(incLim) - 1); }
    if (webLocalCmd("GETINCINVROT", "", s)) { strncpy(incInvRot, s.c_str(), sizeof(incInvRot) - 1); }
  }

  snprintf(
      buf, buflen,
      "{"
      "\"fw\":\"%s\",\"err\":\"%s\",\"warn\":\"%s\","
      "\"encType\":%u,\"endstc\":%u,\"rotorType\":%u,"
      "\"amin\":%.2f,\"amax\":%.2f,\"arrtol\":%.2f,"
      "\"minPwm\":%.1f,\"iwarn\":%lu,\"imax\":%lu,\"hwVar\":%u,\"isUnit\":\"%s\","
      "\"homePwm\":%.1f,\"homeSeekPwm\":%.1f,\"ramp\":%.1f,"
      "\"windEn\":%d,\"windKmh\":%.1f,\"windDir\":%.1f,\"windDirOf\":%.1f,"
      "\"tempA\":%.1f,\"tempM\":%.1f,\"swapTmp\":%d,"
      "\"cpr\":%ld,\"encCount\":%ld,\"ref\":%d,\"homing\":%d,\"move\":%d,"
      "\"srvJog\":%d,\"pos\":%.2f,\"dgcal\":%.2f,"
      "\"ant1\":\"%s\",\"ant2\":\"%s\",\"ant3\":\"%s\","
      "\"incSwapXY\":\"%s\",\"incCal\":\"%s\",\"incMount\":\"%s\","
      "\"incFilt\":\"%s\",\"incLim180\":\"%s\",\"incWlan\":\"%s\","
      "\"incInvRef\":\"%s\",\"incInvSen\":\"%s\",\"incInvRot\":\"%s\""
      "}",
      verEsc, errEsc, warnEsc,
      (unsigned)g_encType, (unsigned)g_endstopCount, (unsigned)g_rotorType,
      (double)g_axisMinDeg01 / 100.0, (double)g_axisMaxDeg01 / 100.0,
      (double)g_arriveTolDeg01 / 100.0,
      (double)g_minPwm, (unsigned long)g_isSoftWarnMv, (unsigned long)g_isHardStopMv,
      (unsigned)board.getHwVariant(),
      (board.getHwVariant() == HW_DRV8701) ? "mA" : "mV",
      (double)g_homeFastPwmPercent, (double)g_homeSeekMinPwmPercent, (double)g_rampDistDeg,
      windEn ? 1 : 0, (double)windKmh, (double)windDir, (double)g_windDirOffsetDeg,
      (double)temps.getAmbientC(), (double)temps.getMotorC(), g_tempSwapSensors ? 1 : 0,
      (long)cpr, (long)encCount, isRotorReferenced() ? 1 : 0, homing.isActive() ? 1 : 0,
      moving ? 1 : 0, g_serviceJog ? 1 : 0, (double)angle, (double)g_dgCalDeg01 / 100.0,
      an1, an2, an3,
      incSwap, incCal, incMount, incFilt, incLim, incWlan, incInvRef, incInvSen, incInvRot);
}

void webAppSetupApplyJson(const char* bodyJson, char* outJson, size_t outLen) {
  if (!outJson || outLen < 16) return;
  char cmd[48] = {0};
  char params[96] = {0};
  if (!webJsonGetStr(bodyJson, "cmd", cmd, sizeof(cmd)) || !cmd[0]) {
    snprintf(outJson, outLen, "{\"ok\":false,\"err\":\"PARAM\"}");
    return;
  }
  (void)webJsonGetStr(bodyJson, "params", params, sizeof(params));
  if (!params[0]) {
    (void)webJsonGetNumStr(bodyJson, "params", params, sizeof(params));
  }
  // Auch "v" als Alias fuer params akzeptieren
  if (!params[0]) {
    if (!webJsonGetStr(bodyJson, "v", params, sizeof(params))) {
      (void)webJsonGetNumStr(bodyJson, "v", params, sizeof(params));
    }
  }

  String resp;
  const bool ok = webLocalCmd(cmd, params, resp);
  char esc[128];
  webJsonEscape(resp, esc, sizeof(esc));
  if (ok) {
    snprintf(outJson, outLen, "{\"ok\":true,\"v\":\"%s\"}", esc);
  } else {
    snprintf(outJson, outLen, "{\"ok\":false,\"err\":\"%s\"}", esc[0] ? esc : "ERR");
  }
}

void webAppSetupJog(uint8_t dir, char* outJson, size_t outLen) {
  webAppSetupJogEx(dir, true, outJson, outLen);
}

void webAppSetupJogEx(uint8_t dir, bool pastLimits, char* outJson, size_t outLen) {
  if (!outJson || outLen < 16) return;
  if (dir > 2) {
    snprintf(outJson, outLen, "{\"ok\":false,\"err\":\"PARAM\"}");
    return;
  }
  if (dir != 0) {
    g_serviceJog = true;
    if (pastLimits) {
      g_setupMode = true; // SoftAP-Inbetriebnahme: JOG auch unter Amin
    }
  }
  char p[4];
  snprintf(p, sizeof(p), "%u", (unsigned)dir);
  String resp;
  const bool ok = webLocalCmd("JOG", p, resp);
  char esc[64];
  webJsonEscape(resp, esc, sizeof(esc));
  if (ok) {
    snprintf(outJson, outLen, "{\"ok\":true,\"v\":\"%s\",\"srvJog\":%d,\"setup\":%d}",
             esc, g_serviceJog ? 1 : 0, g_setupMode ? 1 : 0);
  } else {
    snprintf(outJson, outLen, "{\"ok\":false,\"err\":\"%s\"}", esc[0] ? esc : "ERR");
  }
}

void webAppRequestReboot() {
  g_restartRequested = true;
  g_restartAtMs = millis() + 300;
}

void webAppFactoryReset() {
  Preferences p;
  if (p.begin("rotor", false)) {
    p.clear();
    p.end();
  }
  webUiClearCredentials();
  if (g_storeOk) {
    (void)g_store.factoryReset();
  } else {
    Fm24cl16b fram;
    fram.begin(Wire);
    if (fram.ok()) {
      uint8_t z[32];
      memset(z, 0, sizeof(z));
      fram.write(FRAM_OFF_HEADER, z, sizeof(z));
      uint8_t zpos[FRAM_SIZE_POS];
      memset(zpos, 0, sizeof(zpos));
      fram.write(FRAM_OFF_POS, zpos, sizeof(zpos));
    }
  }
}

void webAppOnSoftApAutoOff() {
  g_wlanWanted = false;
  g_wlanActive = false;
  g_serviceJog = false;
  g_setupMode = false;
}

static void updateSoftApFromWanted() {
  const bool want = g_wlanWanted;
  const bool on = webUiIsActive();
  if (want && !on) {
    char uid[16];
    webAppDeviceUid(uid, sizeof(uid));
    char ssid[32];
    snprintf(ssid, sizeof(ssid), "Rotor_%s", uid);
    webUiBegin(ssid);
    if (g_debug) {
      Serial.print("[WLAN] SoftAP an: ");
      Serial.print(ssid);
      Serial.print(" / ");
      Serial.print(webUiSoftApPass());
      Serial.println(" @ 192.168.4.1");
    }
  } else if (!want && on) {
    webUiEnd();
    g_serviceJog = false;
    g_setupMode = false;
    if (g_debug) Serial.println("[WLAN] SoftAP aus");
  }
  g_wlanActive = webUiIsActive();
}

void setup() {
  Serial.begin(115200);
  delay(200);

  // Firmware-Version immer ausgeben (unabhaengig von g_debug), damit sie beim
  // Anschluss ueber USB-Serial sofort sichtbar ist. Ueber RS485 per GETVERSION abfragbar.
  Serial.print("Rotor_Firmware v");
  Serial.println(FW_VERSION_STRING);

  // ------------------------------------------------------------------------
  // Board frueh initialisieren (inkl. I2C), Service-Taster fuer Werksreset.
  // ------------------------------------------------------------------------
  board.begin();
  delay(25); // Pullups kurz stabilisieren lassen

  // ------------------------------------------------------------------------
  // Werksreset per Hardware: Beide Service-Taster beim Boot gedrueckt halten
  // -> FRAM-Header invalidieren + Rest-NVS leeren -> Neustart (Defaults)
  // ------------------------------------------------------------------------
  if (board.readServiceLeft() && board.readServiceRight()) {
    board.setLed(true);
    Preferences p;
    if (p.begin("rotor", false)) {
      p.clear();
      p.end();
    }
    Fm24cl16b fram;
    fram.begin(Wire);
    if (fram.ok()) {
      uint8_t z[32];
      memset(z, 0, sizeof(z));
      fram.write(FRAM_OFF_HEADER, z, sizeof(z));
      uint8_t zpos[FRAM_SIZE_POS];
      memset(zpos, 0, sizeof(zpos));
      fram.write(FRAM_OFF_POS, zpos, sizeof(zpos));
    }
    delay(250);
    ESP.restart();
    return;
  }

  // SoftAP beim Boot: linken Service-Taster (GPIO47) gedrueckt halten.
  // (Beide Taster = Werksreset oben; hier nur links.)
  if (board.readServiceLeft()) {
    g_wlanWanted = true;
    board.setLed(true);
    Serial.println("[WLAN] SoftAP angefordert (GPIO47 beim Boot)");
  }

  // FRAM laden / aus NVS migrieren / Defaults schreiben
  g_storeOk = g_store.begin(Wire, makeStoreRefs());
  g_pwmMaxAbsCmd = g_pwmMaxAbsNv;
  g_pwmMaxAbs = g_pwmMaxAbsNv;

  board.applyHardwareProfile(g_encType);

  if (g_encType == ENCTYPE_ABSOLUTE_SSI || g_encType == ENCTYPE_INCLINOMETER) {
    g_windEnable = false;
  }
  // Typ 5 teilt keine Pins mit Wind — Wind bleibt verfügbar.
  if ((g_encType == ENCTYPE_INCLINOMETER || g_encType == ENCTYPE_HH12) &&
      g_endstopCount == 1) {
    g_endstopCount = 0;
  }

  // Endschalter-Anzahl aus FRAM (0/1/2); Absolut-Default 0 kommt aus unpack ohne Flag.
  if (g_endstopCount > 2) g_endstopCount = 2;
  board.setEndstopCount(g_endstopCount);
  board.setEndstopSwap(g_endSwap);
  board.setEndstopActiveHigh(g_endInv);

  // Persistente Wind-Offsets in den Wind-Sensor uebernehmen
  // (Speed-Offset bleibt kompatibel zum alten Analogsensor: km/h)
  board.setWindSpeedOffsetKmh(g_anemoOffsetKmh);
  board.setWindDirOffsetDeg(g_windDirOffsetDeg);

  // Wind-Sensor Enable aus Preferences anwenden (nur wenn Hardware vorhanden)
  if (board.isWindHardwareAvailable()) {
    board.setWindEnable(g_windEnable);
    board.startWindTask();
  } else {
    board.setWindEnable(false);
  }
  if (board.isInclinoHardwareAvailable()) {
    board.startInclinoTask();
  }

  // -------------------------
  // HW-Variante (vor motor.begin: Enable/nSLEEP noch Pulldown-LOW)
  // -------------------------
  const HwVariant hwVar = board.detectHwVariant();
  Serial.print("[HW] Variante: ");
  Serial.println(hwVar == HW_DRV8701 ? "DRV8701E" : "BTN8982");

  // LB-LED: Erkennung sichtbar machen — BTN 10× schnell, DRV 5× schnell
  {
    const int blinks = (hwVar == HW_DRV8701) ? 5 : 10;
    constexpr uint32_t kHalfMs = 60;
    for (int i = 0; i < blinks; i++) {
      board.setLed(true);
      delay(kHalfMs);
      board.setLed(false);
      delay(kHalfMs);
    }
  }

  // Bei erstem Boot oder Platinenwechsel Strom-Defaults der Variante setzen
  if (g_hwVariantStored == 0 || g_hwVariantStored != (uint8_t)hwVar) {
    if (hwVar == HW_DRV8701) {
      g_isSoftWarnMv = 4000;  // mA
      g_isHardStopMv = 6000;  // mA
    } else {
      g_isSoftWarnMv = 250;   // mV
      g_isHardStopMv = 350;   // mV
    }
    g_hwVariantStored = (uint8_t)hwVar;
    if (g_storeOk) (void)g_store.saveConfig();
    Serial.println("[HW] Strom-Defaults fuer erkannte Variante uebernommen");
  }

  motor.setDriveMode(hwVar == HW_DRV8701 ? DRIVE_PH_EN : DRIVE_IN1_IN2);
  motor.begin(PWM_GPIO_IN1, PWM_GPIO_IN2, ENABLE_GPIO, PWM_FREQUENCY_HZ, 10UL * 1000UL * 1000UL);
  motor.setPolarityInvert(g_motInvert);

  // Fuer die IS-Auto-Kalibrierung messen wir bei PWM=0.
  // Wichtig: Wir lassen den Treiber ENABLED, weil manche Hardware den IS-Pegel
  // im "enabled" Zustand geringfuegig anders haben kann als komplett disabled.
  // Bewegung ist ausgeschlossen, weil PWM=0 und keine Bremse aktiv ist.
  // DRV: nSLEEP HIGH, EN=LOW — SO-Offset bei stillstehender Bruecke.
  motor.enable(true);
  motor.brake(false);
  motor.stopPwm();

  // -------------------------
  // IS Auto-Kalibrierung (Grundoffset)
  // -------------------------
  // Manche Treiber/Boards zeigen einen stabilen IS-Offset, auch wenn die H-Bruecke aus ist.
  // Diesen Offset messen wir einmalig nach dem Start und ziehen ihn waehrend des Betriebs ab.
  if (g_isAutoCalEnabled) {
    delay(g_isAutoCalSettleMs);
    g_isAutoOffset1Mv = measureIsOffsetMv(true);
    if (hwVar == HW_DRV8701) {
      g_isAutoOffset2Mv = 0; // IS2 = SNSOUT digital, kein Offset
    } else {
      g_isAutoOffset2Mv = measureIsOffsetMv(false);
    }
  } else {
    g_isAutoOffset1Mv = 0;
    g_isAutoOffset2Mv = 0;
  }

  // Motor jetzt aktivieren (ab hier gilt: Safety entscheidet, was wirklich ausgegeben wird)
  motor.enable(true);
  motor.stopPwm();

  // -------------------------
  // Safety
  // -------------------------
  safetyCfg = SafetyConfig{};
  safetyCfg.hwVariant = hwVar;
  // Endschalter-Sperre nur wenn gewuenscht UND mindestens ein Kontakt konfiguriert.
  safetyCfg.restrictEndstops = g_restrictEndstops && (g_endstopCount > 0);
  safetyCfg.latchErrorOnEndstop = true;
  safetyCfg.cmdTimeoutMs = g_cmdTimeoutMs;

  // Endschalter-Entprellung
  safetyCfg.endstopDebounceMs = g_endstopDebounceMs;

  // Richtungskonvention PWM <-> Endschalter
  safetyCfg.dutyPositiveMovesRightEndstop = g_safetyDutyPositiveMovesRightEndstop;

  // Stromueberwachung (BTN: mV, DRV: mA — gleiche Felder)
  safetyCfg.currentMonitorEnabled = g_currentMonitorEnabled;
  safetyCfg.isSoftWarnMv = g_isSoftWarnMv;
  safetyCfg.isHardStopMv = g_isHardStopMv;
  safetyCfg.isGraceMs = g_isGraceMs;
  safetyCfg.isHardHoldMs = g_isHardHoldMs;
  safetyCfg.isFilterLen = g_isFilterLen;
  safetyCfg.isSampleIntervalMs = g_isSampleIntervalMs;

  // IS-Offsets: gemessener Auto-Offset + optionaler manueller Trim
  int32_t off1 = (int32_t)g_isAutoOffset1Mv + g_isTrim1Mv;
  int32_t off2 = (int32_t)g_isAutoOffset2Mv + g_isTrim2Mv;
  if (off1 < 0) off1 = 0;
  if (off2 < 0) off2 = 0;
  safetyCfg.isOffset1Mv = (uint32_t)off1;
  safetyCfg.isOffset2Mv = (uint32_t)off2;
  // Blockade-/Stall-Erkennung
  safetyCfg.stallMonitorEnabled = g_stallMonitorEnabled;
  // Stall-Arming-Schwelle: getrennt von g_minPwm, damit Mini-Schritte nicht sofort SE_STALL ausloesen.
  // Empfehlung: g_minStallPwm = g_minPwm + 2..5
  safetyCfg.stallArmDutyAbs = g_minStallPwm;
  safetyCfg.stallTimeoutMs = g_stallTimeoutMs;
  safetyCfg.stallMinCounts = g_stallMinCounts;
  if (g_encType == ENCTYPE_ABSOLUTE_SSI) {
    safetyCfg.stallAbsoluteEncoder = false; // Counts sind fortlaufend (getCountsExtended)
    safetyCfg.stallCountsPerRev = 0;
    // 4096 CPR: 10 Counts ~0,88deg — beim langsamen Anlauf zu streng.
    if (safetyCfg.stallMinCounts > 3u) {
      safetyCfg.stallMinCounts = 3u;
    }
  } else if (g_encType == ENCTYPE_INCLINOMETER) {
    // Synthetische Counts = Deg01 (1 Count = 0,01°)
    safetyCfg.stallAbsoluteEncoder = false;
    safetyCfg.stallCountsPerRev = 0;
    if (safetyCfg.stallMinCounts > 5u) {
      safetyCfg.stallMinCounts = 5u;
    }
  } else if (g_encType == ENCTYPE_HH12) {
    // Synthetische Deg01-Counts; 3 HH12-Schritte ≈ 27 Deg01
    safetyCfg.stallAbsoluteEncoder = false;
    safetyCfg.stallCountsPerRev = 0;
    if (safetyCfg.stallMinCounts > 27u) {
      safetyCfg.stallMinCounts = 27u;
    }
  }

  // Typ 1/2 Multi-Turn: 1. Runde rechts durchfahren, 2. Runde Endstop=Fehler
  safetyCfg.twoRevEndstopPolicy =
      (g_encType == ENCTYPE_MOTOR_AXIS || g_encType == ENCTYPE_RING_OUTPUT);
  safetyCfg.axisPosDeg01 = &g_safetyPosDeg01;
  safetyCfg.axisMaxDeg01 = &g_axisMaxDeg01;

  safety.begin(&board, safetyCfg);
  safety.setSerialLogging(g_debug);

  // -------------------------
  // Encoder
  // -------------------------
  EncoderAxisConfig ecfg;
  ecfg = EncoderAxisConfig{};

  ecfg.pinA = ENC_PIN_A;
  ecfg.pinB = ENC_PIN_B;

  ecfg.mode = g_encMode;
  ecfg.cpuCore = 0;
  ecfg.serviceIntervalUs = 200;
  ecfg.glitchNs = 200;

  ecfg.encType = g_encType;
  // Typ 3: SSI-Mapping; Typ 1/2: setInvertDirection nach begin() fuer Getter-Negation
  ecfg.ssiInvertDirection = g_encInvert;

  if (g_encType == ENCTYPE_ABSOLUTE_SSI) {
    ecfg.ssiClockPin = ENC_SSI_CLOCK_PIN;
    ecfg.ssiDataPin = ENC_SSI_DATA_PIN;
    ecfg.ssiZeroPin = ENC_SSI_ZERO_PIN;
    ecfg.rangeDegOffsetDeg01 = 0;
    ecfg.axisMaxDeg01 = g_axisMaxDeg01;
  } else if (g_encType == ENCTYPE_INCLINOMETER) {
    ecfg.inclinoBoard = &board;
    ecfg.rangeDegOffsetDeg01 = 0;
    ecfg.axisMaxDeg01 = (g_axisMaxDeg01 > 0) ? g_axisMaxDeg01 : 9000;
    ecfg.countsPerRevActual = 36000; // 1 Count = 1 Deg01
    ecfg.zEnabled = false;
    ecfg.zCorrEnabled = false;
  } else if (g_encType == ENCTYPE_HH12) {
    ecfg.hh12ClkPin = ENC_HH12_CLK_PIN;
    ecfg.hh12DataPin = ENC_HH12_DATA_PIN;
    ecfg.hh12CsPin = ENC_HH12_CS_PIN;
    ecfg.hh12ZeroRaw = g_hh12ZeroValid ? g_hh12ZeroRaw : 0;
    ecfg.hh12MountDeg = g_hh12MountDeg;
    ecfg.hh12CalDeg01 = g_hh12CalDeg01;
    ecfg.hh12Lim180 = g_hh12Lim180;
    ecfg.rangeDegOffsetDeg01 = 0;
    ecfg.axisMaxDeg01 = (g_axisMaxDeg01 > 0) ? g_axisMaxDeg01 : 9000;
    ecfg.countsPerRevActual = 36000; // 1 Count = 1 Deg01
    ecfg.zEnabled = false;
    ecfg.zCorrEnabled = false;
  } else {
    ecfg.rangeDegOffsetDeg01 = g_dgOffsetDeg01;
    ecfg.axisMaxDeg01 = g_axisMaxDeg01;

    if (g_encType == ENCTYPE_RING_OUTPUT) {
      ecfg.zEnabled = true;
      ecfg.zPin = ENC_PIN_Z;
      ecfg.zActiveHigh = ENC_Z_ACTIVE_HIGH;

      ecfg.zMinIntervalUs = 2000;
      ecfg.zMinAbsStepsBetween = 200;

      ecfg.zCorrEnabled = true;
      ecfg.zExpectedStepsBetweenZ = 2000;
      ecfg.zMaxAbsErrorSteps = 20;
      ecfg.zCorrGain = 1.0f;
  } else {
    ecfg.zEnabled = false;
    ecfg.zCorrEnabled = false;
    }
    ecfg.countsPerRevActual = 0;
  }

  if (!encoder.begin(ecfg)) {
    if (g_debug) Serial.println("FEHLER: Encoder begin() fehlgeschlagen!");
  }
  // Encoder-Richtung (Typ 1/2 Counts; Typ 3 ssiInvertDirection; Typ 4 ignoriert; Typ 5 Soft)
  if (g_encType != ENCTYPE_INCLINOMETER) {
    encoder.setInvertDirection(g_encInvert);
  }

  // SSI-Turn aus FRAM laden (nach begin, weil begin den Turn auf 0 setzt).
  if (g_encType == ENCTYPE_ABSOLUTE_SSI && g_storeOk) {
    uint8_t st = 0;
    int32_t sld = -1;
    if (loadSsiTurnState(st, sld)) {
      encoder.loadSsiTurn(st);
    }
  }

  // -------------------------
  // Homing (nur Typ 1/2 — Typ 3/4/5: Absolutlage ohne Homing-Seek)
  // -------------------------
  if (g_encType != ENCTYPE_ABSOLUTE_SSI && g_encType != ENCTYPE_INCLINOMETER &&
      g_encType != ENCTYPE_HH12) {
  HomingConfig hcfg;
  hcfg = HomingConfig{};
  hcfg.fastPwmPercent = g_homeFastPwmPercent;
  hcfg.seekMinPwmPercent = g_homeSeekMinPwmPercent;

  // Erwartete Counts pro 360deg (fuer Rampen-Skalierung):
  // - Ring/Abtrieb: g_homeExpectedCountsRing
  // - Motorachse:   g_homeExpectedCountsMotor
  int32_t expectedCounts = (g_encType == ENCTYPE_MOTOR_AXIS) ? g_homeExpectedCountsMotor : g_homeExpectedCountsRing;
  if (expectedCounts <= 0) expectedCounts = g_homeExpectedCountsRing;
  hcfg.expectedCountsPerRevHint = expectedCounts;

  // Rampen-Counts aus Ring-Basiswerten ableiten (kalibriert fuer 160k CPR).
  // Skalierung linear zum aktiven Erwartungswert (Ring oder Motor), nicht zum
  // aktuellen g_homeExpectedCountsRing — sonst scale=1 bei ENCTYPE_RING_OUTPUT.
  const float scale = (float)expectedCounts / (float)k_homeRampScaleBasisCountsRing;
  hcfg.seekMinRampCounts = (int32_t)lroundf((float)g_homeSeekMinRampCountsRing * scale);
  hcfg.seekMinOverrunCounts = (int32_t)lroundf((float)g_homeSeekMinOverrunCountsRing * scale);
  hcfg.seekMaxAccelRampCounts = (int32_t)lroundf((float)g_homeSeekMaxAccelRampCountsRing * scale);
  hcfg.seekMaxDecelStartCounts = (int32_t)lroundf((float)g_homeSeekMaxDecelStartCountsRing * scale);
  hcfg.seekMaxDecelRampCounts = (int32_t)lroundf((float)g_homeSeekMaxDecelRampCountsRing * scale);
  if (hcfg.seekMinRampCounts < 1) hcfg.seekMinRampCounts = 1;
  if (hcfg.seekMinOverrunCounts < 0) hcfg.seekMinOverrunCounts = 0;
  if (hcfg.seekMaxAccelRampCounts < 1) hcfg.seekMaxAccelRampCounts = 1;
  if (hcfg.seekMaxDecelStartCounts < 0) hcfg.seekMaxDecelStartCounts = 0;
  if (hcfg.seekMaxDecelRampCounts < 1) hcfg.seekMaxDecelRampCounts = 1;
  if (hcfg.seekMaxDecelStartCounts > expectedCounts) hcfg.seekMaxDecelStartCounts = expectedCounts;

  hcfg.returnRampDeg = g_homeReturnRampDeg;
  // Approach (langsam) nutzt bewusst g_minPwm (Creep-Minimum), damit der Motor sicher laeuft
  // und der Schaltpunkt des Endschalters reproduzierbar ist.
  // Backoff bleibt separat ueber g_homeBackoff einstellbar.
  hcfg.approachPwmPercent = g_minPwm;
  hcfg.backoffPwmPercent = g_homeBackoff;
  hcfg.returnToZero = g_homeReturnToZero;
  hcfg.segmentTimeoutMs = g_homeTimeoutMs;
  hcfg.backlashMeasuredToModelScale = g_homeBacklashMeasScale;
  homing.begin(&board, &motor, &encoder, hcfg);

  // FRAM-POS Restore (Typ 1/2): nach einmaligem Homing/SETREF ohne erneutes Homing.
  // moveActive (Strom weg waehrend Fahrt): mit Endschaltern -> erneut homen;
  // ohne Endschalter (endstopCount==0) -> trotzdem restore (kein Homing moeglich).
  if (g_storeOk) {
    RotorPersistPos pos{};
    if (g_store.loadPos(pos)) {
      const bool moveActive = g_store.isPosMoveActive();
      const bool forceRehome = moveActive && (g_endstopCount > 0);
      if (forceRehome) {
        homing.setReferenced(false);
        g_backlashDeg01 = 0;
        if (g_debug) Serial.println("[POS] moveActive — Homing erforderlich");
      } else if (g_store.isPosHomeValid() &&
                 (pos.encTypeU8 == (uint8_t)g_encType) &&
                 pos.countsPerRev > 100) {
        encoder.setCountsPerRevActual(pos.countsPerRev);
        encoder.setCounts((long)pos.encoderCounts);
        g_backlashDeg01 = pos.backlashDeg01;
        if (g_backlashDeg01 < 0) g_backlashDeg01 = -g_backlashDeg01;
        homing.setReferenced(true);
        if (moveActive && g_endstopCount == 0) {
          g_store.setMoveActive(false);
          if (g_debug) Serial.println("[POS] moveActive ignoriert (keine Endschalter)");
        }
        if (g_debug) {
          Serial.print("[POS] restored counts=");
          Serial.print(pos.encoderCounts);
          Serial.print(" cpr=");
          Serial.print(pos.countsPerRev);
          Serial.print(" backlashDeg01=");
          Serial.println(g_backlashDeg01);
        }
      } else {
        homing.setReferenced(false);
        g_backlashDeg01 = 0;
      }
    } else {
      homing.setReferenced(false);
      g_backlashDeg01 = 0;
    }
  } else {
    homing.setReferenced(false);
    g_backlashDeg01 = 0;
  }
  } else {
    HomingConfig hcfg = HomingConfig{};
    homing.begin(&board, &motor, &encoder, hcfg);
    homing.setReferenced(false);
    g_backlashDeg01 = 0;
  }

  // -------------------------
  // Motion
  // -------------------------
  MotionConfigPointers mcfg;
  mcfg = MotionConfigPointers{};

  mcfg.handSpeedPercent = &g_handSpeedPercent;

  mcfg.posTimeoutMs = &g_posTimeoutMs;

  mcfg.arriveTolDeg01 = &g_arriveTolDeg01;
  mcfg.arriveHoldMs = &g_arriveHoldMs;

  mcfg.speedMeasIntervalMs = nullptr; // optional, Default in MotionController
  // Debug-Schalter fuer MotionController: vMeas und aehnliches nur berechnen, wenn Debug aktiv ist.
  mcfg.debugEnabled = &g_debug;
  mcfg.rampDistDeg = &g_rampDistDeg;

  mcfg.fineWindowDeg01 = &g_fineWindowDeg01;
  // Feinphase-Creep-PWM: wir nutzen g_minPwm als gemeinsamen Wert
  mcfg.finePwmAbs = &g_minPwm;
  mcfg.fineBrakeHoldMs = &g_fineBrakeHoldMs;
  mcfg.fineBrakeLeadDeg01 = &g_fineBrakeLeadDeg01;

  mcfg.pwmMaxAbs = &g_pwmMaxAbs;
  // Mindest-PWM zum Anlaufen: identisch mit g_minPwm
  mcfg.pwmKickMinAbs = &g_minPwm;
  mcfg.pwmSlewPerSec = nullptr; // optional, Default in MotionController
  mcfg.pwmSlewAutoFromRamp = nullptr; // Auto-Slew hier ohne Bedeutung
  mcfg.backlashDeg01 = &g_backlashDeg01;

  mcfg.axisWrapEnabled = &g_axisWrapEnabled;
  mcfg.axisMinDeg01 = &g_axisMinDeg01;
  mcfg.axisMaxDeg01 = &g_axisMaxDeg01;
  mcfg.serviceJog = &g_serviceJog;
  mcfg.setupMode = &g_setupMode;
  mcfg.softApActive = &g_wlanActive;

  motion.begin(&board, &motor, &encoder, &homing, mcfg);


  // -------------------------
  // Temperatur-Sensoren (DS18B20)
  // -------------------------
  // Sensor 0: Umgebung (GETTEMPA)
  // Sensor 1: Motor    (GETTEMPM) -> optional (g_motorTempSensorEnabled)
  (void)temps.begin(g_tempOneWirePin, g_motorTempSensorEnabled, g_tempIntervalMs);

  // Falls die OneWire-Reihenfolge der Sensoren nicht passt: logische Zuordnung tauschen.
  temps.setSwapTemp(g_tempSwapSensors);

  // -------------------------
  // LoadMonitor (Kalibrierung + Statistik)
  // -------------------------
  // - Baseline (SETCAL) und Live-Statistik werden in Preferences gespeichert.
  // - Warnungen (Wind/Reibung/Temperatur) werden als Safety-WARN gesammelt (GETWARN).
  LoadMonitorConfigPointers lcfg;
  lcfg = LoadMonitorConfigPointers{};

  lcfg.rampDistDeg = &g_rampDistDeg;
  lcfg.calIgnoreRampDeg = &g_calIgnoreRampDeg;
  lcfg.statMinMoveDeg = &g_statMinMoveDeg;
  lcfg.accIgnoreRampDeg = &g_accIgnoreRampDeg;

  lcfg.coldTempDegC = &g_coldTempDegC;
  lcfg.coldExtraDragPct = &g_coldExtraDragPct;

  lcfg.tempWarnAmbientC = &g_tempWarnAmbientC;
  lcfg.tempWarnMotorC = &g_tempWarnMotorC;

  lcfg.dragWarnPct = &g_dragWarnPct;
  lcfg.dragWarnBinsPct = &g_dragWarnBinsPct;
  lcfg.dragPersistMoves = &g_dragPersistMoves;

  lcfg.windPeakPct = &g_windPeakPct;
  lcfg.windCoherenceMin = &g_windCoherenceMin;
  lcfg.axisMaxDeg01 = &g_axisMaxDeg01;

  // PWM-Kopplung fuer die automatische 3-Stufen-Kalibrierfahrt (SETCAL):
  // LoadMonitor steuert waehrend SETCAL den Laufzeit-Sollwert selbst und
  // liest den geglaetteten Istwert, um auf das Einschwingen zu warten bzw.
  // die Baseline PWM-abhaengig zu interpolieren.
  lcfg.pwmMaxAbsCmd = &g_pwmMaxAbsCmd;
  lcfg.pwmMaxAbsLive = &g_pwmMaxAbs;

  // Ziel-PWM der 3 Kalibrierstufen (SETCALPWM1-3), ersetzt die compiled-in
  // Default-Werte in LoadMonitor.cpp (CAL_STAGE_PWM) zur Laufzeit.
  lcfg.calStagePwm1 = &g_calStagePwm1;
  lcfg.calStagePwm2 = &g_calStagePwm2;
  lcfg.calStagePwm3 = &g_calStagePwm3;

  // FRAM optional (falls Probe fehlschlaegt): ohne Store keine Cal-Persistenz.
  loadMon.begin(g_storeOk ? &g_store : nullptr, &safety, &motion, &temps, lcfg);

  // -------------------------
  // RS485 Proto
  // -------------------------
  // RX-Puffer bewusst vor begin() vergroessern, damit der UART-Treiber
  // eingehende Bursts sicher zwischenlagern kann.
  Serial1.setRxBufferSize(RS485_RX_BUFFER_BYTES);

  rs485.begin(Serial1, RS485_BAUD,
              (int)PIN_RS485_RX,
              (int)PIN_RS485_TX,
              g_slaveId,
              RS485_TPRE_US,
              RS485_TPOST_US,
              RS485_RX_BUFFER_BYTES);

  // -------------------------
  // RS485 Dispatcher
  // -------------------------
  Rs485DispatcherConfig dcfg;
  dcfg = Rs485DispatcherConfig{};

  dcfg.ownSlaveId = &g_slaveId;
  dcfg.rotorType = &g_rotorType;
  dcfg.antSelect = &g_antSelect;
  dcfg.debug = &g_debug;
  dcfg.logFrames = &g_logRs485Frames;

  dcfg.axisMinDeg01 = &g_axisMinDeg01;
  dcfg.axisMaxDeg01 = &g_axisMaxDeg01;

  // DGOFFSET (rechter Endschalter-Versatz)
  dcfg.dgOffsetDeg01 = &g_dgOffsetDeg01;

  // DGCAL (Feinjustage GETPOSDG/SETPOSDG)
  dcfg.dgCalDeg01 = &g_dgCalDeg01;

  // Home-Position (Ziel des HOME-Kommandos)
  dcfg.homePosDeg01 = &g_homePosDeg01;


// Persistente Parameter (RS485 SET/GET -> FRAM)
dcfg.store = g_storeOk ? &g_store : nullptr;

dcfg.homeFastPwmPercent = &g_homeFastPwmPercent;
dcfg.homeBackoff        = &g_homeBackoff;
dcfg.homeReturnToZero   = &g_homeReturnToZero;
dcfg.homeTimeoutMs      = &g_homeTimeoutMs;
dcfg.homeBacklashMeasScale = &g_homeBacklashMeasScale;

dcfg.posTimeoutMs       = &g_posTimeoutMs;

dcfg.handSpeedPercent   = &g_handSpeedPercent;

dcfg.cmdTimeoutMs       = &g_cmdTimeoutMs;
dcfg.jogTimeoutMs       = &g_jogTimeoutMs;

dcfg.isSoftWarnMv       = &g_isSoftWarnMv;
dcfg.isHardStopMv       = &g_isHardStopMv;

// IS Details (neu: EEPROM + RS485)
dcfg.isGraceMs          = &g_isGraceMs;
dcfg.isHardHoldMs       = &g_isHardHoldMs;
dcfg.isFilterLen        = &g_isFilterLen;

dcfg.arriveTolDeg01     = &g_arriveTolDeg01;

dcfg.rampDistDeg        = &g_rampDistDeg;

dcfg.minPwm             = &g_minPwm;

dcfg.stallTimeoutMs     = &g_stallTimeoutMs;

// Stall (neu: EEPROM + RS485)
dcfg.stallMonitorEnabled = &g_stallMonitorEnabled;
dcfg.minStallPwm         = &g_minStallPwm;
dcfg.stallMinCounts      = &g_stallMinCounts;

// PWM-Max: persistent (Default nach Neustart) + runtime override (SETPWM)
dcfg.pwmMaxAbsRuntime   = &g_pwmMaxAbsCmd;
dcfg.pwmMaxAbsStored    = &g_pwmMaxAbsNv;

// Anemometer-Offset (km/h)
dcfg.anemoOffsetKmh     = &g_anemoOffsetKmh;

// Masthoehe (m)
dcfg.mastHeightM        = &g_mastHeightM;

// Typ 5 Soft-Zero / INC-Pipeline
dcfg.hh12ZeroRaw        = &g_hh12ZeroRaw;
dcfg.hh12ZeroValid      = &g_hh12ZeroValid;
dcfg.hh12MountDeg       = &g_hh12MountDeg;
dcfg.hh12CalDeg01       = &g_hh12CalDeg01;
dcfg.hh12Lim180         = &g_hh12Lim180;

// Windrichtung-Offset (Grad)
dcfg.windDirOffsetDeg   = &g_windDirOffsetDeg;

// Antennen-Versatz 1..3 (Grad)
dcfg.antOffset1Deg      = &g_antOffset1Deg;
dcfg.antOffset2Deg      = &g_antOffset2Deg;
dcfg.antOffset3Deg      = &g_antOffset3Deg;
dcfg.angle1Deg          = &g_angle1Deg;
dcfg.angle2Deg          = &g_angle2Deg;
dcfg.angle3Deg          = &g_angle3Deg;
dcfg.antDp1             = &g_antDp1;
dcfg.antDp2             = &g_antDp2;
dcfg.antDp3             = &g_antDp3;
dcfg.antDis1            = &g_antDis1;
dcfg.antDis2            = &g_antDis2;
dcfg.antDis3            = &g_antDis3;
dcfg.antName1           = &g_antName1;
dcfg.antName2           = &g_antName2;
dcfg.antName3           = &g_antName3;

// Wind- & Richtungssensor Enable
dcfg.windEnable         = &g_windEnable;

// Homing/Encoder Zusatz (neu: EEPROM + RS485)
dcfg.homeSeekMinPwmPercent = &g_homeSeekMinPwmPercent;
dcfg.homeExpectedCountsRing = &g_homeExpectedCountsRing;
dcfg.homeExpectedCountsMotor = &g_homeExpectedCountsMotor;
dcfg.encTypeU8 = (uint8_t*)&g_encType; // Enum basiert auf uint8_t
dcfg.endstopCount = &g_endstopCount;
dcfg.encInvert = &g_encInvert;
dcfg.motInvert = &g_motInvert;
dcfg.endSwap = &g_endSwap;
dcfg.endInv = &g_endInv;
dcfg.backlashDeg01 = &g_backlashDeg01;
dcfg.encoderAxis = &encoder;
dcfg.motor = &motor;

// Neustart-Flags (werden von Rs485Dispatcher gesetzt)
dcfg.restartRequested = &g_restartRequested;
dcfg.restartAtMs      = &g_restartAtMs;

// SoftAP-Web-UI (SETWLAN/GETWLAN) + Service-JOG
dcfg.wlanWanted = &g_wlanWanted;
dcfg.wlanActive = &g_wlanActive;
dcfg.serviceJog = &g_serviceJog;
dcfg.setupMode = &g_setupMode;

  // Temperatur / LoadMonitor / Kalibrierung
  dcfg.tempWarnAmbientC = &g_tempWarnAmbientC;
  dcfg.tempWarnMotorC   = &g_tempWarnMotorC;
  dcfg.tempSwapSensors  = &g_tempSwapSensors;

  dcfg.calIgnoreRampDeg = &g_calIgnoreRampDeg;
  dcfg.statMinMoveDeg   = &g_statMinMoveDeg;
  dcfg.accIgnoreRampDeg = &g_accIgnoreRampDeg;

  dcfg.coldTempDegC     = &g_coldTempDegC;
  dcfg.coldExtraDragPct = &g_coldExtraDragPct;

  dcfg.dragWarnPct      = &g_dragWarnPct;
  dcfg.dragWarnBinsPct  = &g_dragWarnBinsPct;
  dcfg.dragPersistMoves = &g_dragPersistMoves;

  dcfg.windPeakPct      = &g_windPeakPct;
  dcfg.windCoherenceMin = &g_windCoherenceMin;

  dcfg.calStagePwm1     = &g_calStagePwm1;
  dcfg.calStagePwm2     = &g_calStagePwm2;
  dcfg.calStagePwm3     = &g_calStagePwm3;

  dcfg.homingKickTries = &g_homingKickTries;
  dcfg.homingKickNextMs = &g_homingKickNextMs;
  dcfg.homingKickSpacingMs = &g_homingKickSpacingMs;
  dcfg.homingKickMaxTries = &g_homingKickMaxTries;

  rs485Dispatcher.begin(&rs485, &board, &safety, &homing, &motion, &loadMon, &temps, dcfg);

  board.setLed(false);
  g_ledState = false;
  g_ledLastToggleMs = millis();

  if (g_debug) {
    Serial.println("Rotor ready (SETPOSDG + Rampe in Grad + GETPOSDG-Deadman optional)");
    Serial.print("[CFG] handSpeedPercent=");  Serial.println(g_handSpeedPercent, 1);
    Serial.print("[CFG] homeFast/Backoff=%=");
    Serial.print(g_homeFastPwmPercent, 1); Serial.print("/");
    Serial.println(g_homeBackoff, 1);
    Serial.print("[CFG] posPwmMaxAbs(applied/cmd)="); Serial.print(g_pwmMaxAbs, 1); Serial.print("/"); Serial.println(g_pwmMaxAbsCmd, 1);
    Serial.print("[CFG] rampDistDeg=");       Serial.println(g_rampDistDeg, 2);
    Serial.print("[CFG] minPwm=");            Serial.println(g_minPwm, 1);
    Serial.print("[CFG] minStallPwm=");       Serial.println(g_minStallPwm, 1);
    Serial.print("[CFG] cmdTimeoutMs=");      Serial.println(g_cmdTimeoutMs);

    Serial.print("[CFG] endstopDebounceMs="); Serial.println(g_endstopDebounceMs);
    Serial.print("[CFG] endstopCount=");      Serial.println((int)g_endstopCount);

    Serial.print("[CFG] IS enabled=");        Serial.println(g_currentMonitorEnabled ? 1 : 0);
    Serial.print("[CFG] IS softWarnMv=");     Serial.println(g_isSoftWarnMv);
    Serial.print("[CFG] IS hardStopMv=");     Serial.println(g_isHardStopMv);
    Serial.print("[CFG] IS graceMs=");        Serial.println(g_isGraceMs);
    Serial.print("[CFG] IS hardHoldMs=");     Serial.println(g_isHardHoldMs);
    Serial.print("[CFG] IS filterLen=");      Serial.println(g_isFilterLen);
    Serial.print("[CFG] IS sampleIntervalMs="); Serial.println(g_isSampleIntervalMs);

    Serial.print("[CFG] IS autoCal=");        Serial.println(g_isAutoCalEnabled ? 1 : 0);
    Serial.print("[CFG] IS autoOffsetMv IS1/IS2=");
    Serial.print(g_isAutoOffset1Mv); Serial.print("/"); Serial.println(g_isAutoOffset2Mv);
    Serial.print("[CFG] IS trimMv IS1/IS2=");
    Serial.print(g_isTrim1Mv); Serial.print("/"); Serial.println(g_isTrim2Mv);
    Serial.print("[CFG] IS appliedOffsetMv IS1/IS2=");
    Serial.print(safetyCfg.isOffset1Mv); Serial.print("/"); Serial.println(safetyCfg.isOffset2Mv);

    Serial.print("[CFG] Stall enabled=");     Serial.println(g_stallMonitorEnabled ? 1 : 0);
    Serial.print("[CFG] Stall timeoutMs=");   Serial.println(g_stallTimeoutMs);
    Serial.print("[CFG] Stall minCounts=");   Serial.println(g_stallMinCounts);


    // Neue Debug-Ausgabe: bewusst in 2 Zeilen halten (die CFG-Zeile ist bereits lang)
    Serial.print("[TEMP] devs="); Serial.print(temps.getDeviceCount());
    Serial.print(" ambC="); Serial.print(((float)temps.getAmbientScaled100())/100.0f, 2);
    Serial.print(" motC="); Serial.print(((float)temps.getMotorScaled100())/100.0f, 2);
    Serial.print(" motEn="); Serial.print(g_motorTempSensorEnabled ? 1 : 0);
    Serial.print(" swap="); Serial.println(g_tempSwapSensors ? 1 : 0);

    Serial.print("[LOAD] ramp="); Serial.print(g_rampDistDeg, 2);
    Serial.print(" calIg="); Serial.print(g_calIgnoreRampDeg, 1);
    Serial.print(" accIg="); Serial.print(g_accIgnoreRampDeg, 1);
    Serial.print(" statMinDeg="); Serial.print(g_statMinMoveDeg, 0);
    Serial.print(" dragWarn%="); Serial.print(g_dragWarnPct, 1);
    Serial.print(" dragBins%="); Serial.print(g_dragWarnBinsPct, 1);
    Serial.print(" dragN="); Serial.print(g_dragPersistMoves);
    Serial.print(" windPeak%="); Serial.print(g_windPeakPct, 1);
    Serial.print(" windCoh%="); Serial.print(g_windCoherenceMin, 1);
    Serial.print(" coldT="); Serial.print(g_coldTempDegC, 1);
    Serial.print(" cold+%="); Serial.println(g_coldExtraDragPct, 1);
  }
}

// ============================================================================

// ============================================================================
// PWM-Max Laufzeit-Rampe (SETPWM waehrend der Fahrt)
// ============================================================================
// Aenderung der Geschwindigkeit per RS485 (SETPWM) waehrend einer Bewegung:
// darf die PWM nicht springen. Deshalb gibt es zwei Werte:
// - g_pwmMaxAbsCmd : Sollwert (kommt direkt aus SETPWM/SETMAXPWM)
// - g_pwmMaxAbs    : geglaetteter Istwert, den MotionController wirklich nutzt
//
// Dadurch wirkt eine neue Geschwindigkeit immer weich (auch im Cruise),
// ohne die Feinphase (Creep) zu beeinflussen.
static float applySlewPercent(float target, float current, uint32_t dtMs, float slewPerSec) {
  if (!std::isfinite(target)) target = current;
  if (!std::isfinite(current)) current = target;

  if (dtMs == 0) return current;
  if (!std::isfinite(slewPerSec) || slewPerSec <= 0.0f) return current;

  const float maxStep = slewPerSec * ((float)dtMs / 1000.0f);
  float delta = target - current;

  if (delta > maxStep) delta = maxStep;
  if (delta < -maxStep) delta = -maxStep;

  return current + delta;
}

static void updatePwmMaxApplied(uint32_t dtMs) {
  // Slew-Rate fuer SETPWM/SETMAXPWM-Aenderungen:
  // 10%/s => 50->90 braucht ~4s, 90->50 braucht ~4s (deutlich sichtbar, kein Ruck).
  const float slewPerSec = 10.0f;

  float target = g_pwmMaxAbsCmd;
  if (!std::isfinite(target)) target = g_pwmMaxAbs;

  // Grenzen 0..100%
  if (target < 0.0f) target = 0.0f;
  if (target > 100.0f) target = 100.0f;

  // Max darf nicht unter Mindest-PWM fallen, sonst laufen kurze Bewegungen (und Feinphase) nicht sauber.
  if (target < g_minPwm) target = g_minPwm;

  // Nur SoftAP-Web: SETPWM sofort (Slider = JOG-Geschwindigkeit). Bus-Pfad: Slew bleibt.
  if (webUiIsActive()) {
    g_pwmMaxAbs = target;
    return;
  }

  g_pwmMaxAbs = applySlewPercent(target, g_pwmMaxAbs, dtMs, slewPerSec);
}

// ============================================================================
// Encoder-Bereichs-Offset zur Laufzeit uebernehmen
// ============================================================================
// Der DGOFFSET kann per RS485 zur Laufzeit geaendert werden.
// Damit er ohne Neustart wirkt, uebernehmen wir ihn hier in die EncoderAxis.
//
// Hinweis:
// - Diese Anpassung skaliert Counts<->Deg01 leicht um.
// - Wenn man sie waehrend der Bewegung aendert, "springt" die angezeigte Gradposition
//   entsprechend leicht. Sinnvoll ist daher: aendern im Stillstand.
static void updateEncoderRangeOffsetApplied() {
  if (g_encType == ENCTYPE_ABSOLUTE_SSI || g_encType == ENCTYPE_INCLINOMETER ||
      g_encType == ENCTYPE_HH12) return;
  static int32_t s_lastOff = INT32_MIN;
  if (s_lastOff == g_dgOffsetDeg01) return;
  s_lastOff = g_dgOffsetDeg01;

  encoder.setRangeDegOffsetDeg01(g_dgOffsetDeg01);

  if (g_debug) {
    Serial.print("[CFG] DGOFFSET Deg01=");
    Serial.print(g_dgOffsetDeg01);
    Serial.print(" (=");
    Serial.print((float)g_dgOffsetDeg01 / 100.0f, 2);
    Serial.println("deg)");
  }
}

// Achsmaximum (amax) kann per SETMAXDG zur Laufzeit geaendert werden.
// EncoderAxis braucht den Wert fuer SSI-Umrechnung / Selbstheilung.
static void updateEncoderAxisMaxApplied() {
  static int32_t s_lastAmax = INT32_MIN;
  if (s_lastAmax == g_axisMaxDeg01) return;
  s_lastAmax = g_axisMaxDeg01;
  encoder.setAxisMaxDeg01(g_axisMaxDeg01);
}

// Loop
// ============================================================================
void loop() {
  uint32_t nowMs = millis();

  // --------------------------------------------------------------------------
  // Neustart-Handling (durch RS485 SETENCTYPE/SETENCC.. angefordert)
  // --------------------------------------------------------------------------
  if (g_restartRequested) {
    // signed Differenz, damit millis()-Überlauf robust ist
    if ((int32_t)(nowMs - g_restartAtMs) >= 0) {
      if (g_debug) {
        Serial.println("[SYS] Neustart angefordert (EncoderType/EncoderCounts geaendert)");
      }
      // Kleiner Delay, damit Serial/RS485 noch sauber flushen kann.
      delay(50);
      ESP.restart();
      return;
    }
  }

  static uint32_t lastLoopMs = 0;
  uint32_t dtMs = (lastLoopMs == 0) ? 0 : (nowMs - lastLoopMs);
  lastLoopMs = nowMs;

  // RS485 zuerst, damit externe Kommandos auch dann schnell bedient werden,
  // wenn im Hintergrund andere Tasks laufen.
  rs485Dispatcher.update(nowMs);
  updateSoftApFromWanted();
  webUiLoop();
  g_wlanActive = webUiIsActive();
  updatePwmMaxApplied(dtMs);
  updateEncoderRangeOffsetApplied();
  updateEncoderAxisMaxApplied();

  encoder.update();
  if (g_encType == ENCTYPE_INCLINOMETER) {
    homing.setReferenced(encoder.isInclinoValid());
  }
  if (g_encType == ENCTYPE_HH12) {
    homing.setReferenced(encoder.isHh12Valid());
  }
  if (g_encType == ENCTYPE_ABSOLUTE_SSI) {
    homing.setReferenced(encoder.isSsiValid());

    // Einmalig nach erstem gueltigen SSI-Wert: Turn aus letzter logischer Position heilen,
    // falls sturn=0 aber wir eindeutig im Ueberdrehbereich standen (z.B. 382° → Roh 22°).
    if (g_storeOk && encoder.isSsiValid()) {
      static bool s_ssiTurnBootReconcileDone = false;
      if (!s_ssiTurnBootReconcileDone) {
        s_ssiTurnBootReconcileDone = true;
        if (encoder.getSsiTurn() == 0) {
          uint8_t stTmp = 0;
          int32_t lastDeg01 = -1;
          (void)loadSsiTurnState(stTmp, lastDeg01);
          const int32_t amax = (g_axisMaxDeg01 > 0) ? g_axisMaxDeg01 : 36000;
          if (lastDeg01 >= 36000 && lastDeg01 <= amax) {
            int32_t curDeg01 = 0;
            if (encoder.getPositionDeg01(curDeg01)) {
              const int32_t expectRaw = lastDeg01 - 36000;
              int32_t d = curDeg01 - expectRaw;
              if (d < 0) d = -d;
              // Rohwinkel muss zur gespeicherten Überdreh-Lage passen (±3°).
              if (d <= 300) {
                encoder.loadSsiTurn(1);
                saveSsiTurnState(1, lastDeg01);
              }
            }
          }
        }
      }
    }

    // Turn sofort persistieren (auch während Fahrt) — Kabelbruch-Schutz bei Stromausfall.
    // Ein einzelner kombinierter Flash-Write (statt zwei) haelt den unvermeidlichen
    // kurzen Aussetzer (Flash-Erase/Write blockiert kurz beide CPU-Kerne) so kurz wie moeglich.
    if (encoder.consumeSsiTurnDirty(nowMs) && g_storeOk) {
      const uint8_t turn = encoder.getSsiTurn();
      int32_t deg01 = 0;
      encoder.getPositionDeg01(deg01);
      if (saveSsiTurnState(turn, deg01)) {
        encoder.clearSsiTurnDirty();
      }
    }

    // Nach Ende einer Positionsfahrt Turn + logische Lage nochmals sichern
    // (auch wenn Turn sich nicht geändert hat — sldeg-Fallback für Reboot).
    {
      static bool s_wasMotionActive = false;
      const bool motionActive = motion.isMotionActive();
      if (s_wasMotionActive && !motionActive && g_storeOk && encoder.isSsiValid()) {
        int32_t deg01 = 0;
        if (encoder.getPositionDeg01(deg01)) {
          saveSsiTurnState(encoder.getSsiTurn(), deg01);
        }
      }
      s_wasMotionActive = motionActive;
    }
  }

  if (g_encType != ENCTYPE_ABSOLUTE_SSI && g_encType != ENCTYPE_INCLINOMETER &&
      g_encType != ENCTYPE_HH12) {
  homing.update(nowMs);
  rs485Dispatcher.updateHomingKickRetry(nowMs);
  }

  // ------------------------------------------------------------
  // Homing-Fehler sichtbar machen (sonst wuerde Homing einfach "still" stehen bleiben)
  // ------------------------------------------------------------
  // Wenn der HomingController in HOME_ERROR geht (z.B. Segment-Timeout), wird der Motor intern gestoppt.
  // Damit der Master das auch ueber GETERR/ERR-Broadcast sieht, latchen wir hier einen Safety-Fehler.
  // Wichtig:
  // - Wir ueberschreiben KEINEN bereits existierenden Safety-Fault (z.B. SE_STALL/SE_TIMEOUT).
  // - Quittierung erfolgt (wie gewuenscht) nur ueber SETREF (Rs485Dispatcher->clearFault()).
  static bool s_homeFailLatched = false;
  if (g_encType != ENCTYPE_ABSOLUTE_SSI && g_encType != ENCTYPE_INCLINOMETER &&
      g_encType != ENCTYPE_HH12) {
  if (homing.getState() == HOME_ERROR) {
    if (!safety.isFault() && !s_homeFailLatched) {
      safety.triggerEmergencyStop(SE_HOME_FAIL);
      s_homeFailLatched = true;
    }
  } else {
    // Sobald Homing wieder laeuft/idle ist, Marker loesen (damit ein neuer HOME_ERROR wieder gelatched wird)
    s_homeFailLatched = false;
  }
  }

  // Homing-Status nach dem Update
  const bool homingActive = homing.isActive();

  // Kalibrierfahrt (SETCAL) laeuft intern und darf NICHT am RS485-Deadman scheitern.
  const bool calActive = loadMon.isCalibrationRunning();

  // Im Homing ist es NORMAL, dass ein Endschalter aktiv wird (wir fahren ihn absichtlich an).
  // Deshalb duerfen wir waehrend Homing KEINEN Endstop-Fehler latchen, sondern nur clampen.
  // Ausserhalb Homing bleibt Endstop-Latching aktiv.
  // Multi-Turn-Endstop-Politik (nur Grenzen 0/amax) waehrend Homing AUS:
  // Vor CPR-Lernen ist die logische Position oft 0/ungueltig — sonst blockiert
  // Soft-Stop den Rueckzug vom rechten Endschalter (Motor summt, kein REF).
  static bool s_lastHomingForEndstopLatch = false;
  if (homingActive != s_lastHomingForEndstopLatch) {
    safety.setLatchErrorOnEndstop(!homingActive);
    const bool typ12 =
        (g_encType == ENCTYPE_MOTOR_AXIS || g_encType == ENCTYPE_RING_OUTPUT);
    safety.setTwoRevEndstopPolicy(!homingActive && typ12);
    s_lastHomingForEndstopLatch = homingActive;
  }

  // ------------------------------------------------------------
  // Endschalter-Ueberfahren im Homing (nur in ganz bestimmten States)
  // ------------------------------------------------------------
  // Hintergrund:
  // - Normalerweise klemmt Safety die PWM auf 0, sobald ein Endschalter aktiv ist
  //   und in diese Richtung gefahren werden soll.
  // - Fuer Phase A (MIN-Endschalter) wollen wir nach dem ersten Ausloesen noch
  //   ein kleines Stueck ueberfahren, um weich abzubremsen.
  // - Daher erlauben wir das Ueberfahren NUR im Overrun-State.
  const HomingState hs = homing.getState();
  const bool allowMinOverrun =
      (hs == HOME_SEEK_MIN_OVERRUN) || (hs == HOME_UNWIND_OVERRUN);
  const bool allowMaxOverrun = (hs == HOME_SEEK_MAX_OVERRUN);
  safety.setAllowPushIntoEndMin(allowMinOverrun);
  safety.setAllowPushIntoEndMax(allowMaxOverrun);

  // Ein-Kontakt-Modus: Seitenhinweis fuer Safety (Homing-State oder Positions-Haelfte)
  if (g_endstopCount == 1) {
    int8_t side = 0;
    if (homingActive) {
      side = homing.getEndstopSide();
    } else {
      int32_t pos = 0;
      if (encoder.getPositionDeg01(pos)) {
        const int32_t amax = (g_axisMaxDeg01 > 0) ? g_axisMaxDeg01 : 36000;
        side = (pos < (amax / 2)) ? (int8_t)-1 : (int8_t)+1;
      }
    }
    safety.setEndstopSide(side);
  } else {
    safety.setEndstopSide(0);
  }

  // Nach echtem Homing (nicht FRAM-Restore): Backlash + POS in FRAM speichern
  static bool s_prevHomingActive = false;
  const bool justFinishedHoming =
      s_prevHomingActive && !homingActive && isRotorReferenced() &&
      (g_encType == ENCTYPE_MOTOR_AXIS || g_encType == ENCTYPE_RING_OUTPUT);
  s_prevHomingActive =
      (g_encType != ENCTYPE_ABSOLUTE_SSI && g_encType != ENCTYPE_INCLINOMETER &&
       g_encType != ENCTYPE_HH12) &&
      homingActive;

  if (justFinishedHoming) {
    g_backlashDeg01 = homing.getBacklashDeg01();
    if (g_backlashDeg01 < 0) g_backlashDeg01 = -g_backlashDeg01;

    if (g_storeOk) {
      int32_t deg01 = 0;
      (void)encoder.getPositionDeg01(deg01);
      const int32_t cpr = encoder.getCountsPerRevActual();
      const long counts = encoder.getCountsDefault();
      g_store.savePosHome((uint8_t)g_encType, cpr, g_backlashDeg01,
                          (int32_t)homing.getBacklashCounts(),
                          (int32_t)counts, deg01);
    }

    if (g_debug) {
      Serial.print("[CFG] Homing done | encType=");
      Serial.print((g_encType == ENCTYPE_MOTOR_AXIS) ? "MOTOR_AXIS" : "RING_OUTPUT");
      Serial.print(" | CPRlearned=");
      Serial.print(homing.getCountsPerRevLearned());
      Serial.print(" | backlashDeg01=");
      Serial.println(g_backlashDeg01);
    }
  }

  // Typ 1/2: Position periodisch / an Bewegungsrändern in FRAM (nicht blockierend)
  if (g_storeOk &&
      (g_encType == ENCTYPE_MOTOR_AXIS || g_encType == ENCTYPE_RING_OUTPUT) &&
      isRotorReferenced() && !homingActive) {
    static bool s_wasIncMotion = false;
    static uint32_t s_lastPosSaveMs = 0;
    const bool mot = motion.isMotionActive();

    if (mot && !s_wasIncMotion) {
      // Ohne Endschalter: kein moveActive-Flag (Re-Home waere ohnehin unmoeglich).
      if (g_endstopCount > 0) g_store.setMoveActive(true);
      int32_t deg01 = 0;
      (void)encoder.getPositionDeg01(deg01);
      g_store.savePosSnapshot((int32_t)encoder.getCountsDefault(), deg01);
      s_lastPosSaveMs = nowMs;
    } else if (mot) {
      if ((nowMs - s_lastPosSaveMs) >= 50) {
        int32_t deg01 = 0;
        (void)encoder.getPositionDeg01(deg01);
        g_store.savePosSnapshot((int32_t)encoder.getCountsDefault(), deg01);
        s_lastPosSaveMs = nowMs;
      }
    } else if (s_wasIncMotion && !mot) {
      int32_t deg01 = 0;
      (void)encoder.getPositionDeg01(deg01);
      g_store.savePosSnapshot((int32_t)encoder.getCountsDefault(), deg01);
      if (g_endstopCount > 0) g_store.setMoveActive(false);
    }
    s_wasIncMotion = mot;
  }

  // Motion (ohne Safety)
  // Hinweis: Waehrend Homing ist motion.update() zwar aktiv, aber die PWM kommt aus dem HomingController.
  const float desiredDutyMotion = motion.update(nowMs, dtMs);

  // ------------------------------------------------------------
  // Positionsfahrt-Timeout -> echter Fehler (gelatched) + ERR Broadcast
  // ------------------------------------------------------------
  // Wenn die Positionsfahrt laenger als g_posTimeoutMs dauert, setzt der
  // MotionController ein Event-Flag. Wir wandeln das hier in einen Safety-Fault
  // um, damit:
  // - der Motor wie bei allen anderen Fehlern stoppt
  // - GETERR den Fehler liefert
  // - die asynchrone ERR:<id> Meldung als Broadcast rausgeht
  if (motion.consumePosTimeoutEvent()) {
    safety.triggerEmergencyStop(SE_POS_TIMEOUT);
  }

  // Fuer Safety ist entscheidend, welche PWM tatsaechlich "angefordert" wird:
  // - Im Homing setzt HomingController die PWM direkt am Motor -> dafuer nehmen wir motor.getLastDutySigned().
  // - In der Positionsfahrt (SETPOSDG) kommt die PWM aus dem MotionController -> desiredDutyMotion.
  float desiredDutyForSafety = homingActive ? motor.getLastDutySigned() : desiredDutyMotion;

  // ------------------------------------------------------------
  // Mindest-PWM (g_minPwm) als harter Untergrenzwert
  //
  // Anforderung (Mindest-PWM bei Bewegung):
  // - Sobald Bewegung gefordert ist (Duty != 0), darf die PWM niemals
  //   unter g_minPwm fallen - egal ob Homing, Positionsfahrt, Rampen etc.
  // - 0 bleibt 0 (Stop ist weiterhin moeglich).
  //
  // Hintergrund:
  // - Beim Homing (RIGHT FAST -> END_MAX) wird die PWM am Ende der Strecke
  //   herunter gerampt. Wenn dieser Wert unter g_minPwm faellt, kann es
  //   passieren, dass der Endschalter nicht mehr sicher gedrueckt wird
  //   und die Stall-Erkennung anspringt.
  // ------------------------------------------------------------
  if (fabsf(desiredDutyForSafety) > 0.01f) {
    const float absD = fabsf(desiredDutyForSafety);
    if (absD < g_minPwm) {
      desiredDutyForSafety = (desiredDutyForSafety > 0.0f) ? g_minPwm : -g_minPwm;
    }
  }

  // Deadman / Keepalive:
  // Waehrend Homing oder Positionsfahrt (RS485-gefuehrt) muss innerhalb g_cmdTimeoutMs
  // mindestens ein GUELTIGES Kommando vom Master empfangen werden, sonst Fault (SE_TIMEOUT).
  // Hinweis: Rs485Dispatcher setzt lastMotionCmdMs bei JEDEM gueltigen Master-Frame (auch GETIS etc.).
  const bool rsMotionActive = (homingActive || motion.isMotionActive());
  uint32_t lastMotionCmdMs = rs485Dispatcher.getLastGetPosCmdMs();
  if (lastMotionCmdMs == 0) lastMotionCmdMs = nowMs;
  // Keepalive erzwingen, wenn kein Master-GETPOSDG laeuft:
  // - interne Kalibrierfahrt
  // - SoftAP-Web / Service-JOG / Setup (lokale Bedienung ohne Deadman)
  if (calActive || g_serviceJog || g_setupMode || webUiIsActive()) {
    lastMotionCmdMs = nowMs;
  }

  // Safety (Strom + Stall + Endstops + Deadman)
  // SSI: fortlaufende Counts (inkl. Turn) — Ring-Delta auf 0..4095 wuerde bei Fahrten
  // >180° Fortschritt unterzaehlen und nahe der Wrap-Grenze falsch stallen.
  // Typ 1/2: RAW-Counts, damit Z-Korrektur keinen Fake-Fortschritt erzeugt.
  const long safetyEncCounts =
      (g_encType == ENCTYPE_ABSOLUTE_SSI) ? encoder.getCountsExtended()
      : (g_encType == ENCTYPE_INCLINOMETER || g_encType == ENCTYPE_HH12)
            ? encoder.getCountsDefault()
            : encoder.getCountsRaw();
  {
    int32_t posDeg01 = 0;
    if (encoder.getPositionDeg01(posDeg01)) {
      g_safetyPosDeg01 = posDeg01;
    }
  }
  // Stall-Erkennung darf waehrend STOP-/Richtungswechsel-Bremssequenzen nicht ausloesen.
  // Sonst kann es passieren, dass bei auslaufender PWM noch > Stall-Schwelle ist,
  // aber nur wenige Counts kommen (gewollt), und trotzdem SE_STALL gelatcht wird.
  // Service-JOG / Setup: Stall aus (Einmessen ohne Encoder-Gueltigkeit).
  safety.setStallMonitorEnabled(g_stallMonitorEnabled && !g_serviceJog && !g_setupMode);
  const float safeDuty = safety.update(nowMs, desiredDutyForSafety, rsMotionActive, lastMotionCmdMs, safetyEncCounts);

  // Motoransteuerung (Safety wirkt jetzt auch im Homing!)
  if (safety.isFault()) {
    // Fehler: Motor aus und Homing sofort abbrechen, damit Homing nicht in der naechsten Loop wieder PWM setzt.
    motor.stopPwm();
    if (homingActive) {
      homing.abort();
    }
    // Positionsfahrt sicher stoppen (damit nach Quittierung nicht "weiter gefahren" wird)
    motion.commandStopSoft();
    // Laufende Live-Statistik / Kalibrierung abbrechen
    loadMon.abortLiveMoveTracking();
    if (loadMon.isCalibrationRunning()) {
      loadMon.abortCalibration(nowMs);
    }
  } else {
    // Kein Fehler:
// - Wenn die Feinphase eine aktive Bremse anfordert: beide Ausgaenge HIGH (dynamische Bremse)
// - Sonst: normales PWM-Verhalten
const bool wantBrake = (!homingActive) && motion.isMotorBrakeRequested();

if (wantBrake) {
  motor.enable(true);
  motor.brake(true);
} else {
  // Bremse ggf. loesen, bevor wir wieder normal PWM/STOP machen
  if (motor.isBraking()) {
    motor.brake(false);
  }

  // PWM anwenden (im Homing ist safeDuty die Homing-PWM; in Motion die geregelte PWM)
  if (fabsf(safeDuty) < 0.01f) {
    motor.stopPwm();
  } else {
    motor.enable(true);

    // ------------------------------------------------------------
    // Harte Mindest-PWM:
    // - Sobald Bewegung gefordert ist (Duty != 0), niemals unter g_minPwm.
    // - 0 bleibt 0 (STOP bleibt moeglich).
    //
    // Dieser Clamp ist absichtlich direkt VOR der Motoransteuerung, damit
    // wirklich kein Pfad (Homing-Rampen, Positionsfahrt, Slew, etc.)
    // einen kleineren Duty ausgeben kann.
    // ------------------------------------------------------------
    float outDuty = safeDuty;
    const float absOut = fabsf(outDuty);
    if ((absOut > 0.01f) && (absOut < g_minPwm)) {
      outDuty = (outDuty > 0.0f) ? g_minPwm : -g_minPwm;
    }

    motor.setDutySigned(outDuty);
  }
}
  }


  // LoadMonitor: Statistik / Wind / Temperaturwarnungen aktualisieren
  loadMon.update(nowMs);

  // Zweiter RS485-Durchlauf pro loop():
  // Dadurch wird die maximale Antwortlatenz weiter reduziert, weil auch nach
  // Motion/Safety/LoadMonitor ein moeglicherweise bereits volles RX-Queue-Fenster
  // noch im selben loop()-Durchlauf abgearbeitet wird.
  rs485Dispatcher.update(nowMs);

  // ERR Broadcast beim Fault-Eintritt
  bool faultNow = safety.isFault();
  if (faultNow && !g_faultPrev) {
    uint8_t ec = safety.getErrorCode();
    if ((nowMs - g_lastErrBroadcastMs) > 200) {
      g_lastErrBroadcastMs = nowMs;
      if (ec != 0) rs485Dispatcher.sendErrBroadcast(ec);
    }
  }
  g_faultPrev = faultNow;

  // LED
  bool moving = isMovingByCommand(homingActive, safeDuty);
  updateLbLed(nowMs, moving, faultNow);

  // Debug: schneller und nur wenn wirklich Bewegung/Regelung aktiv ist
  if (g_debug) {
    static uint32_t lastMs = 0;
    if ((nowMs - lastMs) >= 50) {
      lastMs = nowMs;

      int32_t curDeg01 = 0;
      encoder.getPositionDeg01(curDeg01);

      MotionDebugSnapshot ms = motion.getDebugSnapshot(curDeg01);

      if (faultNow || homingActive || ms.posActive || fabsf(safeDuty) > 0.01f) {
        Serial.print("[DBG] fault=");
        Serial.print(faultNow ? 1 : 0);
        Serial.print(" err=");
        Serial.print((int)safety.getErrorCode());

        Serial.print(" | pos=");
        Serial.print(ms.posActive ? 1 : 0);
        Serial.print(" hom=");
        Serial.print(homingActive ? 1 : 0);
        Serial.print(" ref=");
        Serial.print(homing.isReferenced() ? 1 : 0);

        Serial.print(" | cur=");
        Serial.print(ms.curDeg01);
        Serial.print(" tgt=");
        Serial.print(ms.tgtDeg01);

        // Debug-Fehleranzeige: negativ bedeutet "über Soll" (tgt - cur).
        // Bei einseitigem Ankommen (cur >= tgt) steht am Ende damit immer ein Minus oder 0.
        const int32_t eDbgDeg01 = (int32_t)ms.tgtDeg01 - (int32_t)ms.curDeg01;

        Serial.print(" e=");
        Serial.print(eDbgDeg01);
// Modus/Phase fuer Debug (aus Zustaenden abgeleitet)
        const bool brkReq = motion.isMotorBrakeRequested();
        const bool brkAct = motor.isBraking();
        const bool fineExact = motion.isFineExactMode();
        const uint8_t fineRtry = motion.getFineExactRetryCount();
        const int32_t absErr01 = (ms.errDeg01 < 0) ? -ms.errDeg01 : ms.errDeg01;
        const bool inFine = (g_fineWindowDeg01 > 0) && (absErr01 <= g_fineWindowDeg01) && ms.posActive;
        const char* modeStr = (!ms.posActive) ? "IDLE" : (brkReq ? "FBRK" : (inFine ? "FINE" : "COARSE"));

        Serial.print(" | m=");
        Serial.print(modeStr);
        Serial.print(" brkReq=");
        Serial.print(brkReq ? 1 : 0);
        Serial.print(" brkAct=");
        Serial.print(brkAct ? 1 : 0);
        Serial.print(" ex=");
        Serial.print(fineExact ? 1 : 0);
        Serial.print(" rtry=");
        Serial.print((int)fineRtry);
        Serial.print(" win=");
        Serial.print(g_fineWindowDeg01);

        Serial.print(" | v=");
        Serial.print(ms.speedMeasDegPerSec, 2);

        Serial.print(" | dDes=");
        Serial.print(desiredDutyForSafety, 1);
        Serial.print(" dSafe=");
        Serial.print(safeDuty, 1);

        Serial.print(" | mDuty=");
        Serial.print(motor.getLastDutySigned(), 1);


        // Stromwerte (IS) in mV:
        // - avg/raw sind NACH Offset-Abzug (diese Werte zaehlen fuer Soft/Hard-Limits)
        // - (adc) ist der Rohwert VOR Offset-Abzug (nur Diagnose)
        SafetyIsSnapshot isSnap = safety.getIsSnapshot();
        Serial.print(" | IS1=");
        Serial.print(isSnap.avg1);
        Serial.print("/");
        Serial.print(isSnap.raw1);
        Serial.print("(");
        Serial.print(isSnap.adc1);
        Serial.print(")");
        Serial.print(" IS2=");
        Serial.print(isSnap.avg2);
        Serial.print("/");
        Serial.print(isSnap.raw2);
        Serial.print("(");
        Serial.print(isSnap.adc2);
        Serial.print(")");

        Serial.print(" | maxC=");
        Serial.print(encoder.getCountsPerRevActual());

        // Encoder-/Backlash-/Z-Diagnose
        if (encoder.getEncoderType() == ENCTYPE_MOTOR_AXIS) {
          Serial.print(" | BLcfg=");
          Serial.print(ms.backlashCfgDeg01);
          Serial.print(" BLap=");
          Serial.print(ms.backlashAppliedDeg01);
          Serial.print(" lastDir=");
          Serial.print(ms.lastMoveDirNonZero);
          Serial.print(" dir=");
          Serial.print(ms.moveDir);
        } else {
          const EncoderZStats zs = encoder.getZStats();
          Serial.print(" | Zcnt=");
          Serial.print(zs.zCount);
          Serial.print(" dz=");
          Serial.print(zs.dzSteps);
          Serial.print(" zErr=");
          Serial.print(zs.zErrSteps);
          Serial.print(" off=");
          Serial.print(zs.corrOffsetSteps);
        }

        Serial.println();
      }
    }
  }

  // RS485 erneut: Telegramme, die waehrend motion/safety/homing eingetroffen sind,
  // noch in derselben Loop-Runde beantworten. Sonst bestimmt die Loop-Dauer die
  // ACK-Latenz -> Master-Timeout trotz korrekt empfangenen SETPOSDG.
  rs485Dispatcher.update(millis());
}
