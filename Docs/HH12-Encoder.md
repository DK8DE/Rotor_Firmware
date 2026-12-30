# Encoder Typ 5: HH12 / AS5045

## Anschluss

| Signal | ESP32-S3 GPIO |
|--------|---------------|
| CLK    | 10            |
| DATA   | 11            |
| CS     | 5             |

Diese Pins werden bei Typ 1/2 für PCNT A/B/Z genutzt. Bei `SETENCTYPE:5` wird PCNT nicht initialisiert.

## Verhalten

- 12-Bit Absolutwinkel (0…4095), Poll alle 10 ms in einem FreeRTOS-Task auf Core 0
- Soft-Zero `hh12ZeroRaw` in FRAM Runtime (außerhalb der Runtime-CRC)
- Winkelpipeline: Soft-Zero → Invert (`ENCINV`/`INCINVROT`) → Mount → Cal → optional LIM180 → Clamp `amax`
- Elevation-Mapping: nur Wrap >270° → negativ (knapp unter Null → z. B. −0,3°);
  180…270° bleiben positiv (Überfahrt über 180°, damit Rückfahrt Richtung 0 korrekt ist)
- Default `SETMAXDG` = 90°, Endschalter-Default 0
- Wind-Sensor bleibt nutzbar

## RS485

| Befehl | Bedeutung |
|--------|-----------|
| `SETENCTYPE:5` | Aktivieren (Neustart) |
| `SETENCZERO` | Aktuelle Rohposition = 0° (Soft-Zero) |
| `SETPOSHERE:x` | Soft-Zero so, dass Ist = x° |
| `GETHH12STAT` | `raw;status;valid;errCount;zeroRaw` |
| `SETENCINV` / `SETINCINVROT` | Richtung invertieren |
| `SETINCMOUNT` / `GETINCMOUNT` | Montage 0/90/180/270° |
| `SETINCCAL` / `GETINCCAL` | Feinoffset Grad (−180…+180) |
| `SETINCLIM180` / `GETINCLIM180` | Soft-Limit 0…180 |
| `GETINCDG` | Diagnosewinkel (nach Pipeline, ohne amax-Clamp) |

Andere `SETINC*`/`GETINC*` (SWAPXY, Filter, Stoß, WLAN, …) → `NAK …:NOSUP`.
