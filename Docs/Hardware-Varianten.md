# Hardware-Varianten: BTN8982 und DRV8701E

Stand: Firmware **1.11.0**

## Erkennung

Beim Boot, **vor** `motor.begin()`, misst `HalBoard::detectHwVariant()` den Mittelwert an GPIO16 (IS2), während GPIO21 (Enable/nSLEEP) noch über den Hardware-Pulldown LOW ist:

| IS2-Mittel | Variante | `GETHWVAR` |
|------------|----------|------------|
| ≤ 2000 mV | BTN8982 | `1` |
| > 2000 mV | DRV8701E | `2` |

Beim ersten Erkennen oder Platinenwechsel werden Strom-Defaults gesetzt und in FRAM gespeichert (`flags` bit6/7).

## Pin-Zuordnung DRV8701E

| ESP | Signal | Funktion |
|-----|--------|----------|
| GPIO6 | PH | Richtung (statisch HIGH/LOW) |
| GPIO7 | EN | PWM |
| GPIO21 | nSLEEP | Brücke wecken (wie BTN-Enable) |
| GPIO15 | SO | Strom analog → ADC IS1 |
| GPIO16 | SNSOUT | Strombegrenzung aktiv (LOW), Pull-up |
| GPIO3 | nFAULT | Treiberfehler (LOW), Pull-up |

Shunt **0,01 Ω**, Gain 20: \(I_{mA} = (U_{mV} - U_{off}) \cdot 5\).

## Einheiten

| Befehl | BTN8982 | DRV8701E |
|--------|---------|----------|
| `GETIS` | mV | mA |
| `GETIWARN` / `SETIWARN` | mV (Default 250) | mA (Default 4000) |
| `GETIMAX` / `SETIMAX` | mV (Default 350) | mA (Default 6000) |
| `GETDRVSTAT` | NAK `NOTDRV` | `nFAULT;SNSOUT` (`1` = aktiv) |

## Safety

| Code | Name | Bedeutung |
|------|------|-----------|
| Warn 7 | `SW_DRV_ILIMIT` | SNSOUT LOW während Ansteuerung |
| Fehler 19 | `SE_DRV_FAULT` | nFAULT LOW (entprellt ~20 ms) |

Stop/Bremse im PH/EN-Modus: immer **EN = LOW** (nie beide Pins HIGH).
