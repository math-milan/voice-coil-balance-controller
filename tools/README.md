# Python-Tools

Werkzeuge zur Kommunikation mit der Firmware über USART3 (115200 Baud, 8N1).

| Skript | Zweck |
|---|---|
| `sensor_viewer.py` | Live-Anzeige der Telemetrie mit Plot und optionaler CSV-Aufzeichnung (GUI) |
| `controller_data_logger.py` | Telemetrie als CSV mitschreiben, Sprungantwort-Messungen erkennen und separat speichern |
| `step_response.py` | Einzelne Sprungantwort auslösen, speichern und plotten; gespeicherte Messungen anzeigen |

## Installation

```powershell
python -m pip install -r tools/requirements.txt
```

`pyserial` ist Pflicht, `matplotlib` wird nur für die Plots in `step_response.py` gebraucht.
Den COM-Port findest du im Geräte-Manager oder in der Port-Auswahl von `sensor_viewer.py`.

## Firmware-Variante wählen

Welche Applikation läuft, wird in `software/Core/Sources/main.c` festgelegt:

```c
#define APPLICATION APP_MOTOR_CONTROLLER   // Positionsregelung der Wippe
#define APPLICATION APP_STEP_RESPONSE      // Sprungantwort-Messungen
```

Die Sprungantwort-Kommandos funktionieren nur mit `APP_STEP_RESPONSE`. Die
Telemetrie (und damit Viewer und Logger) funktioniert mit beiden Varianten.

## Live-Anzeige

```powershell
python tools/sensor_viewer.py --port COM5
```

## Telemetrie mitschreiben

```powershell
python tools/controller_data_logger.py --port COM5 --duration 30 --output test.csv
```

Ohne `--output` heißt die Datei `controller_telemetry_<Datum>-<Zeit>.csv`, ohne
`--duration` läuft die Aufzeichnung bis Strg+C.

## Sprungantworten messen

Die Firmware erzeugt den Sprung im 10-kHz-Takt des Stromreglers, puffert bis zu
1500 Samples im RAM und sendet sie nach der Messung als Block. Während der
Messung ist die Brücke nur durch den Stromregler (bzw. bei `VOLT` durch das
feste Tastverhältnis) angesteuert, Positions- und Drehzahlregler sind aus.

### Versuche

| Typ | Sprung auf | Liefert | Standard |
|---|---|---|---|
| `VOLT` | Tastverhältnis (offener Kreis, von `pwm_arr` = 3600) | Strecke Spannung → Strom: R, L, Totzeit | 10 kHz, 150 ms |
| `CUR` | Stromsollwert in mA (Stromregler geschlossen) | Führungsverhalten des Stromreglers | 10 kHz, 150 ms |
| `MECH` | Stromsollwert in mA (nur Stromregler aktiv) | Strecke Strom → Winkel: Kt/J, Dämpfung, Federsteifigkeit | 500 Hz, 3 s |

Kommando-Aufbau:

```
STEP <VOLT|CUR|MECH> <base> <step> [decim] [pre] [samples] [settle_ms]
```

- `base`: Grundwert, wird vor dem Sprung angelegt
- `step`: Sprunghöhe, nach dem Sprung gilt `base + step`
- `decim`: Regeltakte pro gespeichertem Sample (1 = 10 kHz, 20 = 500 Hz); gemittelt wird über das Fenster
- `pre`: Samples vor dem Sprung (mindestens 1)
- `samples`: Samples insgesamt (höchstens 1500)
- `settle_ms`: Wartezeit auf `base` vor dem Aufzeichnungsbeginn

Grenzen: ±500 mA bzw. ±2000 Duty (`software/Core/Includes/application/step_response.h`).
Die Messung bricht ab, wenn der Supervisor auslöst (z. B. Überstrom, oder die
Wippe bewegt sich außerhalb von `SUPERVISOR_MIN/MAX_ANGLE_MDEG` zu schnell nach
außen) oder ein Sensor ungültig wird. Die Ruhelage unterhalb von MIN ist
erlaubt. Die bis dahin
aufgezeichneten Daten werden trotzdem gesendet, der Grund steht in `status`.

**Vorsicht:** Mit kleinen Sprüngen anfangen. Bei `MECH` ist das Vorzeichen
(positiver Strom = Bewegung nach oben?) noch nicht gesichert.

### Variante A: Einzelmessung mit `step_response.py`

```powershell
python tools/step_response.py --port COM5 VOLT 0 300
python tools/step_response.py --port COM5 CUR 0 200
python tools/step_response.py --port COM5 MECH 100 80 --settle-ms 1000
```

Optionen: `--decim`, `--pre`, `--samples`, `--settle-ms`, `--output`, `--no-plot`.
Die Datei heißt standardmäßig `step_<TYP>_<Datum>-<Zeit>.csv`. Danach erscheinen
eine kurze Zusammenfassung (Werte vor/nach dem Sprung, bei `VOLT` eine grobe
Schätzung von R) und ein Plot.

### Variante B: Messreihe mit `controller_data_logger.py`

Der Logger schreibt die Telemetrie mit und erkennt jeden Messblock automatisch.
Kommandos werden direkt im Terminal eingetippt und mit Enter gesendet:

```powershell
python tools/controller_data_logger.py --port COM5
```

```
STATUS
STEP MECH 100 80
STEP MECH 180 -80
STEP VOLT 0 300
```

Oder automatisch beim Start, mit Ende nach einem Messblock:

```powershell
python tools/controller_data_logger.py --port COM5 --command "STEP MECH 100 80" --steps 1
```

Jeder Messblock wird neben der Telemetrie-Datei gespeichert, z. B.
`controller_telemetry_20261206-120000_step01_MECH_OK.csv`.
Mit `--no-input` werden keine Tastatureingaben weitergeleitet.

### Gespeicherte Messung anzeigen

```powershell
python tools/step_response.py --plot-only controller_telemetry_20261206-120000_step01_MECH_OK.csv
```

## Weitere Kommandos

| Kommando | Wirkung |
|---|---|
| `HELP` | Liste der Kommandos |
| `STATUS` | Zustand, Supervisor-Ereignisse, Winkel, Strom, Vbus |
| `ABORT` | Laufende Messung abbrechen (Daten werden gesendet) |
| `RESET` | Supervisor-Auslösung quittieren (ERROR → IDLE), nur wenn alle Werte wieder im erlaubten Bereich sind |
| `STREAM ON` / `STREAM OFF` | Zyklische Telemetrie ein-/ausschalten |

Antworten beginnen mit `#OK` bzw. `#ERR`.

## Dateiformat einer Messung

Kopfzeilen `# key=value`, danach eine CSV-Tabelle:

```
# type=MECH
# status=OK
# command_unit=mA
# base=100
# step=80
# ts_us=2000
# pretrigger=100
# vbus_start_mV=23710
...
index,t_us,command,current_mA,duty,angle_mdeg
0,-200000,100,98,512,41230
...
```

| Spalte | Bedeutung |
|---|---|
| `t_us` | Zeit ab Sprung in µs (Beginn des Mittelungsfensters, negativ = vor dem Sprung) |
| `command` | im Fenster wirksamer Sollwert (mA bzw. Duty, siehe `command_unit`) |
| `current_mA` | gemessener Strom, ungefiltert, über das Fenster gemittelt |
| `duty` | Stellgröße des Stromreglers, Bezug `pwm_arr`; Spannung ≈ `duty / pwm_arr · vbus` |
| `angle_mdeg` | Wippenwinkel in m°, über das Fenster gemittelt |

Weitere Kopfwerte: `status` (`OK`, `ABORTED_USER`, `ABORTED_SUPERVISOR`,
`ABORTED_ANGLE`, `ABORTED_SENSOR`), `decimation`, `base_rate_hz`, `samples`,
`settle_ms`, `pwm_arr`, `duty_limit`, `current_kp_q16`, `current_ki_ts_q16`,
`current_feedback_filter`, `vbus_end_mV`, `angle_start_mdeg`, `angle_end_mdeg`,
`mosfet_temperature_mC`, `start_tick_ms`, beim Logger `corrupt_lines`, bei
`step_response.py` zusätzlich `command`.
