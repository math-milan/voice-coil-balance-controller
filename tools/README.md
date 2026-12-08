# Python-Tools

Werkzeuge zur Kommunikation mit der Firmware über USART3 (115200 Baud, 8N1).

| Skript | Zweck |
|---|---|
| `sensor_viewer.py` | Live-Anzeige der Telemetrie mit Plot und optionaler CSV-Aufzeichnung (GUI) |
| `controller_data_logger.py` | Telemetrie als CSV mitschreiben, Sprungantwort-Messungen erkennen und separat speichern |
| `step_response.py` | Sprungantwort mitschneiden (Versuch zur Compile-Zeit festgelegt), speichern und plotten; gespeicherte Messungen anzeigen |
| `mech_fit.py` | MECH-Messreihe auswerten: Beschleunigung je Strom, Kt/J, Haltestrom, Gegen-EMK |
| `controller_design.py` | Reglerauslegung aus VOLT-, CUR- und MECH-Messungen: R/L, Kt/J, PI-Werte (Q16) für Strom-, Drehzahl- und Lageregler, Phasenreserve, Kaskaden-Simulation |

## Installation

```powershell
python -m pip install -r tools/requirements.txt
```

`pyserial` ist Pflicht, `matplotlib` wird nur für die Plots gebraucht, `numpy` für `mech_fit.py`.
Den COM-Port findest du im Geräte-Manager oder in der Port-Auswahl von `sensor_viewer.py`.

## Firmware-Variante wählen

Welche Applikation läuft, wird in `software/Core/Sources/main.c` festgelegt:

```c
#define APPLICATION APP_VOICE_COIL_CONTROLLER   // Positionsregelung der Wippe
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

**Vorsicht:** Mit kleinen Sprüngen anfangen. Bei `MECH` hebt positiver Strom
die Wippe (gemessen: +100 mA → 40,8° auf 43,8° in 140 ms).

### Variante A: Versuch zur Compile-Zeit, Mitschnitt mit `step_response.py`

Der Versuch steht in `software/Core/Includes/config/step_response_config.h`
und wird mit der Firmware gebaut. Es muss kein Kommando gesendet werden
(der Empfangsweg PC → STM32 wird dafür nicht gebraucht):

```c
#define STEP_AUTO_TYPE            STEP_TYPE_VOLTAGE   // _VOLTAGE, _CURRENT, _MECHANICAL
#define STEP_AUTO_BASE            0                   // Duty bzw. mA
#define STEP_AUTO_STEP            500                 // nach dem Sprung gilt base + step
#define STEP_AUTO_STEP_LIST       { 70, 85, 100, 115 } // optional: Messreihe, ersetzt STEP_AUTO_STEP
#define STEP_AUTO_LIST_LOOP       0                   // 1 = Liste endlos wiederholen
#define STEP_AUTO_DECIMATION      1U                  // 1 = 10 kHz, 20 = 500 Hz
#define STEP_AUTO_PRETRIGGER      100U
#define STEP_AUTO_SAMPLES         1500U
#define STEP_AUTO_SETTLE_MS       100U
#define STEP_AUTO_START_DELAY_MS  3000U               // nach READY bis zur ersten Messung
#define STEP_AUTO_REPEAT_MS       10000U              // Pause nach der Ausgabe, 0 = nur einmal je Reset
```

Mit `STEP_AUTO_STEP_LIST` nimmt jede Messung die nächste Sprunghöhe aus der
Liste; nach dem letzten Eintrag meldet die Firmware `#AUTO done` und hört auf
(neue Reihe per Reset). Zwischen den Messungen liegt `STEP_AUTO_REPEAT_MS`
(bei 0: 3 s). Ohne Liste die Zeile auskommentieren.

Jeder Wert lässt sich auch per Compiler-Option setzen, z. B.
`-DSTEP_AUTO_TYPE=STEP_TYPE_CURRENT -DSTEP_AUTO_STEP=200`.

**Vorsicht:** Die Brücke wird nach dem Anlauf ohne weiteres Zutun angesteuert,
bei `STEP_AUTO_REPEAT_MS > 0` periodisch.

Mitschneiden:

```powershell
python tools/step_response.py --port COM9
python tools/step_response.py --port COM9 --count 3 --no-plot
```

Das Skript sendet nichts und speichert den nächsten vollständigen Messblock.
Ohne Wiederholung das Skript zuerst starten und dann den STM32 resetten.
Optionen: `--count`, `--output`, `--timeout`, `--no-plot`.
Die Datei heißt standardmäßig `step_<TYP>_b<base>_s<step>_<Datum>-<Zeit>.csv`. Danach erscheinen
eine kurze Zusammenfassung (Werte vor/nach dem Sprung, bei `VOLT` eine grobe
Schätzung von R) und ein Plot.

### MECH-Messreihe auswerten mit `mech_fit.py`

Für die Mechanik eine Reihe von Stromsprüngen aus der Ruhelage fahren
(Voreinstellung in `step_response_config.h`: `MECH`, `base` 0, Liste
70/85/100/115 mA, 5 kHz, 300 ms) und alle Blöcke mitschneiden:

```powershell
python tools/step_response.py --port COM9 --count 4 --no-plot
python tools/mech_fit.py step_MECH_*.csv
```

Bei konstantem Strom beschleunigt die Wippe nahezu gleichmäßig. Pro Datei wird
im Fenster ab `--t-start` (Standard 10 ms, Stromanstieg überspringen) eine
Parabel an den Winkel angepasst. Über alle Ströme liefert die Gerade
`a = (Kt/J)·I − τ_last/J`:

- Steigung → `Kt/J`
- Nullstelle → rechnerischer Haltestrom (ohne Haftreibung)
- aus Spannung und Winkelgeschwindigkeit: Gegen-EMK `Ke` und `R`; mit der
  Annahme `Kt = Ke` (SI, auf den Wippenwinkel bezogen) zusätzlich `J` und `τ_last`

Messungen ohne Bewegung (< 0,3°) werden als „nicht abgehoben“ gelistet und
nicht in die Gerade einbezogen. Für die Gerade braucht es mindestens zwei
Ströme mit Bewegung. Optionen: `--t-start`, `--t-end`, `--max-angle`, `--no-plot`.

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
`mosfet_temperature_mC`, `start_tick_ms`, beim Logger `corrupt_lines`.

## comm_config.py – Laufzeitparameter setzen

Liest und setzt Parameter über `COMM_MSG_CONFIG_REQUEST` (Protokoll in
`software/Core/Includes/controllers/comm_config_service.h`). Der Kanal hängt
vom Firmware-Build ab (`COMM_INTERFACE` in `software/Core/Includes/config/comm_config.h`):

```
python comm_config.py --port COM5 get
python comm_config.py --port COM5 gains current 52428 1310
python comm_config.py --port COM5 limit max_abs_current_mA 4000
python comm_config.py --port COM5 save
python comm_config.py --can pcan:PCAN_USBBUS1 get     # CAN-Build, benötigt python-can
```

## SYSID und Reglerauslegung (1 kHz)

Die SYSID läuft im Motion-Takt (1 kHz). Sie zeichnet 8 Byte je Sample auf
(`r_mA`, `i_cmd_mA`, `i_meas_mA`, `angle_raw_mdeg`); in den 12-KB-Puffer passen 3 Perioden zu 0,5 s.

```powershell
python tools/gen_multisine.py -o software/Core/Includes/application/sysid_multisine_table.h
python tools/sysid_fit.py --port COM5 --count 3
python tools/sysid_fit.py sysid_*.csv --resonances 2
python tools/observer_design.py --fs 1000 --b 12275 --a1 19.67 --a0 -7.1 --t-ms 2.7 --vector software/tests/observer_vector.h
```

- `gen_multisine.py`: Defaults `--fs 1000 --n 500 --fmin 2 --fmax 100`. Die Firmware prüft `SYSID_MULTISINE_FS_HZ == MOTION_FS_HZ`.
- `sysid_fit.py`: Modell mit 0–2 Resonanzen (`--resonances`, braucht scipy), `--f-max` Default 100 Hz.
  Gibt Frequenz und Dämpfung jeder Resonanz aus, dazu, ob sie kollokiert ist, und eine fertige `observer_design.py`-Kommandozeile.
- `observer_design.py`: Beobachter und Kp_i/Kd. Der Header-Block wird nach
  `software/Core/Includes/config/controller_gains_config.h` übernommen. `--vector` erzeugt den Testvektor für
  `software/tests/motion_controller_test.c`.
- `comm_config.py ... motion stiffness|damping <Wert>` setzt Kp_i [mA/mdeg] bzw. Kd [mA/mdps] zur Laufzeit.
