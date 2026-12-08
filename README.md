# voice-coil-balance-controller
Ein neuer Controller für die Tauchspulen-basierte Wiegeeinrichtung aus dem Laborversuch Elektrische Kleinantriebe.

## Platine

![Platine - Vorderseite](images/board_rev1_front.png)

![Platine - Rückseite](images/board_rev1_back.png)

## Simulation

- [Simulationsergebnisse](simulation/README.md)
- [Projekt-Dokumentation](docs/Dokumentation.tex)

## Firmware bauen

Die Nix-Umgebung stellt CMake, Ninja und den `arm-none-eabi`-Compiler bereit.
Unter Linux oder macOS (unter Windows z. B. in WSL) kann sie mit Flakes gestartet
werden:

```sh
nix develop
cd software
cmake --preset NixDebug
cmake --build --preset NixDebug
```

Alternativ stellt `nix shell .#build-tools` dieselben Build-Werkzeuge bereit;
auch dabei werden die folgenden CMake-Befehle aus `software/` ausgeführt.

## Serielle Sensordaten

Die Firmware gibt die Sensordaten ueber USART3 als CSV mit 115200 Baud, 8N1
und 100 Datensaetzen pro Sekunde aus. USART3 TX liegt auf PB10; PB11 ist als RX
konfiguriert, wird fuer die Telemetrie aber nicht benoetigt. Zum PC wird ein
3,3-V-USB-Serielladapter angeschlossen: PB10 an RX des Adapters und GND an GND.
Die erste Zeile enthaelt die CSV-Spaltennamen; danach folgen die Werte samt
gueltigkeits-Flags und Overvoltage-IRQ-Status.

Ein einfacher Live-Viewer ist unter `tools/sensor_viewer.py` enthalten. Unter
Windows z. B.:

```powershell
python -m pip install -r tools/requirements.txt
python tools/sensor_viewer.py
```

Im Fenster den COM-Port des USB-Serielladapters auswählen und auf **Verbinden**
klicken. Alternativ kann der Port direkt angegeben werden:
`python tools/sensor_viewer.py --port COM5`.
Im Bereich **Live-Plot** kann eine Messgröße ausgewählt werden; das Diagramm
zeigt ihren Verlauf der letzten zehn Sekunden mit automatisch angepasster Skala.
Der Viewer kann die Live-Telemetrie über **Aufzeichnung starten** als CSV
speichern. Zusätzlich steht ein nicht interaktiver Datensammler zur Verfügung:

```powershell
python tools/controller_data_logger.py --port COM5 --duration 30 --output test.csv
```

Ohne `--duration` läuft die Aufzeichnung bis Strg+C. Die CSV enthält neben den
STM32-Werten einen Empfangszeitstempel des PCs sowie Soll-/Istwerte und
Ausgänge der Positions- und Stromregelung (`u_p_mA`, `u_d_mA`, `obs_load_mA`,
`obs_velocity_mdps`, `motion_wcet_us`).

## Regelung

Die Positionsregelung läuft mit 1 kHz im Motion-Interrupt, die Anzeige,
Supervisor und Telemetrie mit 100 Hz im Vordergrund (siehe
[docs/sensor-filter-chain.md](docs/sensor-filter-chain.md)). Regelgesetz:

```
i = i_halte(θ^) − d^ + Kp_i·(r − θ^p) − Kd·(ω^p − v_ff) + Kff·v_ff
```

Beobachter (θ, ω, Laststrom d) und Gains kommen aus `tools/observer_design.py`
und stehen in `software/Core/Includes/config/controller_gains_config.h`.
Kp_i und Kd lassen sich zur Laufzeit setzen
(`python tools/comm_config.py --port COM5 motion stiffness 0.32`).

Hinweis zur EEPROM-Formatversion 2: Ein Datensatz der Version 1 (alte
Kaskaden-Gains Kp/Kv) wird abgelehnt. Die Defaults gelten dann, aber die
Motorfreigabe bleibt gesperrt, bis der Datensatz neu gespeichert (`save`) oder
akzeptiert (`accept`) wird.
