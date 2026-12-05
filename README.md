# voice-coil-balance-controller
Ein neuer Controller für die Tauchspulen-basierte Wiegeeinrichtung aus dem Laborversuch Elektrische Kleinantriebe.

## Platine

![Platine - Vorderseite](images/board_rev1_front.png)

![Platine - Rückseite](images/board_rev1_back.png)

## Simulation

- [Simulationsergebnisse](simulation/README.md)
- [Projekt-Dokumentation](docs/Dokumentation.tex)
- [Architektur fuer Laufzeitparameter und EEPROM](docs/runtime-parameter-architecture.md)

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
und 10 Datensaetzen pro Sekunde aus. USART3 TX liegt auf PB10; PB11 ist als RX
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
