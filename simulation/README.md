# Simulationsergebnisse

Diese Übersicht fasst die Simulationsergebnisse der Leistungsstufe,
der Messschaltungen und des DC-Link-Kondensators zusammen. Die
ausführliche Projektbeschreibung steht in
[Dokumentation.tex](../docs/Dokumentation.tex), die erzeugten
Abbildungen liegen in [images/](../images/).

## MOSFET-Ansteuerung

Die H-Brücke wird mit einer PWM-Frequenz von 10 kHz betrieben. Für
die Gate-Ansteuerung sind Widerstände von 10 Ohm vorgesehen. Die
simulierten Anstiegszeiten beider MOSFET-Gates liegen bei ungefähr
200 ns.

![Anstiegszeit G1](../images/rise_time_1.png)

![Anstiegszeit G2](../images/rise_time_2.png)

Die Totzeit von 300 ns stellt einen geeigneten Kompromiss zwischen
Schaltsicherheit und Verlustleistung dar. Die Simulation zeigt,
dass eine längere Totzeit die Verlustenergie erhöht, während eine
zu kurze Totzeit das Risiko eines gleichzeitigen Leitens beider
MOSFET-Zweige erhöht.

| Totzeit [ns] | Verlustenergie [J] |
|---:|---:|
| 200 | 0,0480 |
| 300 | 0,0490 |
| 400 | 0,0500 |
| 500 | 0,0520 |
| 800 | 0,0578 |
| 1000 | 0,0599 |

![Verlustenergie in Abhängigkeit von der Totzeit](../images/Loss_Energy_vs_Deadtime.png)

## Verlustleistung und thermische Auslegung

Bei einem Betriebsstrom von 11,5 A ergibt die Simulation eine
mittlere Gesamtverlustleistung von ungefähr 0,82 W. Dieser Wert
enthält die Verlustleistungen aller vier MOSFETs sowie des
1-mOhm-Shunts.

Die Einzelergebnisse der Auswertung betragen:

| Verlustquelle | Mittlere Leistung |
|---|---:|
| P1 | 0,1368 W |
| P2 | 0,2702 W |
| P3 | 0,2635 W |
| P4 | 0,1464 W |
| P5, Shunt | 0,0102 W |
| Gesamt | 0,8271 W |

![Durchschnittliche Verlustleistungen](../images/avg_power_losses.png)

Für die Kühlung wird ein Wakefield-Thermal-567-45AB-Kühlkörper
aus Aluminium berücksichtigt. Die angenommene thermische
Kühlkörperumgebung beträgt 20 K/W, die thermische Kapazität des
16 g schweren Kühlkörpers 14,4 J/K. Daraus ergibt sich eine
thermische Zeitkonstante von 288 s.

Die thermische Transientensimulation endet nach 2000 s mit den
folgenden stationären Endwerten:

| Thermischer Punkt | Endtemperatur |
|---|---:|
| Umgebung | 25,0 °C |
| Case | 47,1 °C |
| Kühlkörper | 42,0 °C |
| MOSFET-Junction | 48,2 °C |
| Thermal Interface | 42,8 °C |

![Temperaturverläufe](../images/thermal_temperature_overview.png)

![Temperaturanstieg](../images/thermal_temperature_rise.png)

![MOSFET-Junction-Temperatur](../images/junction_temperature.png)

Die maximale Junction-Temperatur bleibt mit 48,2 °C deutlich unter
der zulässigen Betriebsgrenze. Die Simulation bestätigt damit für
die betrachteten 11,5 A Volllastbedingungen eine ausreichende
thermische Reserve.

## DC-Link-Kondensator

Als DC-Link wird ein Rubycon-ZLJ-Elko mit 220 uF, 50 V und
71 mOhm Impedanz verwendet. Die Simulationsdauer beträgt 10 ms bei
einem Betriebsstrom von 11,5 A.

Der simulierte Kondensatorstrom hat einen RMS-Wert von 1,09 A
über 10 ms. Die simulierte Kondensatorspannung liegt im betrachteten
Verlauf zwischen 23,67 V und 24,10 V.

![Simulierter DC-Link-Strom](../images/dc_link_current.png)

![Simulierte DC-Link-Spannung](../images/dc_link_voltage.png)

Für eine vereinfachte thermische Abschätzung wird ein ESR von
71 mOhm und ein tatsächlicher Ripple-Strom von 1,0 A angenommen.
Mit der Gehäuseoberfläche von etwa 5,5 cm² ergibt sich eine
Kern-Temperaturerhöhung von etwa 8,66 K. Für den zulässigen
Ripple-Strom von 1,7 A ergibt sich eine Referenz-
Temperaturerhöhung von etwa 25,01 K.

Das thermische Lebensdauermodell liefert unter diesen Annahmen
theoretisch etwa 427.000 h. Da der Kondensator in einem
Hochschullabor eingesetzt und nicht im Dauerbetrieb betrieben
wird, ist die kalendarische Alterung für die tatsächliche
Lebensdauer vermutlich entscheidender als die thermische
Belastung. Die Auslegung wird daher als ausreichend bewertet.

## Shunt-Strommessung

Der Shunt hat einen Widerstand von 1 mOhm. Der INA181A2 verstärkt
die Spannung mit dem Faktor 50 und verschiebt den Ausgang mit
1,65 V in die Mitte des 0–3,3-V-Messbereichs. Damit wird ein
Messbereich von ungefähr -30 A bis +30 A abgedeckt.

In einer 100-Läufe-Monte-Carlo-Simulation ergeben sich:

- maximale positive Abweichung: +3,997 mV
- maximale negative Abweichung: -1,957 mV
- mittlere Abweichung über alle ausgewerteten Punkte:
  +0,828 mV
- 5-%-Perzentil: -1,165 mV
- 95-%-Perzentil: +2,920 mV

![Monte-Carlo-Strommessung](../images/Monte_Carlo_Shunt.png)

## Analoge Eingangsstufe

Die Eingangsstufe bildet 0–5 V nominal auf
0,15–3,15 V gemäß
`U_out = 0,6 * U_in + 0,15 V` ab.

Aus der 100-Läufe-Monte-Carlo-Simulation folgen:

- maximale positive Abweichung: +6,847 mV
- maximale negative Abweichung: -5,266 mV
- mittlere Abweichung über alle ausgewerteten Punkte:
  +1,642 mV
- 5-%-Perzentil: -1,157 mV
- 95-%-Perzentil: +4,494 mV

![Monte-Carlo-Analogeingang](../images/Monte_Carlo_Analog_Input.png)

## Auswertungsskripte und Rohdaten

Die LTspice-Auswertungsskripte liegen in
[ltspice/Simulation_Plots/](ltspice/Simulation_Plots/). Die zugehörigen
Exportdateien befinden sich in
[ltspice/Simulation_Plots/sim_data/](ltspice/Simulation_Plots/sim_data/).
