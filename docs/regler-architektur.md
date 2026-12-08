# Regler-Architektur der Wippe (Stand 1-kHz-Umstellung)

Diese Zusammenfassung ist zum Einlesen in die Auslegung gedacht. Sie erklärt, was die Regelung tut,
warum sie so gebaut ist und an welchen Stellen man sie einstellt. Details zu Takten und Filtern stehen in
[sensor-filter-chain.md](sensor-filter-chain.md), die Herleitung der Änderungen in
[arbeitspaket-bandbreite-5x-code.md](arbeitspaket-bandbreite-5x-code.md).

---

## 1. Überblick: drei Ebenen

```
           Sollwinkel r (Nullpunkt, EEPROM)
                 │
                 ▼
 ┌──────────────────────────────────────────┐   1 kHz, Motion-Interrupt (Prio 3)
 │ Positionsregler mit Zustandsbeobachter   │   motion_controller.c
 │  Rampe ─► Beobachter ─► Prädiktion ─►    │
 │  Regelgesetz ─► Strombegrenzung          │
 └──────────────────┬───────────────────────┘
                    │ Stromsollwert i [mA]
                    ▼
 ┌──────────────────────────────────────────┐   10 kHz, TIM4-Interrupt (Prio 2)
 │ Stromregler (PI) ─► PWM H-Brücke         │   current_controller.c
 └──────────────────┬───────────────────────┘
                    ▼
            Tauchspule ─► Kraft ─► Wippe ─► Winkelgeber ─► ADC 10 kHz
                                                              │
        ┌─────────────────────────────────────────────────────┘
        ├─► Regelpfad: 10 Samples mitteln = Rohwinkel θ (1 kHz) ──► Positionsregler
        └─► Monitorpfad: 100 Samples, IIR, Geschwindigkeit (100 Hz) ──► Supervisor, Anzeige, Telemetrie
```

| Ebene | Takt | Kontext | Aufgabe |
|---|---|---|---|
| Stromregler | 10 kHz | TIM4-ISR | Spulenstrom folgt dem Sollwert; macht aus der Spule eine „Stromquelle“ |
| Positionsregler | 1 kHz | Motion-Interrupt | Strom so wählen, dass der Winkel dem Sollwert folgt |
| Supervisor | 100 Hz | Vordergrund | Grenzen (Strom, Spannung, Temperatur, Winkel, Geschwindigkeit, Stall), schaltet ab |

Die Kaskade funktioniert, weil der Stromregler sehr viel schneller ist als der Positionsregler.
Für die Positionsregelung ist „Strom = Sollstrom“ nach etwa 0,2 ms erfüllt. Kraft und Moment sind proportional
zum Strom, deshalb ist der Stellgröße der Positionsregelung **der Strom in mA**.

---

## 2. Die Strecke: Strom → Winkel

Aus der SYSID (Multisinus im geschlossenen Kreis, `tools/sysid_fit.py`):

```
          θ(s)            b
P(s) = ─────── = ───────────────── · e^(−sT)
          i(s)     s² + a1·s + a0
```

| Parameter | Wert | Bedeutung |
|---|---|---|
| `b`  | 12275 mdeg/s² je mA (= deg/s²/A) | Kt/J: Winkelbeschleunigung je Strom |
| `a1` | 19,67 1/s | d/J: viskose Dämpfung (Spule, Lager, Luft) |
| `a0` | −7,1 1/s² | k/J: Steifigkeit am Arbeitspunkt; negativ = leicht instabil (Kippmoment) |
| `T`  | 2,7 ms | Totzeit: 1,4 ms Mechanik/Sensor + 0,2 ms Stromregler + ~1 ms Blockmittel/Halteglied |

Physikalisch: Die Wippe ist im Wesentlichen eine **Masse mit Dämpfung** (Doppelintegrator mit Reibung).
Ohne Regelung kippt sie langsam weg (a0 < 0). Die Schwerkraft wirkt als konstantes Lastmoment.
Dieses Moment hängt vom Winkel und von der Zuladung ab (0–600 g).

Nicht im Modell: Resonanzen bei etwa 8,5 und 9,5 Hz (Aufgabe 2). Das ist die wichtigste offene
Modelllücke (siehe Abschnitt 9).

---

## 3. Der Regeltakt Schritt für Schritt

Jede Millisekunde läuft `MOTION_CONTROLLER_UPDATE` (Interrupt, ~30 int64-Multiplikationen):

1. **Messung:** Rohwinkel θ = Mittel der letzten 10 ADC-Samples, ohne Filter.
2. **Sollwert-Rampe:** Der Sollwert r läuft mit 2000 mdps (2 °/s) zum Ziel; daraus folgt die Rampengeschwindigkeit v_ff.
3. **Beobachter:** Er schätzt Winkel θ^, Geschwindigkeit ω^ und Laststrom d^.
4. **Prädiktion:** θ^ und ω^ werden 2 ms vorausgerechnet (θ^p, ω^p), um die Totzeit auszugleichen.
5. **Regelgesetz** (Abschnitt 4), danach Strombegrenzung auf [−900, +900] mA.
6. **Rückführung:** Der tatsächlich ausgegebene (begrenzte) Strom geht in den Eingangspuffer des Beobachters.

### 3.1 Beobachter (warum und wie)

Ein PD-Regler braucht die Geschwindigkeit. Die Differenz des verrauschten Winkels wäre zu laut, ein
Filter (früher LS-Geschwindigkeit + PT1, ~30 ms Verzug) zu langsam. Der Beobachter rechnet das Modell
mit und korrigiert es mit dem Messfehler. So erhält man Geschwindigkeit und Last **ohne Filterverzug**.

Zustand: `x = [θ, ω, d]`. d ist der **Laststrom**: der Strom, der die Schwerkraft und alle anderen
langsamen Störungen ausgleichen würde. Er wird als konstant modelliert (Integrator ohne Eingang).

Diskretes Modell (ZOH, Ts = 1 ms), Eingang u = Strom **ohne** Haltestrom:

```
θ[k+1] = θ + A12·ω + A13·d + B1·u        A12 = 0,00099 s,   A13 = B1 = 0,0061 mdeg/mA
ω[k+1] =     A22·ω + A23·d + B2·u        A22 = 0,9805 (= e^(−a1·Ts)),  A23 = B2 = 12,16 mdps/mA
d[k+1] =                 d
```

Dass `A13 = B1` und `A23 = B2` gilt, ist kein Zufall: d wirkt genau wie ein zusätzlicher Strom.

Korrektur (Stromschätzer-Form) mit der Messung y = θ:

```
x^⁻ = A·x^ + B·u[k−1−D]          Vorhersage mit dem Strom, der jetzt erst wirkt (Totzeit D = 3)
e   = y − θ^⁻                     Innovation
x^  = x^⁻ + L·e                   L1 = 0,322,  L2 = 63,6 1/s,  L3 = 0,067 mA/mdeg
```

Die Rückführung L legt die Fehlerdynamik des Beobachters fest:

- **Winkel/Geschwindigkeit: 45 Hz, ζ 0,7.** Das ist deutlich schneller als die Regelung (10 Hz), aber langsam genug, damit
  das Winkelrauschen (~7 mdeg) nicht voll durchschlägt.
- **Laststrom: 2 Hz.** d^ folgt einer Laständerung in etwa 0,1–0,2 s. Das ist der „I-Anteil“ der Regelung.

`a0` und die Resonanzen fehlen im Beobachtermodell absichtlich. Das winkelabhängige Moment schätzt d^ mit
oder es wird von der Haltestrom-Kennlinie abgedeckt.

### 3.2 Totzeit und Prädiktion

Ein Strom, der jetzt ausgegeben wird, wirkt erst nach ~3 ms auf den gemessenen Winkel. Deshalb:

- Der Beobachter wird mit dem Strom von **vor D+1 = 4 Takten** angetrieben (Puffer `obs_input_mA[]`).
  So passen Modell und Messung zeitlich zusammen.
- Für das Regelgesetz werden θ^ und ω^ um **P = 2 Takte** mit den schon ausgegebenen, noch nicht
  wirksamen Strömen vorausgerechnet (Smith-Prädiktor-Idee). Der Regler reagiert damit auf den Zustand,
  den sein aktueller Strom tatsächlich vorfindet.

P = 2 statt 3 ist ein Kompromiss aus der Auslegung. Volle Prädiktion ist empfindlicher gegen Modellfehler
in b und T. Den Rest der Totzeit trägt die Phasenreserve.

---

## 4. Das Regelgesetz, Term für Term

```
i = i_halte(θ^)  −  d^  +  Kp_i·(r − θ^p)  −  Kd·(ω^p − v_ff)  +  Kff·v_ff
    └── Vorsteuerung ─┘   └── Steifigkeit ┘   └── Dämpfung ───┘   └ Rampe ┘
```

| Term | Wert | Wirkung |
|---|---|---|
| `i_halte(θ^)` | Tabelle 25–70 mA | Haltestrom über dem Winkel (relativ zum Nullpunkt, `HOLD_CURRENT_TABLE_*`). Grobe Schwerkraftkompensation, damit d^ nur den Rest ausgleichen muss |
| `−d^` | geschätzt | Störgrößenaufschaltung. Gleicht Zuladung, Reibung und Kennlinienfehler aus. Wirkt wie ein I-Anteil: stationär ist der Winkelfehler 0 |
| `Kp_i·(r − θ^p)` | Kp_i = 0,3216 mA/mdeg | „Feder“: 1° Fehler ergibt 322 mA |
| `−Kd·(ω^p − v_ff)` | Kd = 0,01068 mA/mdps | „Dämpfer“: 1 °/s Abweichung von der Rampengeschwindigkeit ergibt 10,7 mA |
| `Kff·v_ff` | Kff = a1/b = 0,0016 mA/mdps | gleicht die viskose Dämpfung der Strecke entlang der Rampe aus |

Warum v_ff im Kd-Term steht: Während einer Rampe soll der Dämpfer nicht gegen die gewollte Bewegung
bremsen. Er dämpft nur die Abweichung davon.

### 4.1 Woher Kp_i und Kd kommen (Polvorgabe)

Ohne Totzeit und mit idealem Beobachter ergibt Modell plus Regelgesetz:

```
θ'' = b·(Kp_i·(r − θ) − Kd·ω) − a1·ω
→  s² + (a1 + b·Kd)·s + b·Kp_i  =  s² + 2ζω_n·s + ω_n²
→  Kp_i = ω_n² / b          Kd = (2ζω_n − a1) / b
```

Mit ω_n = 2π·10 Hz und ζ = 1,2:

- Kp_i = 3948 / 12275 = 0,3216 mA/mdeg
- Kd = (150,8 − 19,7) / 12275 = 0,01068 mA/mdps

**Merke:** Die Regelung ist ein **gedämpfter Feder-Masse-Schwinger mit 10 Hz Eigenfrequenz**.
Dazu kommen eine Kraftkompensation (i_halte, d^) und die Rampe.

- Mehr Kp_i macht die Regelung steifer und schneller, kostet aber Phasenreserve (die Totzeit wirkt stärker).
- Mehr Kd bringt mehr Dämpfung, aber auch mehr Stromrauschen (ω^ ist das lauteste Signal).
- Weil das Gesetz `ω_n² ∝ b·Kp_i` enthält, ändert eine falsche Schätzung von b (z. B. andere Masse) direkt
  die Eigenfrequenz. Deshalb prüft die Auslegung b ±30 %.

### 4.2 Begrenzung und Anti-Windup

Der Strom wird auf [`MOTION_CURRENT_MIN_MA`, `MOTION_CURRENT_MAX_MA`] = [−900, +900] mA begrenzt.
Der Beobachter bekommt den **begrenzten** Strom. Dadurch bleibt d^ richtig, auch wenn der Regler
in der Grenze hängt. Es gibt keinen Integrator, der „aufläuft“, also braucht es kein separates Anti-Windup.
Option: MIN = +5 mA für einseitigen Strom (Lose am Nulldurchgang, Aufgabe 1b).

---

## 5. Sollwert-Rampe

- Der Zielwert kommt vom Nullpunkt (EEPROM, `zero_point_setup`) oder von SYSID/MECH_OP.
- Die Rampe läuft in Q16 mdeg mit 2000 mdps; bei 1 kHz sind das 2 mdeg je Takt.
- Sie startet immer an θ^, damit es keinen Sollwertsprung gibt.
- Bleibt die Wippe mehr als 300 mdeg zurück (Haftreibung), wartet die Rampe.
- `v_ff` ist der tatsächliche Rampenschritt mal 1000 Hz, also 2000 mdps beim Laufen und 0 am Ziel.

---

## 6. Startmodus (LIFTOFF)

Die Wippe liegt am unteren Anschlag und haftet. Der Positionsregler würde dort nur d^ aufladen und
nach dem Losreißen überschießen. Deshalb läuft der Start in drei Schritten:

1. Den Strom gesteuert rampen, mit 20 mA/s ab 0 mA, höchstens bis 150 mA (sonst Fehler).
2. Abheben erkennen: Rohwinkel > Ruhewinkel + 150 mdeg oder Geschwindigkeit > 1 °/s.
3. Übergabe (`MOTION_CONTROLLER_START_FROM_CURRENT`): Der Beobachter steht in Ruhe am Istwinkel, d^ ist so
   vorbelegt, dass der Regler genau den aktuellen Strom weiter ausgibt. Der Strom springt also nicht, die
   Rampe läuft ab hier zum Sollwinkel.

---

## 7. Auslegungsergebnis (tools/observer_design.py)

Die Auslegung sucht im Raster über ω_n, ζ und die Beobachterpole. Ein Kandidat muss diese Kriterien erfüllen:

| Kriterium | Grenze | Ergebnis |
|---|---|---|
| Empfindlichkeit Ms (nominal) | ≤ 1,6 | 1,58 |
| Phasenreserve | ≥ 45° | 55° bei fc = 13,3 Hz |
| Ms robust (b ±30 %, T ±30 %, 600 g) | ≤ 2,2 | 2,19 |
| Stromrauschen bei 7 mdeg Winkelrauschen | ≤ 10 mA rms | 9,4 mA rms |
| Überschwingen Sprung | ≤ 15 % | 0 % (0,2°-Sprung, t90 = 79 ms) |
| Festkomma Q24 | Polfehler klein | 0,001 %, größtes Produkt 2^60,9 |

Weitere Kennzahlen:
- Positionsbandbreite (geschlossener Kreis): **5,06 Hz**, Ziel war 5× gegenüber vorher.
- Lastsprung 100 mA ergibt max. 343 mdeg Auslenkung, die d^ danach ausregelt.
- 600 g fallend: −9,3°, dabei in der Strombegrenzung (900 mA).

Wichtig zum Verständnis: **Ms** (größter Betrag von 1/(1+L)) ist das eigentliche Robustheitsmaß.
Ms 1,6 bedeutet, dass die Ortskurve mindestens 0,63 vom kritischen Punkt −1 entfernt bleibt. Das entspricht
ungefähr ≥ 36° Phasen- und ≥ 8 dB Amplitudenreserve gleichzeitig.

---

## 8. Festkomma und Nebenläufigkeit (kurz)

- **Zustände:** int64 in Q16 (mdeg, mdps, mA).
- **Koeffizienten:** Q24 (`MOTION_OBS_Q`, optional Q30).
- **Gains:** Kp_i und Kd in Q16. Der Überlaufnachweis steht im Kopf von `motion_controller.c`.
- **Laufzeit-Gains:** Kp_i und Kd sind über EEPROM/CAN einstellbar (`comm_config.py … motion stiffness|damping`),
  auf das 5-Fache des Auslegungswerts begrenzt.
- **Nebenläufigkeit:** Die Regelung läuft im Interrupt. Die Telemetrie liest einen Schnappschuss
  (`MOTION_CONTROLLER_GET_DIAG`). Fehler setzt der Vordergrund zuerst als Zustand `ERROR` und schaltet
  dann ab, damit der Interrupt den Strom nicht wieder freigibt.
- **Takt-Überwachung:** Steht der Motion-Takt länger als 2 ms, löst der Supervisor `MOTION_STALLED` aus.

---

## 9. Offene Punkte und Grenzen

1. **Gains sind nicht auf Hardware erprobt.** Sie stammen aus dem Modell der SYSID bei 100 Hz.
2. **Resonanzen 8,5/9,5 Hz** fehlen im Modell. Sie liegen nahe am Durchtritt (13,3 Hz). Nächster Schritt:
   SYSID bei 1 kHz, dann `sysid_fit.py --resonances 2`. Je nach Ergebnis (kollokiert oder nicht) gibt es
   zwei Wege: einen Notch vor der Strombegrenzung oder einen Beobachter 5. Ordnung (Arbeitspaket C5).
3. **Haltestrom-Kennlinie** ist vorläufig (Telemetrie und eine SYSID). Genauer wird sie mit SYSID an mehreren Winkeln.
4. **Gain-Scheduling über d^** (andere Gains je Zuladung) ist vorgesehen, aber nicht gebaut. Es kommt nur, wenn
   ein Satz für 0–600 g nicht reicht.

---

## 10. Wo steht was

| Thema | Datei |
|---|---|
| Takte, Budgets | `software/Core/Includes/config/timing_config.h` |
| Interrupt-Prioritäten | `software/Core/Includes/config/irq_priorities.h` |
| Gains, Beobachter-Koeffizienten, Haltestrom, Stromgrenzen | `software/Core/Includes/config/controller_gains_config.h` |
| Beobachter, Prädiktion, Regelgesetz, Rampe | `software/Core/Sources/controllers/motion_controller.c` |
| Startmodus, Zustandsautomat, Motion-Interrupt | `software/Core/Sources/application/voice_coil_controller_application.c` |
| Stromregler | `software/Core/Sources/controllers/current_controller.c` |
| Supervisor | `software/Core/Sources/controllers/supervisor_controller.c` |
| Modell aus Messung | `tools/sysid_fit.py` |
| Auslegung (Gains, Beobachter, Robustheit, Testvektor) | `tools/observer_design.py` |
| Test Firmware gegen Python-Referenz | `software/tests/motion_controller_test.c` |

### Vorschlag zum Einlesen

1. Abschnitt 4.1 nachrechnen. Dann hat man das Gefühl dafür, was Kp_i und Kd bedeuten.
2. `tools/observer_design.py --b 12275 --a1 19.67 --a0 -7.1 --t-ms 2.7 --wn-hz 10 --zeta 1.2` laufen lassen
   und die Ausgabe mit Abschnitt 7 vergleichen. Danach `--wn-hz` und `--zeta` variieren und beobachten, wie
   sich Ms, Phasenreserve und Rauschen verschieben. Ohne diese Optionen durchsucht das Tool sein Standardraster;
   dessen ζ-Liste (0,7/0,9/1,1) enthält 1,2 nicht.
3. `MOTION_CONTROLLER_LAW_STEP` in `motion_controller.c` lesen. Das ist genau Abschnitt 3 und 4 in Code (~60 Zeilen).
4. In der Telemetrie `u_p_mA`, `u_d_mA` und `obs_load_mA` ansehen. Daran sieht man, welcher Term gerade arbeitet.
