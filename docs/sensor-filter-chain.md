# Sensor-Filterkette und Regeltakt

Stand: 1-kHz-Umstellung (docs/arbeitspaket-bandbreite-5x-code.md, C0–C11).

## Takte

Alle Raten stehen zentral in `software/Core/Includes/controllers/motion_timing_config.h`:

| Konstante | Wert | Bedeutung |
|---|---|---|
| `ADC_REGULAR_FS_HZ` | 10 kHz | reguläre ADC-Gruppe (PWM-synchron, DMA) |
| `MOTION_FS_HZ` | 1 kHz | Regelpfad: Beobachter und Regelgesetz im Motion-Interrupt |
| `MONITOR_FS_HZ` | 100 Hz | Monitorpfad: Anzeige, Supervisor, Telemetrie |
| `ADC_SAMPLES_PER_MOTION` | 10 | Samples je Regelblock |
| `MONITOR_DECIMATION` | 10 | Regelblöcke je Monitorblock |
| `MOTION_WCET_BUDGET_US` | 300 | Laufzeitbudget des Motion-Tasks |
| `MOTION_STALL_TIMEOUT_TICKS` | 2 ms | Supervisor-Trip `SUPERVISOR_EVENT_MOTION_STALLED` |

Ein anderes `MOTION_FS_HZ` erfordert neue Beobachterkoeffizienten
(`tools/observer_design.py --fs`); `controller_gains_config.h` bricht den Build sonst ab.
Die Multisinus-Tabelle der SYSID (`tools/gen_multisine.py --fs`) wird ebenfalls geprüft.

## Blockbildung (C1)

`adc_accumulator` summiert jedes ADC-Sample in der DMA-ISR (Double-Buffer). Im
Zählerbetrieb (`block_size = ADC_SAMPLES_PER_MOTION`) schaltet die ISR nach genau
10 Samples selbst um und meldet „Block fertig“. Die Blockgrenzen liegen damit
im PWM-Raster und hängen nicht vom Vordergrund ab. Der Leser holt den letzten
fertigen Block per Sequenzzähler (`ADC_ACC_TAKE_COMPLETED`) und erkennt
übersprungene Blöcke.

## Zwei Pfade (C3)

```
ADC 10 kHz ─► Akkumulator ─┬─► Regelpfad 1 kHz (Motion-Interrupt, Prio 3)
                           │     Blockmittel (10 Samples) ─► Rohwinkel angle_raw_mdeg
                           │     ─► Beobachter + Regelgesetz (motion_controller.c)
                           │
                           └─► Monitorpfad 100 Hz (Vordergrund)
                                 10 Regelblöcke summiert (Seqlock-Übergabe)
                                 ─► IIR (Butterworth 12 Hz) ─► angle_mdeg
                                 ─► LS-Geschwindigkeit + PT1 ─► angle_velocity_mdps
                                 ─► PT1000, VBUS, Encoder
                                 ─► Supervisor, Anzeige, Telemetrie
```

- Der Regelpfad nutzt nur den ungefilterten Rohwinkel. Er enthält keinen IIR-Verzug
  mehr; Geschwindigkeit und Last schätzt der Beobachter.
- Der Monitorpfad rechnet die bisherige Filterkette unverändert bei 100 Hz
  (`SENSOR_FILTER_FS_HZ = MONITOR_FS_HZ`). Supervisor-Grenzen und
  Bestätigungszähler behalten damit ihre Bedeutung.

## Interrupts

| Priorität | Quelle |
|---|---|
| 1 | ADC/DMA (Akkumulator) |
| 2 | TIM4 (Stromregler 10 kHz), CAN, Encoder |
| 3 | Motion-Interrupt (SPI2-Vektor, per `NVIC_SetPendingIRQ` aus der ADC-ISR) |
| 4 | I2C1, USART3 |

Der Vordergrund regelt nicht mehr. Ein überschrittenes Schleifenbudget wird nur
gezählt (`foreground_loop_overruns`). Deadline- und WCET-Verletzungen des
Motion-Tasks schalten weiterhin ab.

## Zustandsübergaben

- Der Motion-Interrupt setzt den Applikationszustand nur `LIFTOFF → RUN` und `→ ERROR`.
- Der Vordergrund setzt bei Fehlern zuerst `ERROR` und schaltet danach ab.
- Die Diagnose des Motion-Controllers (Telemetrie) wird per Seqlock gelesen
  (`MOTION_CONTROLLER_GET_DIAG`).
