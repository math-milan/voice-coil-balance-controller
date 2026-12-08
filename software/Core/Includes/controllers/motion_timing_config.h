/*
 * motion_timing_config.h
 *
 * Zentrale Taktraten des Sensor-/Motion-Pfads
 * (docs/arbeitspaket-bandbreite-5x-code.md, C0).
 *
 *   10 kHz ADC --(Block ADC_SAMPLES_PER_MOTION, Umschaltung in der ADC-ISR)--> MOTION_FS_HZ
 *     Regelpfad (Motion-ISR):   Blockmittel -> Kalibrierung -> Rohwinkel -> Beobachter/Regler
 *     Monitorpfad (Vordergrund): MONITOR_DECIMATION Bloecke -> Winkel-IIR, LS-Ableitung, PT1,
 *                                PT1000, VBUS, Encoder -> Anzeige, Supervisor, Telemetrie
 *
 * Alle abgeleiteten Groessen (Scheduler-Deadlines, Haltezeiten in Takten,
 * Rampenschritte, SYSID-Abtastrate) kommen aus diesen Konstanten. Ein Wechsel
 * auf z. B. 2 kHz ist damit eine Aenderung von MOTION_FS_HZ; die Beobachter-
 * Koeffizienten (controller_gains_config.h) muessen dann neu erzeugt werden
 * (tools/observer_design.py --fs), sonst bricht der Build ab.
 */
#ifndef MOTION_TIMING_CONFIG_H_
#define MOTION_TIMING_CONFIG_H_

/* Takt des DWT-Zykluszaehlers (= SYSCLK). */
#define MOTION_CPU_CLOCK_HZ        72000000U

/* Abtastrate der regulaeren ADC-Gruppe (TIM1_CC3, PWM-Raster). */
#define ADC_REGULAR_FS_HZ          10000U

/* Motion-Takt: Regelpfad, Beobachter, Regelgesetz, SYSID. */
#ifndef MOTION_FS_HZ
#define MOTION_FS_HZ               1000U
#endif

/* Monitor-Takt: Anzeige, Supervisor, Telemetrie, gefilterter Winkel. */
#define MONITOR_FS_HZ              100U

#define MOTION_TS_US               (1000000U / MOTION_FS_HZ)
#define ADC_SAMPLES_PER_MOTION     (ADC_REGULAR_FS_HZ / MOTION_FS_HZ)
#define MONITOR_DECIMATION         (MOTION_FS_HZ / MONITOR_FS_HZ)
#define MONITOR_TS_US              (1000000U / MONITOR_FS_HZ)
#define MONITOR_TS_MS              (1000U / MONITOR_FS_HZ)

/* Perioden in DWT-Takten. */
#define MOTION_PERIOD_TICKS        (MOTION_CPU_CLOCK_HZ / MOTION_FS_HZ)
#define MONITOR_PERIOD_TICKS       (MOTION_CPU_CLOCK_HZ / MONITOR_FS_HZ)

/* Laufzeitbudget des Motion-Takts (ISR): 300 us (30 % CPU bei 1 kHz), Ziel < 100 us. */
#define MOTION_WCET_BUDGET_US      300U
#define MOTION_WCET_BUDGET_TICKS   ((MOTION_CPU_CLOCK_HZ / 1000000U) * MOTION_WCET_BUDGET_US)

/* Motion-ISR gilt als stehengeblieben, wenn der zuletzt verarbeitete Block
 * aelter als zwei Takte ist (bei 1 kHz: 2 ms). */
#define MOTION_STALL_TIMEOUT_TICKS (2U * MOTION_PERIOD_TICKS)

/*
 * NVIC-Prioritaeten (Gruppe 4: nur Preemption, 0 = hoechste):
 *   1  ADC/DMA (Akkumulator, Blockumschaltung)
 *   2  TIM4 (Stromregler 10 kHz), CAN, Encoder-Index
 *   3  Motion-ISR (Software-Interrupt nach "Block fertig")
 *   4  I2C (TMP102/EEPROM), USART3
 *  15  SysTick
 */
#define MOTION_IRQ_PRIORITY        3U
#define PERIPHERAL_IRQ_PRIORITY    4U

#if (ADC_REGULAR_FS_HZ % MOTION_FS_HZ) != 0
#error "ADC_REGULAR_FS_HZ must be an integer multiple of MOTION_FS_HZ"
#endif
#if (MOTION_FS_HZ % MONITOR_FS_HZ) != 0
#error "MOTION_FS_HZ must be an integer multiple of MONITOR_FS_HZ"
#endif
#if (MOTION_PERIOD_TICKS * MOTION_FS_HZ) != MOTION_CPU_CLOCK_HZ
#error "MOTION_FS_HZ must divide MOTION_CPU_CLOCK_HZ"
#endif
#if MOTION_WCET_BUDGET_TICKS >= MOTION_PERIOD_TICKS
#error "MOTION_WCET_BUDGET_US must be shorter than the motion period"
#endif

#endif /* MOTION_TIMING_CONFIG_H_ */
