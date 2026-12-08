/*
 * sensor_filter_config.h
 *
 * Zentrale Parameter der Sensor-Filterkette (Details und Herleitung in
 * docs/sensor-filter-chain.md).
 *
 *   10 kHz ADC --(ISR-Akkumulator, Block 1 ms)--> Regelpfad MOTION_FS_HZ (1 kHz):
 *     nur Blockmittel -> Kalibrierung -> Rohwinkel (Messgroesse des Beobachters),
 *     KEINE Filterung (kein IIR-Verzug im Regelkreis).
 *   Regelpfad --(MONITOR_DECIMATION Bloecke = 10 ms)--> Monitorpfad MONITOR_FS_HZ (100 Hz):
 *     Winkel:        IIR 2. Ordnung, Butterworth 12 Hz (auf dem x8-Rohwert)
 *     Geschwindigkeit: LS-Steigung ueber SPAN+1 Samples + PT1 (fc = 10 Hz)
 *     PT1000 / VBUS: Blockmittel (keine weitere Filterung)
 *   Der Monitorpfad speist Anzeige, Supervisor und Telemetrie. Rauschen und
 *   Verzug von angle_mdeg / angle_velocity_mdps bleiben damit wie bei 100 Hz;
 *   die Supervisor-Schwellen gelten unveraendert.
 */
#ifndef SENSOR_FILTER_CONFIG_H_
#define SENSOR_FILTER_CONFIG_H_

#include "common/filter.h"
#include "controllers/motion_timing_config.h"

/* Abtastrate des Monitorpfads. Alle Koeffizienten unten gelten fuer 100 Hz. */
#define SENSOR_FILTER_FS_HZ            MONITOR_FS_HZ

#if SENSOR_FILTER_FS_HZ != 100U
#error "sensor_filter_config.h coefficients are designed for a 100 Hz monitor path"
#endif

/*
 * Winkel-IIR (Q14), fs = 100 Hz: Butterworth 2. Ordnung, fc = 12 Hz
 * (tools/cascade_design.py, bilinear mit Vorverzerrung).
 *   b = [0.0913, 0.1826, 0.0913]
 *   a = [1.0000, -0.9824, 0.3477]
 * Phase bei 2 Hz -13 deg. Der vorherige Filter (MATLAB, -72 deg bei 2 Hz,
 * ~80 ms Verzug) begrenzte laut SYSID-Messung die Positionsbandbreite auf
 * ~0.5 Hz. Fuer das Rohwinkel-Rauschen (~15 mdeg rms) reicht der schwaechere
 * Tiefpass. Die Koeffizienten ergeben exakt DC-Verstaerkung 1.
 */
#define SENSOR_FILTER_ANGLE_ORDER      2U
#define SENSOR_FILTER_ANGLE_B0         1496
#define SENSOR_FILTER_ANGLE_B1         2992
#define SENSOR_FILTER_ANGLE_B2         1496
#define SENSOR_FILTER_ANGLE_A1         (-16096)
#define SENSOR_FILTER_ANGLE_A2         5696

/*
 * Geschwindigkeit: Least-Squares-Steigung des (nur blockgemittelten) Winkels ueber
 * SPAN Motion-Samples (SPAN * 10 ms), danach PT1.
 * SPAN: 1..SENSOR_FILTER_VEL_SPAN_MAX. Groesser = weniger Rauschen, mehr Verzug
 * (Verzug der Differenz = SPAN * 5 ms).
 */
#define SENSOR_FILTER_VEL_SPAN_MAX     8U
#define SENSOR_FILTER_VEL_SPAN         4U

/*
 * PT1 der Geschwindigkeit: y += alpha * (x - y), alpha in Q14.
 *   alpha = 1 - exp(-2 pi fc / fs); fc = 10 Hz, fs = 100 Hz -> 0.4665 -> 7643
 * Zeitkonstante ~ 16 ms. alpha = 16384 schaltet den PT1 ab.
 */
#define SENSOR_FILTER_VEL_PT1_ALPHA_Q14 7643

/*
 * Gewicht auf der Tauchspule: gleitender Mittelwert (Moving Average) ueber
 * N Monitor-Samples. 200 Samples bei 100 Hz = 2 s Fenster (Verzug ~1 s).
 * Groesser = ruhiger, aber traeger. Max. SENSOR_FILTER_WEIGHT_MA_LEN_MAX.
 */
#define SENSOR_FILTER_WEIGHT_MA_LEN      200U
#define SENSOR_FILTER_WEIGHT_MA_LEN_MAX  512U

#if (SENSOR_FILTER_WEIGHT_MA_LEN < 1U) || (SENSOR_FILTER_WEIGHT_MA_LEN > SENSOR_FILTER_WEIGHT_MA_LEN_MAX)
#error "SENSOR_FILTER_WEIGHT_MA_LEN out of range"
#endif

#if (SENSOR_FILTER_VEL_SPAN < 1U) || (SENSOR_FILTER_VEL_SPAN > SENSOR_FILTER_VEL_SPAN_MAX)
#error "SENSOR_FILTER_VEL_SPAN out of range"
#endif

#endif /* SENSOR_FILTER_CONFIG_H_ */
