/*
 * sensor_filter_config.h
 *
 * Zentrale Parameter der Sensor-Filterkette (Details und Herleitung in
 * docs/sensor-filter-chain.md).
 *
 *   10 kHz ADC --(ISR-Akkumulator, Blockmittel 10 ms = Dezimierung)--> 100 Hz
 *     Winkel:        IIR 2. Ordnung, MATLAB-Koeffizienten (auf dem x8-Rohwert)
 *     Geschwindigkeit: Differenz ueber SPAN Samples + PT1 (fc = 10 Hz)
 *   PT1000 / VBUS:   Blockmittel (keine weitere Filterung)
 */
#ifndef SENSOR_FILTER_CONFIG_H_
#define SENSOR_FILTER_CONFIG_H_

#include "common/filter.h"

/* Abtastrate der Stufe 2 (Motion-Samples). */
#define SENSOR_FILTER_FS_HZ            100U

/*
 * Winkel-IIR (Q14), fs = 100 Hz, Butterworth 2. Ordnung, fc = 15 Hz. MATLAB:
 *   designfilt('lowpassiir','FilterOrder',2,'HalfPowerFrequency',15,
 *              'SampleRate',100,'DesignMethod','butter')
 *   b = [0.1311, 0.2622, 0.1311]
 *   a = [1.0000, -0.7478, 0.2722]
 * Wichtig: fs ist die Motion-Rate (100 Hz), nicht die ADC-Rate (10 kHz).
 */
#define SENSOR_FILTER_ANGLE_ORDER      2U
#define SENSOR_FILTER_ANGLE_B0         2148
#define SENSOR_FILTER_ANGLE_B1         4296
#define SENSOR_FILTER_ANGLE_B2         2148
#define SENSOR_FILTER_ANGLE_A1         (-12252)
#define SENSOR_FILTER_ANGLE_A2         4460

/*
 * Geschwindigkeit: Differenz des (nur blockgemittelten) Winkels ueber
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

#if (SENSOR_FILTER_VEL_SPAN < 1U) || (SENSOR_FILTER_VEL_SPAN > SENSOR_FILTER_VEL_SPAN_MAX)
#error "SENSOR_FILTER_VEL_SPAN out of range"
#endif

#endif /* SENSOR_FILTER_CONFIG_H_ */
