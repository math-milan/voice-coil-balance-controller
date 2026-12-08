/*
 * plant_config.h
 *
 * Mechanik und Geber der Wippe: Winkelgeber-Typ, Uebersetzung,
 * Encoder-Aufloesung und Gewichtsmodell. Genutzt von sensor_controller.c.
 * ANGLE_SENSOR_TYPE verweist auf angle_sensor_type_t aus sensors/motor_sensors.h.
 */
#ifndef PLANT_CONFIG_H_
#define PLANT_CONFIG_H_

/*
 * ---------------------------------------------------------------------
 * Winkelgeber-Typ  --  HIER ANPASSEN
 * ---------------------------------------------------------------------
 * ANGLE_SENSOR_SINCOS: Sinus/Cosinus-Geber, wertet Kanal A und B aus.
 * ANGLE_SENSOR_ANALOG: analoger Geber, nur Kanal A wird ausgewertet.
 */
#define ANGLE_SENSOR_TYPE   ANGLE_SENSOR_ANALOG

/*
 * Uebersetzung zwischen Sensorwelle und Wippe (nur fuer ANALOG).
 * Definition: Sensorumdrehungen pro Wippenumdrehung. Der Sensorwinkel wird
 * daher mit Nenner / Zaehler multipliziert. 16 / 5 entspricht 3.2.
 */
#define ANGLE_SENSOR_GEAR_RATIO_NUMERATOR    16
#define ANGLE_SENSOR_GEAR_RATIO_DENOMINATOR  5

/*
 * ---------------------------------------------------------------------
 * Geber-Aufloesung  --  HIER ANPASSEN
 * ---------------------------------------------------------------------
 * Geber-Ticks pro Umdrehung des Motor-Encoders (TIM2). Im Quadratur-Modus
 * TI12 (x4) entspricht das dem Vierfachen der Linienzahl des Gebers.
 * Der Menue-Geber (TIM3) arbeitet in Schritten und braucht keine Aufloesung.
 */
#define ENCODER1_COUNTS_PER_REV     2000

/*
 * ---------------------------------------------------------------------
 * Gewichtsmodell (aus MATLAB)  --  HIER ANPASSEN
 * ---------------------------------------------------------------------
 *   m = ((K0 + K_PHI * phi) * I * L_COIL + M_ROCKER * G * L_COIL) / (G * L_LOAD)
 *   I in A, phi in rad (Wippenwinkel).
 * WEIGHT_MODEL_TO_MG rechnet das Formelergebnis in mg um. Mit 0.2049 kg
 * Wippenmasse und Kraftkonstante in N/A liefert die Formel kg -> 1e6.
 * Falls die Formel direkt Gramm liefern soll: 1000.0f.
 */
#define WEIGHT_MODEL_K0            15.7f    /* Kraftkonstante bei phi = 0 [N/A] */
#define WEIGHT_MODEL_K_PHI         10.0f    /* Winkelabhaengigkeit [N/(A*rad)] */
#define WEIGHT_MODEL_L_COIL        0.09f    /* Hebelarm Tauchspule [m] */
#define WEIGHT_MODEL_M_ROCKER      0.2049f  /* Ausgleichsmasse der Wippe [kg] */
#define WEIGHT_MODEL_G             9.81f    /* [m/s^2] */
#define WEIGHT_MODEL_L_LOAD        0.18f    /* Hebelarm Gewicht [m] */
#define WEIGHT_MODEL_TO_MG         1000000.0f
/* Vorzeichen des Stroms im Modell relativ zu current_mA. Gemessen: mehr
 * Gewicht -> current_mA sinkt (Haltestrom leer ~ +25 mA), im Modell steigt I
 * mit dem Gewicht -> -1. */
#define WEIGHT_MODEL_CURRENT_SIGN  (-1)

#endif /* PLANT_CONFIG_H_ */
