#ifndef CALIBRATION_CONFIG_H
#define CALIBRATION_CONFIG_H

/*
 * calibration_config.h
 *
 * Kalibrierwerte fuer die lineare Sensor-Kalibrierung (siehe calibration.h).
 * slope liegt in Q12 (CAL_FRAC == 12, 1.0 == 4096), offset in der
 * physikalischen Einheit des jeweiligen Sensors (mdeg, cdeg, mV, mA).
 *
 * Annahme: 12-Bit-ADC (0..4095), Vref = 3.3 V. Werte sind Startwerte und
 * sollten nach Messungen an der realen Hardware angepasst werden.
 */

/* Ein-Kanal-Winkelgeber: 0..360 Grad ueber den ADC-Bereich 0..3.3 V.
 * Voraussetzung: die 0..5-V-Sensorausgabe wird auf den ADC-Bereich skaliert. */
#define CAL_ANGLE_SLOPE_Q12    360088
#define CAL_ANGLE_OFFSET       0

/* Nullpunkt der Wippe (Sollwinkel, "Mitte" der Tauchspule) in mdeg des
 * kalibrierten Winkels. Nur Default: der vom Anwender eingestellte Wert steht
 * im EEPROM (runtime_config_t.zero_angle_mdeg, application/zero_point_setup.h).
 * Die Supervisor-Grenzen beziehen sich auf diesen Punkt (supervisor_config.h). */
#define CAL_ZERO_ANGLE_MDEG    46000

/* Sin/Cos-Signal: ADC-Spannung in mV, zentriert auf 1.65 V.
 * Uadc = Usensor * 0.6 + 150 mV; 0.5..4.5 V werden zu 0.45..2.85 V. */
#define CAL_SINCOS_SLOPE_Q12   3301
#define CAL_SINCOS_OFFSET      (-1650)

/* PT1000: grob linear von 0 bis 150 Grad C.
 * Spannungsteiler: 3.3 V -- 1 kOhm -- ADC -- PT1000 -- GND. */
#define CAL_PT1000_SLOPE_Q12   134737
#define CAL_PT1000_OFFSET      (-67369)

/* Busspannung: 0..30000 mV bei 0..3.3 V ADC (Bus-Verstaerkung 0.11). */
#define CAL_VBUS_SLOPE_Q12     30007
#define CAL_VBUS_OFFSET        0

/* Shunt: 1 mOhm, Verstaerkung 50, Vref 1.65 V; +/-30 A = 0.15..3.15 V. */
#define CAL_CURRENT_SLOPE_Q12  66016
#define CAL_CURRENT_OFFSET     (-33000)

#endif /* CALIBRATION_CONFIG_H */
