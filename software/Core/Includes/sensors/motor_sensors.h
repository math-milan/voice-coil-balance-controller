#ifndef MOTOR_SENSORS_H_
#define MOTOR_SENSORS_H_

#include <stdint.h>
#include <stdbool.h>

#include "common/filter.h"
#include "common/calibration.h"
#include "sensors/sensor_filter_config.h"

/*
 * Gemeinsames Sensor-Modul fuer die Motor-Inputs:
 *   - Winkelgeber (analoger Geber ODER Sinus/Cosinus-Geber)
 *     -> liefert Winkel und Winkelgeschwindigkeit.
 *   - Motor-Encoder (inkremental, Quadratur x4)
 *     -> liefert Position und Drehzahl (RPM).
 * Beide arbeiten auf den Rohwerten der Hardware-Ebene; das Zusammenfuehren
 * mit der Zeitbasis (dt_us bzw. dt_ms) passiert hier.
 * Winkel-IIR und Geschwindigkeit laufen im Monitorpfad (MONITOR_FS_HZ); der
 * Regelpfad nutzt nur MOTOR_SENSORS_RAW_ANGLE_X8 (ohne Filter).
 */

/// @brief Winkelgeber-Typ.
typedef enum
{
    ANGLE_SENSOR_ANALOG,   /* ein analoger Ausgang -> nur Kanal A */
    ANGLE_SENSOR_SINCOS    /* Sinus/Cosinus-Geber  -> Kanal A und B */

} angle_sensor_type_t;


/// @brief Winkelgeber: liefert Winkel (mdeg) und Winkelgeschwindigkeit (mdps).
typedef struct
{
    angle_sensor_type_t type;

    int32_t angle_mdeg;
    int32_t velocity_mdps;

    int32_t zero_offset_mdeg;   /* Kalibrierter Nullpunkt: wird vom Winkel abgezogen */

    bool valid;

    int32_t last_angle_mdeg;    /* Letzter (ungefilterter) Winkel inkl. Nullpunkt */
    bool    started;            /* Erste Messung laedt die Filter vor */

    /* Geschwindigkeit: Verlauf des nur blockgemittelten Winkels (ohne
     * Nullpunkt, damit ein Nullsetzen keinen Sprung erzeugt) und PT1. */
    int32_t  vel_hist_mdeg[SENSOR_FILTER_VEL_SPAN_MAX + 1U];
    uint32_t vel_hist_dt_us[SENSOR_FILTER_VEL_SPAN_MAX + 1U];
    uint8_t  vel_hist_idx;      /* Index des neuesten Eintrags */
    uint8_t  vel_hist_fill;     /* Anzahl gueltiger Differenzen (0..SPAN) */

    iir_filter_t input_filter[2];
    calibration_t cal[2];       /* Kanal A (bzw. analog) / Kanal B */

} angle_sensor_t;


/// @brief Motor-Encoder (inkremental, Quadratur x4): Position und Drehzahl.
typedef struct
{
    int32_t counts_per_rev;     /* Geber-Ticks pro Umdrehung */

    int32_t position_mdeg;      /* Aufintegrierte Position in Milligrad (mehrtrumig) */
    int32_t rpm;                /* Drehzahl in Umdrehungen pro Minute */

    int32_t zero_offset_mdeg;   /* Kalibrierter Nullpunkt */

    int32_t last_count;         /* Letzter gelesener Rohzaehlerstand */
    bool    started;            /* Erster Update nur als Referenz */
    bool    valid;

} motor_encoder_t;


/// @brief Buendel der Motor-Inputs: Winkelgeber und Motor-Encoder.
typedef struct
{
    angle_sensor_t  angle;
    motor_encoder_t encoder;

} motor_sensors_t;


/// @brief  Initialisiert Winkelgeber und Motor-Encoder.
/// @param inst
/// @param angle_type      Geber-Typ des Winkelgebers (analog oder sincos)
/// @param counts_per_rev  Geber-Ticks pro Umdrehung des Motor-Encoders (muss > 0 sein)
void MOTOR_SENSORS_INIT(motor_sensors_t *inst,
                        angle_sensor_type_t angle_type,
                        int32_t counts_per_rev);

/// @brief  Aktualisiert den Winkelgeber aus den ADC-Rohwerten.
/// @param inst
/// @param adc_a  ADC-Rohwert Kanal A (bzw. analog)
/// @param adc_b  ADC-Rohwert Kanal B (nur bei SINCOS genutzt)
/// @param dt_us  Zeit seit dem letzten Update in Mikrosekunden (0 -> keine Geschwindigkeit)
void MOTOR_SENSORS_UPDATE_ANGLE(motor_sensors_t *inst,
                                uint16_t adc_a,
                                uint16_t adc_b,
                                uint32_t dt_us);

/// @brief  Wie MOTOR_SENSORS_UPDATE_ANGLE, aber mit Blockmitteln in 1/8 LSB
///         (ADC_ACC_MEAN_FRAC = 3 Nachkommabits aus der Dezimierung).
void MOTOR_SENSORS_UPDATE_ANGLE_X8(motor_sensors_t *inst,
                                   int32_t adc_a_x8,
                                   int32_t adc_b_x8,
                                   uint32_t dt_us);

/// @brief  Regelpfad: Winkel aus Blockmitteln (x8) ohne Filter, Nullpunkt
///         abgezogen [mdeg]. Aendert keinen Zustand (ISR-tauglich).
int32_t MOTOR_SENSORS_RAW_ANGLE_X8(const motor_sensors_t *inst,
                                   int32_t adc_a_x8,
                                   int32_t adc_b_x8);

/// @brief  Aktualisiert den Motor-Encoder aus dem Rohzaehlerstand.
/// @param inst
/// @param raw_count  16-Bit-Rohzaehlerstand der Hardware (0..0xFFFF)
/// @param dt_ms      Zeit seit dem letzten Update in Millisekunden (muss > 0 sein)
void MOTOR_SENSORS_UPDATE_ENCODER(motor_sensors_t *inst,
                                  int32_t raw_count,
                                  uint32_t dt_ms);

/// @brief  Winkel in Milligrad (Nullpunkt bereits abgezogen).
int32_t MOTOR_SENSORS_GET_ANGLE(const motor_sensors_t *inst);

/// @brief  Winkelgeschwindigkeit in Milligrad/s.
int32_t MOTOR_SENSORS_GET_ANGLE_VELOCITY(const motor_sensors_t *inst);

/// @brief  Encoder-Position in Milligrad (Nullpunkt bereits abgezogen).
int32_t MOTOR_SENSORS_GET_POSITION(const motor_sensors_t *inst);

/// @brief  Encoder-Drehzahl in Umdrehungen pro Minute.
int32_t MOTOR_SENSORS_GET_RPM(const motor_sensors_t *inst);

/// @brief  RUNTIME-CONFIGURATION: Setzt die aktuelle Winkelposition als neuen Nullpunkt (0 mdeg).
void MOTOR_SENSORS_SET_ANGLE_ZERO(motor_sensors_t *inst);

/// @brief  RUNTIME-CONFIGURATION: Setzt die aktuelle Encoder-Position als neuen Nullpunkt (0 mdeg).
void MOTOR_SENSORS_SET_ENCODER_ZERO(motor_sensors_t *inst);

#endif /* MOTOR_SENSORS_H_ */
