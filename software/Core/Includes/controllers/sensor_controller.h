#ifndef SENSOR_CONTROLLER_H_
#define SENSOR_CONTROLLER_H_

#include <stdint.h>
#include <stdbool.h>

#include "stm32f1xx_hal.h"

#include "sensors/motor_sensors.h"
#include "sensors/menu_encoder.h"
#include "sensors/pt1000_sensor.h"
#include "sensors/vbus_sensor.h"
#include "hardware/gpio_irq.h"
#include "controllers/tmp_controller.h"
#include "common/adc_accumulator.h"

#define SENSOR_CONTROLLER_MOTION_SAMPLE_RATE_HZ 100U


/**
 * @brief Ganzzahlige Messwerte des Sensor-Controllers.
 *
 * Skalierte Werte verwenden die im Feldnamen angegebene Einheit. Die
 * Minima und Maxima beschreiben den kalibrierten bzw. softwareseitig
 * darstellbaren Bereich; sie werden nicht zur Laufzeit begrenzt.
 */
typedef struct
{
    /**
     * @brief Winkel nach Nullpunktkorrektur [mdeg].
     * @details Min.: -360000, Max.: 360000 (bei Sin/Cos nach Nullpunktsetzung).
     */
    int32_t angle_mdeg;

    /**
     * @brief Ungefilterter Winkel (nur Blockmittel 10 ms) nach Nullpunktkorrektur [mdeg].
     * @details Messgroesse des Zustandsbeobachters im Motion-Controller; gleicher
     *          Bezug wie angle_mdeg, aber ohne Winkel-IIR (kein Filterverzug).
     */
    int32_t angle_raw_mdeg;

    /**
     * @brief Winkelgeschwindigkeit [mdps].
     * @details Min.: -180000000, Max.: 179999000 bei dt_ms >= 1; der Bereich
     *          skaliert mit dem Abtastintervall.
     */
    int32_t angle_velocity_mdps;

    /**
     * @brief Strom [mA].
     * @details Kalibrierter Messbereich: Min. -30000, Max. 30000.
     */
    volatile int32_t current_mA;

    /**
     * @brief PT1000-Temperatur [cdeg].
     * @details Kalibrierter Näherungsbereich: Min. 0 (0 °C), Max. 15000
     *          (150 °C).
     */
    int32_t pt1000_temperature_cdeg;

    /**
     * @brief MOSFET-Temperatur des TMP102 [mC].
     * @details Sensorbereich: Min. -55000 (-55 °C), Max. 125000 (125 °C).
     */
    int32_t mosfet_temperature_mC;

    /**
     * @brief Busspannung [mV].
     * @details Kalibrierter Messbereich: Min. 0, Max. 30000 (30 V).
     */
    int32_t vbus_mV;

    /**
     * @brief Mehrturnige Encoderposition [mdeg].
     * @details Kein physikalisches Limit; darstellbarer Bereich eines int32_t:
     *          Min. INT32_MIN, Max. INT32_MAX.
     */
    int32_t encoder1_position_mdeg;

    /**
     * @brief Encoder-Drehzahl [rpm].
     * @details Bei 2000 Counts/Umdrehung und dt_ms >= 1: Min. -983040,
     *          Max. 983010.
     */
    int32_t encoder1_rpm;

    /**
     * @brief Menue-Encoder-Schritte seit Nullpunkt.
     * @details Darstellbarer Bereich eines int32_t: Min. INT32_MIN,
     *          Max. INT32_MAX.
     */
    int32_t menu_steps;

    /**
     * @brief Richtung der letzten Menue-Encoderbewegung.
     * @details Min. -1, Max. 1; 0 bedeutet keine neue Bewegung.
     */
    int8_t  menu_direction;

    /**
     * @brief Anzahl erkannter Indeximpulse.
     * @details Min. 0, Max. UINT32_MAX.
     */
    uint32_t menu_index_count;

    /* ADC/DMA source sequence and derived motion-sample freshness. */
    uint32_t adc_sample_sequence;
    uint32_t adc_sample_timestamp;
    uint32_t adc_samples_missed;
    uint32_t motion_sample_sequence;

    volatile bool ov_irq_flag;

    bool angle_valid;
    volatile bool current_valid;
    bool pt1000_valid;
    bool mosfet_temperature_valid;
    bool vbus_valid;
    bool encoder1_valid;
    bool menu_encoder_valid;

} sensor_data_t;


typedef struct
{
    motor_sensors_t motor;   /* Winkelgeber (Winkel + Winkelgeschw.) und Motor-Encoder */
    menu_encoder_t  menu;    /* Menue-Geber (Schritte + Richtung, Z-Index auf PB12) */

    pt1000_sensor_t pt1000;
    vbus_sensor_t vbus;

    tmp_controller_t tmp;    /* TMP102 (MOSFET-Temperatur), asynchron ueber I2C */

    sensor_data_t data;

    uint32_t last_motion_tick;   /* Zeitstempel des letzten Winkel-/Geber-Updates (HAL_GetTick) */
    uint32_t last_adc_sequence;          /* Sequenz des letzten Samples im zuletzt verarbeiteten Block */
    uint32_t last_adc_block_timestamp;   /* DWT-Zeitstempel des letzten Samples im letzten Block */
    bool     adc_block_started;          /* erster Block nach dem Start ist nur Referenz */
    adc_accumulator_t raw_acc;           /* Akkumulator fuer SENSOR_CONTROLLER_UPDATE_RAW() */

} sensor_controller_t;


/// @brief Initialisiert alle Sensoren inkl. TMP-Controller (kein blockierender I2C-Zugriff).
/// @param inst Sensor-Controller
/// @param hi2c I2C-Handle des TMP102
/// @return false bei ungueltigen Parametern
bool SENSOR_CONTROLLER_INIT(sensor_controller_t *inst, I2C_HandleTypeDef *hi2c);

/* Alle 10 ms: holt die in der ADC-ISR aufaddierten Blocksummen ab (alle
 * 10-kHz-Samples, keine Luecken) und aktualisiert die Sensoren aus den
 * Blockmitteln. adc_samples_missed zaehlt per DWT-Zeitstempel erkannte Verluste. */
void SENSOR_CONTROLLER_UPDATE(sensor_controller_t *inst);

/* Einzelne Rohwerte einspeisen (Tests/Diagnose); laeuft durch dieselbe
 * Akkumulator-/Dezimierungskette, verarbeitet wird alle 10 ms. */
void SENSOR_CONTROLLER_UPDATE_RAW(sensor_controller_t *inst,
                                  uint16_t adc_angle_a,
                                  uint16_t adc_angle_b,
                                  uint16_t adc_pt1000,
                                  uint16_t adc_vbus);

/// @brief 
/// @param inst 
/// @return 
sensor_data_t SENSOR_CONTROLLER_GET_DATA(sensor_controller_t *inst);

/// @brief Uebernimmt den gemessenen Strom aus dem Stromregler.
/// @param inst Sensor-Controller
/// @param current_mA Kalibrierter Strom in mA
void SENSOR_CONTROLLER_SET_CURRENT(sensor_controller_t *inst, int32_t current_mA);

/// @brief Niedrig priorisiertes Update: treibt den TMP-Controller und
///        uebernimmt die MOSFET-Temperatur (nicht blockierend).
void SENSOR_CONTROLLER_UPDATE_SLOW(sensor_controller_t *inst);

/// @brief Rechnet einen (gemittelten) Rohwert des analogen Winkelgebers in
///        den Wippenwinkel um, wie er in sensor_data_t::angle_mdeg erscheint
///        (Kalibrierung, Nullpunkt, Uebersetzung; ohne Eingangsfilter).
/// @param raw_x8 ADC-Rohwert Kanal A mal 8 (3 Nachkommabits durch Mittelung)
/// @return Winkel [mdeg]
/* Nur blockgemittelter (nicht IIR-gefilterter) Winkel, gleiche Skala wie
 * data.angle_mdeg (Nullpunkt und Uebersetzung Geber -> Wippe). */
int32_t SENSOR_CONTROLLER_GET_RAW_ANGLE_MDEG(const sensor_controller_t *inst);

int32_t SENSOR_CONTROLLER_ANGLE_RAW_X8_TO_MDEG(const sensor_controller_t *inst, int32_t raw_x8);

#endif