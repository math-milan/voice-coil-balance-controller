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
#include "controllers/motion_timing_config.h"
#include "sensors/sensor_filter_config.h"

/* Regelpfad (Motion-ISR) und Monitorpfad (Vordergrund), siehe
 * motion_timing_config.h und docs/sensor-filter-chain.md. */
#define SENSOR_CONTROLLER_MOTION_SAMPLE_RATE_HZ  MOTION_FS_HZ
#define SENSOR_CONTROLLER_MONITOR_SAMPLE_RATE_HZ MONITOR_FS_HZ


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
     * @brief Winkel nach Nullpunktkorrektur, Monitorpfad (100 Hz, Winkel-IIR) [mdeg].
     * @details Min.: -360000, Max.: 360000 (bei Sin/Cos nach Nullpunktsetzung).
     *          Fuer Anzeige, Supervisor und Telemetrie; nicht im Regelpfad.
     */
    int32_t angle_mdeg;

    /**
     * @brief Ungefilterter Winkel (nur Blockmittel 1 ms) nach Nullpunktkorrektur [mdeg].
     * @details Regelpfad (MOTION_FS_HZ, Motion-ISR): Messgroesse des
     *          Zustandsbeobachters; gleicher Bezug wie angle_mdeg, aber ohne
     *          Winkel-IIR (kein Filterverzug).
     */
    volatile int32_t angle_raw_mdeg;

    /**
     * @brief Winkelgeschwindigkeit, Monitorpfad (100 Hz) [mdps].
     * @details Min.: -180000000, Max.: 179999000 bei dt >= 1 ms; der Bereich
     *          skaliert mit dem Abtastintervall.
     */
    int32_t angle_velocity_mdps;

    /**
     * @brief Strom [mA].
     * @details Kalibrierter Messbereich: Min. -30000, Max. 30000.
     */
    volatile int32_t current_mA;

    /**
     * @brief Gewicht auf der Tauchspule, Monitorpfad (100 Hz) [mg].
     * @details Aus Strom und Winkel nach dem MATLAB-Modell
     *          m = ((15.7 + 10*phi) * I * 0.09 + 0.2049 * 9.81 * 0.09) / (9.81 * 0.18),
     *          phi [rad] relativ zum Nullpunkt (SENSOR_CONTROLLER_SET_ZERO_ANGLE),
     *          danach gleitender Mittelwert ueber SENSOR_FILTER_WEIGHT_MA_LEN
     *          Samples. Gueltig erst, wenn das Fenster einmal voll ist.
     */
    int32_t weight_mg;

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

    /* Regelpfad (Motion-ISR): Sequenz des letzten ADC-Samples, DWT-Zeitstempel
     * des zuletzt verarbeiteten Blocks, Zaehler. */
    volatile uint32_t adc_sample_sequence;
    volatile uint32_t adc_sample_timestamp;
    volatile uint32_t adc_samples_missed;     /* per DWT-Zeitstempel erkannte Verluste */
    volatile uint32_t motion_blocks_skipped;  /* Bloecke, die der Motion-Takt verpasst hat */
    volatile uint32_t motion_sample_sequence; /* je Motion-Takt (MOTION_FS_HZ) */

    /* Monitorpfad (Vordergrund, MONITOR_FS_HZ). */
    uint32_t monitor_sample_sequence;
    uint32_t monitor_sample_timestamp;        /* DWT-Zeitstempel des letzten Samples im Block */

    volatile bool ov_irq_flag;

    volatile bool angle_raw_valid;            /* Regelpfad */
    bool angle_valid;                         /* Monitorpfad */
    volatile bool current_valid;
    bool weight_valid;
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

    /* Gleitender Mittelwert des Gewichts (Monitorpfad). */
    int32_t  weight_ma_buf[SENSOR_FILTER_WEIGHT_MA_LEN];
    int64_t  weight_ma_sum;
    uint16_t weight_ma_index;
    uint16_t weight_ma_count;
    int32_t  weight_zero_angle_mdeg;  /* Nullpunkt (Waagerechte), phi = 0 im Modell */

    sensor_data_t data;

    /* Regelpfad (nur Motion-ISR) */
    uint32_t motion_blocks_taken;        /* blocks_completed des zuletzt abgeholten Blocks */
    uint32_t last_adc_block_timestamp;   /* DWT-Zeitstempel des letzten Samples im letzten Block */
    bool     adc_block_started;          /* erster Block nach dem Start ist nur Referenz */
    adc_acc_block_t monitor_acc;         /* Summe der Regelpfad-Bloecke fuer den Monitorpfad */
    uint32_t monitor_acc_blocks;

    /* Uebergabe Monitor-Block ISR -> Vordergrund (Seqlock: ungerade = wird geschrieben). */
    volatile adc_acc_block_t monitor_block;
    volatile uint32_t monitor_block_seq;
    uint32_t monitor_block_taken_seq;    /* nur Vordergrund */

    adc_accumulator_t raw_acc;           /* Akkumulator fuer SENSOR_CONTROLLER_UPDATE_RAW() */
    uint32_t raw_blocks_taken;

} sensor_controller_t;


/// @brief Initialisiert alle Sensoren inkl. TMP-Controller (kein blockierender I2C-Zugriff).
/// @param inst Sensor-Controller
/// @param hi2c I2C-Handle des TMP102
/// @return false bei ungueltigen Parametern
bool SENSOR_CONTROLLER_INIT(sensor_controller_t *inst, I2C_HandleTypeDef *hi2c);

/* Regelpfad, im Motion-Takt (ISR) aufrufen: holt den fertigen ADC-Block
 * (ADC_SAMPLES_PER_MOTION Samples) ab, berechnet angle_raw_mdeg und sammelt
 * die Bloecke fuer den Monitorpfad. Liefert true bei neuem Motion-Sample
 * (motion_sample_sequence erhoeht). */
bool SENSOR_CONTROLLER_MOTION_UPDATE(sensor_controller_t *inst);

/* Monitorpfad, im Vordergrund aufrufen: verarbeitet einen fertigen
 * Monitor-Block (MONITOR_DECIMATION Motion-Bloecke) mit Winkel-IIR,
 * LS-Ableitung, PT1, PT1000, VBUS und Encoder; aktualisiert den Menue-Geber. */
void SENSOR_CONTROLLER_UPDATE(sensor_controller_t *inst);

/* Einzelne Rohwerte einspeisen (Tests/Diagnose); laeuft durch dieselbe
 * Kette: je ADC_SAMPLES_PER_MOTION Werte ein Regelpfad-Sample, je
 * MONITOR_DECIMATION davon ein Monitor-Sample. */
void SENSOR_CONTROLLER_UPDATE_RAW(sensor_controller_t *inst,
                                  uint16_t adc_angle_a,
                                  uint16_t adc_angle_b,
                                  uint16_t adc_pt1000,
                                  uint16_t adc_vbus);

/// @brief Kopie der Messwerte. Felder des Regelpfads (volatile) koennen dabei
///        aus verschiedenen Motion-Takten stammen; jedes Feld fuer sich ist konsistent.
sensor_data_t SENSOR_CONTROLLER_GET_DATA(sensor_controller_t *inst);

/// @brief Uebernimmt den gemessenen Strom aus dem Stromregler.
/// @param inst Sensor-Controller
/// @param current_mA Kalibrierter Strom in mA
void SENSOR_CONTROLLER_SET_CURRENT(sensor_controller_t *inst, int32_t current_mA);

/// @brief Setzt den Nullpunkt (Waagerechte) fuer die Gewichtsberechnung;
///        phi im Modell = angle_mdeg - zero_angle_mdeg.
void SENSOR_CONTROLLER_SET_ZERO_ANGLE(sensor_controller_t *inst, int32_t zero_angle_mdeg);

/// @brief Niedrig priorisiertes Update: treibt den TMP-Controller und
///        uebernimmt die MOSFET-Temperatur (nicht blockierend).
void SENSOR_CONTROLLER_UPDATE_SLOW(sensor_controller_t *inst);

/* Nur blockgemittelter (nicht IIR-gefilterter) Winkel des Regelpfads (1 ms),
 * gleiche Skala wie data.angle_mdeg (Nullpunkt und Uebersetzung Geber -> Wippe). */
int32_t SENSOR_CONTROLLER_GET_RAW_ANGLE_MDEG(const sensor_controller_t *inst);

/// @brief Rechnet einen (gemittelten) Rohwert des analogen Winkelgebers in
///        den Wippenwinkel um, wie er in sensor_data_t::angle_mdeg erscheint
///        (Kalibrierung, Nullpunkt, Uebersetzung; ohne Eingangsfilter).
/// @param raw_x8 ADC-Rohwert Kanal A mal 8 (3 Nachkommabits durch Mittelung)
/// @return Winkel [mdeg]
int32_t SENSOR_CONTROLLER_ANGLE_RAW_X8_TO_MDEG(const sensor_controller_t *inst, int32_t raw_x8);

#endif