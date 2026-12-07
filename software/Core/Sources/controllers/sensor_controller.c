/*
 * sensor_controller.c
 *
 * Buendelt die Einzelsensoren (Winkelgeber, PT1000, VBUS, Motor-Encoder
 * und Menue-Geber) hinter einer gemeinsamen Schnittstelle.
 * SENSOR_CONTROLLER_UPDATE() holt alle 10 ms die in der ADC-ISR aufaddierten
 * Blocksummen ab (lueckenlose Erfassung, Dezimierung per Blockmittel) und
 * aktualisiert die Sensoren sowie das gemeinsame sensor_data_t im Vordergrund.
 * Filterkette: docs/sensor-filter-chain.md, Parameter: sensor_filter_config.h.
 */

#include "controllers/sensor_controller.h"
#include "hardware/gpio_pins.h"
#include "common/error_handler.h"
#include "hardware/adc_acquisition.h"
#include "hardware/encoder.h"

#include <stddef.h>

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

#define MOTION_SENSOR_UPDATE_INTERVAL_MS 10U

/*
 * ---------------------------------------------------------------------
 * Geber-Aufloesung  --  HIER ANPASSEN
 * ---------------------------------------------------------------------
 * Geber-Ticks pro Umdrehung des Motor-Encoders (TIM2). Im Quadratur-Modus
 * TI12 (x4) entspricht das dem Vierfachen der Linienzahl des Gebers.
 * Der Menue-Geber (TIM3) arbeitet in Schritten und braucht keine Aufloesung.
 */
#define ENCODER1_COUNTS_PER_REV     2000

static int32_t angle_sensor_to_rocker(int32_t sensor_value)
{
    if (ANGLE_SENSOR_TYPE == ANGLE_SENSOR_ANALOG)
    {
        return (int32_t)(((int64_t)sensor_value * ANGLE_SENSOR_GEAR_RATIO_DENOMINATOR) /
                         ANGLE_SENSOR_GEAR_RATIO_NUMERATOR);
    }

    return sensor_value;
}

/* Z-Index (PB12) des Menue-Gebers: setzt dessen Schrittzaehler auf die
 * Referenzlage zurueck. Wird aus der EXTI-ISR aufgerufen. */
static void menu_index_callback(void *context)
{
    MENU_ENCODER_INDEX((menu_encoder_t *)context);
}

bool SENSOR_CONTROLLER_INIT(sensor_controller_t *inst, I2C_HandleTypeDef *hi2c)
{
    if ((inst == NULL) || (hi2c == NULL))
    {
        return false;
    }

    /* Winkelgeber + Motor-Encoder in einem Modul. */
    MOTOR_SENSORS_INIT(&inst->motor, ANGLE_SENSOR_TYPE, ENCODER1_COUNTS_PER_REV);

    /* Menue-Geber; seine Hardware ist TIM3. */
    MENU_ENCODER_INIT(&inst->menu);

    PT1000_SENSOR_INIT(&inst->pt1000);
    VBUS_SENSOR_INIT(&inst->vbus);

    /* Geber-Hardware starten und den Z-Index (PB12) anbinden. */
    MX_TIM2_Init();
    MX_TIM3_Init();
    Encoder_Start();
    Encoder_Index_Init(menu_index_callback, &inst->menu);

    GpioIrq_Init(GPIO_PIN_OVERVOLTAGE_PORT, GPIO_PIN_OVERVOLTAGE, GPIO_NOPULL, 0U, &inst->data.ov_irq_flag);

    inst->data.angle_mdeg = 0;
    inst->data.angle_raw_mdeg = 0;
    inst->data.angle_velocity_mdps = 0;
    inst->data.current_mA = 0;
    inst->data.pt1000_temperature_cdeg = 0;
    inst->data.mosfet_temperature_mC = 0;
    inst->data.vbus_mV = 0;

    inst->data.angle_valid = false;
    inst->data.current_valid = false;
    inst->data.pt1000_valid = false;
    inst->data.mosfet_temperature_valid = false;
    inst->data.vbus_valid = false;

    inst->data.encoder1_position_mdeg = 0;
    inst->data.encoder1_rpm = 0;
    inst->data.encoder1_valid = false;

    inst->data.menu_steps = 0;
    inst->data.menu_direction = 0;
    inst->data.menu_index_count = 0U;
    inst->data.menu_encoder_valid = false;
    inst->data.adc_sample_sequence = adc_regular_sequence;
    inst->data.adc_sample_timestamp = adc_regular_timestamp;
    inst->data.adc_samples_missed = 0U;
    inst->data.motion_sample_sequence = 0U;

    inst->last_motion_tick = HAL_GetTick();
    inst->last_adc_sequence = adc_regular_sequence;
    inst->last_adc_block_timestamp = 0U;
    inst->adc_block_started = false;
    ADC_ACC_INIT(&inst->raw_acc, 0U);

    /* TMP102: nur Handle anlegen, Konfiguration laeuft asynchron in UPDATE_SLOW. */
    return TMP_CONTROLLER_INIT(&inst->tmp, hi2c);
}

/* Stufe 2 (100 Hz): verarbeitet einen dezimierten Block (Blockmittel aller
 * ADC-Samples seit dem letzten Motion-Sample). */
static void process_block(sensor_controller_t *inst, const adc_acc_block_t *block,
                          uint32_t now, uint32_t dt_ms)
{
    const int32_t a_x8 = ADC_ACC_MEAN_X8(block, ADC_REG_ANALOG_A);
    const int32_t b_x8 = ADC_ACC_MEAN_X8(block, ADC_REG_ANALOG_B);
    const int32_t round_x8 = (int32_t)1 << (ADC_ACC_MEAN_FRAC - 1U);
    const uint16_t pt1000 = (uint16_t)((ADC_ACC_MEAN_X8(block, ADC_REG_PT1000) + round_x8) >>
                                       ADC_ACC_MEAN_FRAC);
    const uint16_t vbus = (uint16_t)((ADC_ACC_MEAN_X8(block, ADC_REG_BUS_VOLTAGE) + round_x8) >>
                                     ADC_ACC_MEAN_FRAC);

    inst->last_motion_tick = now;

    /* Winkelgeber: Winkel und Winkelgeschwindigkeit aus den Blockmitteln. */
    MOTOR_SENSORS_UPDATE_ANGLE_X8(&inst->motor, a_x8, b_x8, dt_ms);
    inst->data.angle_mdeg = angle_sensor_to_rocker(
        MOTOR_SENSORS_GET_ANGLE(&inst->motor));
    inst->data.angle_raw_mdeg = SENSOR_CONTROLLER_GET_RAW_ANGLE_MDEG(inst);
    inst->data.angle_velocity_mdps = angle_sensor_to_rocker(
        MOTOR_SENSORS_GET_ANGLE_VELOCITY(&inst->motor));
    inst->data.angle_valid         = true;

    /* Motor-Encoder (TIM2): Position und Drehzahl. */
    MOTOR_SENSORS_UPDATE_ENCODER(&inst->motor, Encoder_GetCount(&htim2), dt_ms);
    inst->data.encoder1_position_mdeg = MOTOR_SENSORS_GET_POSITION(&inst->motor);
    inst->data.encoder1_rpm           = MOTOR_SENSORS_GET_RPM(&inst->motor);
    inst->data.encoder1_valid         = inst->motor.encoder.valid;
    inst->data.motion_sample_sequence++;

    PT1000_SENSOR_UPDATE(&inst->pt1000, pt1000);
    inst->pt1000.valid = true;
    inst->data.pt1000_temperature_cdeg = PT1000_SENSOR_GET_TEMPERATURE(&inst->pt1000);
    inst->data.pt1000_valid = true;

    VBUS_SENSOR_UPDATE(&inst->vbus, vbus);
    inst->vbus.valid = true;
    inst->data.vbus_mV = VBUS_SENSOR_GET_VOLTAGE(&inst->vbus);
    inst->data.vbus_valid = true;
}

static void update_menu(sensor_controller_t *inst)
{
    /* Menue-Geber (TIM3): Schritte und Richtung. Der Z-Index laeuft ueber EXTI. */
    MENU_ENCODER_UPDATE(&inst->menu, Encoder_GetCount(&htim3));
    inst->data.menu_steps         = MENU_ENCODER_GET_STEPS(&inst->menu);
    inst->data.menu_direction     = MENU_ENCODER_GET_DIRECTION(&inst->menu);
    inst->data.menu_index_count   = inst->menu.index_count;
    inst->data.menu_encoder_valid = inst->menu.valid;
}

void SENSOR_CONTROLLER_UPDATE(sensor_controller_t *inst)
{
    adc_acc_block_t block;
    uint32_t now;
    uint32_t dt_ms;

    if (inst == NULL)
    {
        return;
    }

    inst->data.adc_sample_timestamp = adc_regular_timestamp;
    inst->data.adc_sample_sequence = adc_regular_sequence;
    adc_regular_ready = 0U;

    now = HAL_GetTick();
    dt_ms = now - inst->last_motion_tick;
    if ((dt_ms >= MOTION_SENSOR_UPDATE_INTERVAL_MS) &&
        ADC_ACC_TAKE(&adc_regular_acc, &block))
    {
        /* Verlust unabhaengig vom Sequenzzaehler pruefen: erwartete Anzahl
         * aus dem DWT-Zeitabstand zum Vorgaengerblock. Der erste Block nach
         * dem Start dient nur als Referenz. */
        if (inst->adc_block_started)
        {
            inst->data.adc_samples_missed += ADC_ACC_MISSED(inst->last_adc_block_timestamp,
                                                            &block,
                                                            ADC_REGULAR_CYCLES_PER_SAMPLE);
        }
        inst->adc_block_started = true;
        inst->last_adc_block_timestamp = block.last_timestamp;
        inst->last_adc_sequence = block.last_sequence;

        process_block(inst, &block, now, dt_ms);
    }

    update_menu(inst);
}

void SENSOR_CONTROLLER_UPDATE_RAW(sensor_controller_t *inst, uint16_t adc_angle_a, uint16_t adc_angle_b, uint16_t adc_pt1000, uint16_t adc_vbus)
{
    uint16_t samples[ADC_REG_COUNT];
    adc_acc_block_t block;
    uint32_t now;
    uint32_t dt_ms;

    if (inst == NULL)
    {
        return;
    }

    /* Gleiche Kette wie im Betrieb: Einzelwerte aufaddieren, alle 10 ms dezimieren. */
    samples[ADC_REG_BUS_VOLTAGE] = adc_vbus;
    samples[ADC_REG_PT1000]      = adc_pt1000;
    samples[ADC_REG_ANALOG_A]    = adc_angle_a;
    samples[ADC_REG_ANALOG_B]    = adc_angle_b;
    ADC_ACC_PUSH(&inst->raw_acc, samples, 0U);

    now = HAL_GetTick();
    dt_ms = now - inst->last_motion_tick;
    if ((dt_ms >= MOTION_SENSOR_UPDATE_INTERVAL_MS) && ADC_ACC_TAKE(&inst->raw_acc, &block))
    {
        process_block(inst, &block, now, dt_ms);
    }

    update_menu(inst);
}

sensor_data_t SENSOR_CONTROLLER_GET_DATA(sensor_controller_t *inst)
{
    return inst->data;
}

void SENSOR_CONTROLLER_SET_CURRENT(sensor_controller_t *inst, int32_t current_mA)
{
    if (inst == NULL)
    {
        return;
    }

    inst->data.current_mA = current_mA;
    inst->data.current_valid = true;
}

void SENSOR_CONTROLLER_UPDATE_SLOW(sensor_controller_t *inst)
{
    if (inst == NULL)
    {
        return;
    }

    TMP_CONTROLLER_UPDATE(&inst->tmp);
    inst->data.mosfet_temperature_mC = TMP_CONTROLLER_GET_TEMPERATURE_MC(&inst->tmp);
    inst->data.mosfet_temperature_valid = TMP_CONTROLLER_IS_VALID(&inst->tmp);
}

int32_t SENSOR_CONTROLLER_GET_RAW_ANGLE_MDEG(const sensor_controller_t *inst)
{
    const angle_sensor_t *a;

    if (inst == NULL)
    {
        return 0;
    }
    a = &inst->motor.angle;
    return angle_sensor_to_rocker(a->last_angle_mdeg - a->zero_offset_mdeg);
}

int32_t SENSOR_CONTROLLER_ANGLE_RAW_X8_TO_MDEG(const sensor_controller_t *inst, int32_t raw_x8)
{
    const angle_sensor_t *a;
    int64_t sensor_mdeg;

    if (inst == NULL)
    {
        return 0;
    }

    a = &inst->motor.angle;
    /* physical = raw * slope >> CAL_FRAC + offset, hier mit 3 zusaetzlichen
     * Nachkommabits und 64 Bit, damit raw_x8 * slope nicht ueberlaeuft. */
    sensor_mdeg = (((int64_t)raw_x8 * a->cal[0].slope) +
                   ((int64_t)1 << (CAL_FRAC + 2U))) >> (CAL_FRAC + 3U);
    sensor_mdeg += a->cal[0].offset;
    sensor_mdeg -= a->zero_offset_mdeg;

    return angle_sensor_to_rocker((int32_t)sensor_mdeg);
}
