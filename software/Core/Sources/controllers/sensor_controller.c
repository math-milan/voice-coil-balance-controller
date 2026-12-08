/*
 * sensor_controller.c
 *
 * Buendelt die Einzelsensoren (Winkelgeber, PT1000, VBUS, Motor-Encoder
 * und Menue-Geber) hinter einer gemeinsamen Schnittstelle.
 *
 * Zwei Pfade (docs/arbeitspaket-bandbreite-5x-code.md, C3):
 *   Regelpfad   SENSOR_CONTROLLER_MOTION_UPDATE() im Motion-ISR (1 kHz): holt den
 *               fertigen ADC-Block (genau ADC_SAMPLES_PER_MOTION Samples) ab und
 *               liefert nur den kalibrierten Rohwinkel (kein Filter).
 *   Monitorpfad SENSOR_CONTROLLER_UPDATE() im Vordergrund (100 Hz): verarbeitet
 *               MONITOR_DECIMATION Regelpfad-Bloecke mit der bisherigen Kette
 *               (Winkel-IIR, LS-Ableitung, PT1, PT1000, VBUS, Encoder).
 * Filterkette: docs/sensor-filter-chain.md, Parameter: sensor_filter_config.h.
 */

#include "controllers/sensor_controller.h"
#include "hardware/gpio_pins.h"
#include "common/error_handler.h"
#include "hardware/adc_acquisition.h"
#include "hardware/encoder.h"
#include "common/calibration_config.h"

#include <stddef.h>
#include <stdint.h>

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

static int32_t angle_sensor_to_rocker(int32_t sensor_value)
{
    if (ANGLE_SENSOR_TYPE == ANGLE_SENSOR_ANALOG)
    {
        return (int32_t)(((int64_t)sensor_value * ANGLE_SENSOR_GEAR_RATIO_DENOMINATOR) /
                         ANGLE_SENSOR_GEAR_RATIO_NUMERATOR);
    }

    return sensor_value;
}

/* Momentanes Gewicht [mg] aus Strom [mA] und Wippenwinkel relativ zum
 * Nullpunkt [mdeg] (phi = 0 in der Waagerechten). */
static int32_t weight_model_mg(int32_t current_mA, int32_t angle_mdeg)
{
    const float i_a = (float)(WEIGHT_MODEL_CURRENT_SIGN * current_mA) * 0.001f;
    const float phi_rad = (float)angle_mdeg * (3.14159265f / 180000.0f);
    const float m = (((WEIGHT_MODEL_K0 + WEIGHT_MODEL_K_PHI * phi_rad) * i_a * WEIGHT_MODEL_L_COIL) +
                     (WEIGHT_MODEL_M_ROCKER * WEIGHT_MODEL_G * WEIGHT_MODEL_L_COIL)) /
                    (WEIGHT_MODEL_G * WEIGHT_MODEL_L_LOAD);
    const float mg = m * WEIGHT_MODEL_TO_MG;

    if (mg >= 2.0e9f)
    {
        return INT32_MAX;
    }
    if (mg <= -2.0e9f)
    {
        return INT32_MIN;
    }
    return (int32_t)((mg >= 0.0f) ? (mg + 0.5f) : (mg - 0.5f));
}

static void weight_ma_reset(sensor_controller_t *inst)
{
    inst->weight_ma_sum = 0;
    inst->weight_ma_index = 0U;
    inst->weight_ma_count = 0U;
    inst->data.weight_mg = 0;
    inst->data.weight_valid = false;
}

/* Gleitender Mittelwert ueber SENSOR_FILTER_WEIGHT_MA_LEN Samples (Ringpuffer
 * mit laufender Summe). Bis das Fenster voll ist, wird ueber die vorhandenen
 * Samples gemittelt, der Wert gilt aber noch nicht als gueltig. */
static void weight_ma_update(sensor_controller_t *inst, int32_t sample_mg)
{
    if (inst->weight_ma_count < SENSOR_FILTER_WEIGHT_MA_LEN)
    {
        inst->weight_ma_count++;
    }
    else
    {
        inst->weight_ma_sum -= inst->weight_ma_buf[inst->weight_ma_index];
    }

    inst->weight_ma_buf[inst->weight_ma_index] = sample_mg;
    inst->weight_ma_sum += sample_mg;
    inst->weight_ma_index++;
    if (inst->weight_ma_index >= SENSOR_FILTER_WEIGHT_MA_LEN)
    {
        inst->weight_ma_index = 0U;
    }

    inst->data.weight_mg = (int32_t)(inst->weight_ma_sum / (int64_t)inst->weight_ma_count);
    inst->data.weight_valid = (inst->weight_ma_count >= SENSOR_FILTER_WEIGHT_MA_LEN);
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
    weight_ma_reset(inst);
    inst->weight_zero_angle_mdeg = CAL_ZERO_ANGLE_MDEG;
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
    inst->data.motion_blocks_skipped = 0U;
    inst->data.motion_sample_sequence = 0U;
    inst->data.monitor_sample_sequence = 0U;
    inst->data.monitor_sample_timestamp = adc_regular_timestamp;
    inst->data.angle_raw_valid = false;

    inst->motion_blocks_taken = adc_regular_acc.blocks_completed;
    inst->last_adc_block_timestamp = 0U;
    inst->adc_block_started = false;
    ADC_ACC_CLEAR_BLOCK(&inst->monitor_acc);
    inst->monitor_acc_blocks = 0U;
    inst->monitor_block_seq = 0U;
    inst->monitor_block_taken_seq = 0U;
    ADC_ACC_INIT(&inst->raw_acc, 0U, ADC_SAMPLES_PER_MOTION);
    inst->raw_blocks_taken = 0U;

    /* TMP102: nur Handle anlegen, Konfiguration laeuft asynchron in UPDATE_SLOW. */
    return TMP_CONTROLLER_INIT(&inst->tmp, hi2c);
}

/* Monitorpfad (Vordergrund, MONITOR_FS_HZ): verarbeitet einen dezimierten
 * Block (Summe von MONITOR_DECIMATION Regelpfad-Bloecken). */
static void process_monitor_block(sensor_controller_t *inst, const adc_acc_block_t *block)
{
    const int32_t a_x8 = ADC_ACC_MEAN_X8(block, ADC_REG_ANALOG_A);
    const int32_t b_x8 = ADC_ACC_MEAN_X8(block, ADC_REG_ANALOG_B);
    const int32_t round_x8 = (int32_t)1 << (ADC_ACC_MEAN_FRAC - 1U);
    const uint16_t pt1000 = (uint16_t)((ADC_ACC_MEAN_X8(block, ADC_REG_PT1000) + round_x8) >>
                                       ADC_ACC_MEAN_FRAC);
    const uint16_t vbus = (uint16_t)((ADC_ACC_MEAN_X8(block, ADC_REG_BUS_VOLTAGE) + round_x8) >>
                                     ADC_ACC_MEAN_FRAC);

    /* Winkelgeber: gefilterter Winkel und Winkelgeschwindigkeit; feste
     * Abtastzeit, weil jeder Block genau MONITOR_DECIMATION * ADC_SAMPLES_PER_MOTION
     * Samples enthaelt (C1). */
    MOTOR_SENSORS_UPDATE_ANGLE_X8(&inst->motor, a_x8, b_x8, MONITOR_TS_US);
    inst->data.angle_mdeg = angle_sensor_to_rocker(
        MOTOR_SENSORS_GET_ANGLE(&inst->motor));
    inst->data.angle_velocity_mdps = angle_sensor_to_rocker(
        MOTOR_SENSORS_GET_ANGLE_VELOCITY(&inst->motor));
    inst->data.angle_valid         = true;

    /* Gewicht aus Strom und Winkel (Monitorpfad) mit gleitendem Mittelwert;
     * ohne gueltigen Strom wird das Fenster verworfen. */
    if (inst->data.current_valid)
    {
        weight_ma_update(inst, weight_model_mg(inst->data.current_mA,
                                               inst->data.angle_mdeg - inst->weight_zero_angle_mdeg));
    }
    else if (inst->weight_ma_count != 0U)
    {
        weight_ma_reset(inst);
    }

    /* Motor-Encoder (TIM2): Position und Drehzahl. */
    MOTOR_SENSORS_UPDATE_ENCODER(&inst->motor, Encoder_GetCount(&htim2), MONITOR_TS_MS);
    inst->data.encoder1_position_mdeg = MOTOR_SENSORS_GET_POSITION(&inst->motor);
    inst->data.encoder1_rpm           = MOTOR_SENSORS_GET_RPM(&inst->motor);
    inst->data.encoder1_valid         = inst->motor.encoder.valid;

    PT1000_SENSOR_UPDATE(&inst->pt1000, pt1000);
    inst->pt1000.valid = true;
    inst->data.pt1000_temperature_cdeg = PT1000_SENSOR_GET_TEMPERATURE(&inst->pt1000);
    inst->data.pt1000_valid = true;

    VBUS_SENSOR_UPDATE(&inst->vbus, vbus);
    inst->vbus.valid = true;
    inst->data.vbus_mV = VBUS_SENSOR_GET_VOLTAGE(&inst->vbus);
    inst->data.vbus_valid = true;

    inst->data.monitor_sample_timestamp = block->last_timestamp;
    inst->data.monitor_sample_sequence++;
}

/* Regelpfad (Motion-ISR, MOTION_FS_HZ): nur Blockmittel -> Kalibrierung ->
 * Rohwinkel; dazu die Bloecke fuer den Monitorpfad sammeln. */
static void process_motion_block(sensor_controller_t *inst, const adc_acc_block_t *block)
{
    const int32_t a_x8 = ADC_ACC_MEAN_X8(block, ADC_REG_ANALOG_A);
    const int32_t b_x8 = ADC_ACC_MEAN_X8(block, ADC_REG_ANALOG_B);

    inst->data.angle_raw_mdeg = angle_sensor_to_rocker(
        MOTOR_SENSORS_RAW_ANGLE_X8(&inst->motor, a_x8, b_x8));
    inst->data.angle_raw_valid = inst->motor.angle.cal[0].valid;
    inst->data.adc_sample_sequence = block->last_sequence;
    inst->data.adc_sample_timestamp = block->last_timestamp;

    ADC_ACC_ADD_BLOCK(&inst->monitor_acc, block);
    inst->monitor_acc_blocks++;
    if (inst->monitor_acc_blocks >= MONITOR_DECIMATION)
    {
        /* Seqlock-Schreiber: der Vordergrund unterbricht die ISR nicht, liest
         * aber evtl. gerade; ungerade Sequenz = wird geschrieben. */
        inst->monitor_block_seq++;
        __asm__ volatile ("" ::: "memory");
        inst->monitor_block.sum[0] = inst->monitor_acc.sum[0];
        inst->monitor_block.sum[1] = inst->monitor_acc.sum[1];
        inst->monitor_block.sum[2] = inst->monitor_acc.sum[2];
        inst->monitor_block.sum[3] = inst->monitor_acc.sum[3];
        inst->monitor_block.count = inst->monitor_acc.count;
        inst->monitor_block.last_sequence = inst->monitor_acc.last_sequence;
        inst->monitor_block.last_timestamp = inst->monitor_acc.last_timestamp;
        __asm__ volatile ("" ::: "memory");
        inst->monitor_block_seq++;

        ADC_ACC_CLEAR_BLOCK(&inst->monitor_acc);
        inst->monitor_acc_blocks = 0U;
    }

    inst->data.motion_sample_sequence++;
}

/* Seqlock-Leser (Vordergrund): true bei neuem Monitor-Block. */
static bool take_monitor_block(sensor_controller_t *inst, adc_acc_block_t *out)
{
    uint32_t seq;
    uint32_t i;

    do
    {
        seq = inst->monitor_block_seq;
        if (((seq & 1U) == 0U) && (seq == inst->monitor_block_taken_seq))
        {
            return false;
        }
        __asm__ volatile ("" ::: "memory");
        for (i = 0U; i < ADC_ACC_CHANNELS; i++)
        {
            out->sum[i] = inst->monitor_block.sum[i];
        }
        out->count = inst->monitor_block.count;
        out->last_sequence = inst->monitor_block.last_sequence;
        out->last_timestamp = inst->monitor_block.last_timestamp;
        __asm__ volatile ("" ::: "memory");
    } while (((seq & 1U) != 0U) || (seq != inst->monitor_block_seq));

    inst->monitor_block_taken_seq = seq;
    return true;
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

bool SENSOR_CONTROLLER_MOTION_UPDATE(sensor_controller_t *inst)
{
    adc_acc_block_t block;
    uint32_t skipped = 0U;

    if ((inst == NULL) ||
        !ADC_ACC_TAKE_COMPLETED(&adc_regular_acc, &block, &inst->motion_blocks_taken, &skipped))
    {
        return false;
    }

    /* Verlust unabhaengig vom Sequenzzaehler pruefen: erwartete Anzahl aus
     * dem DWT-Zeitabstand zum Vorgaengerblock. Der erste Block nach dem
     * Start dient nur als Referenz; ein uebersprungener Block ist kein
     * ADC-Verlust, sondern ein verpasster Motion-Takt. */
    if (inst->adc_block_started)
    {
        const uint32_t missed = ADC_ACC_MISSED(inst->last_adc_block_timestamp, &block,
                                               ADC_REGULAR_CYCLES_PER_SAMPLE);
        const uint32_t skipped_samples = skipped * ADC_SAMPLES_PER_MOTION;

        inst->data.motion_blocks_skipped += skipped;
        if (missed > skipped_samples)
        {
            inst->data.adc_samples_missed += missed - skipped_samples;
        }
    }
    inst->adc_block_started = true;
    inst->last_adc_block_timestamp = block.last_timestamp;

    process_motion_block(inst, &block);
    return true;
}

void SENSOR_CONTROLLER_UPDATE(sensor_controller_t *inst)
{
    adc_acc_block_t block;

    if (inst == NULL)
    {
        return;
    }

    adc_regular_ready = 0U;
    if (take_monitor_block(inst, &block))
    {
        process_monitor_block(inst, &block);
    }

    update_menu(inst);
}

void SENSOR_CONTROLLER_UPDATE_RAW(sensor_controller_t *inst, uint16_t adc_angle_a, uint16_t adc_angle_b, uint16_t adc_pt1000, uint16_t adc_vbus)
{
    uint16_t samples[ADC_REG_COUNT];
    adc_acc_block_t block;

    if (inst == NULL)
    {
        return;
    }

    /* Gleiche Kette wie im Betrieb: Einzelwerte aufaddieren, je
     * ADC_SAMPLES_PER_MOTION ein Regelpfad-Sample, daraus der Monitorpfad. */
    samples[ADC_REG_BUS_VOLTAGE] = adc_vbus;
    samples[ADC_REG_PT1000]      = adc_pt1000;
    samples[ADC_REG_ANALOG_A]    = adc_angle_a;
    samples[ADC_REG_ANALOG_B]    = adc_angle_b;
    if (ADC_ACC_PUSH(&inst->raw_acc, samples, inst->raw_acc.sequence * ADC_REGULAR_CYCLES_PER_SAMPLE) &&
        ADC_ACC_TAKE_COMPLETED(&inst->raw_acc, &block, &inst->raw_blocks_taken, NULL))
    {
        process_motion_block(inst, &block);
        if (take_monitor_block(inst, &block))
        {
            process_monitor_block(inst, &block);
        }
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

void SENSOR_CONTROLLER_SET_ZERO_ANGLE(sensor_controller_t *inst, int32_t zero_angle_mdeg)
{
    if (inst != NULL)
    {
        inst->weight_zero_angle_mdeg = zero_angle_mdeg;
    }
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
    if (inst == NULL)
    {
        return 0;
    }
    return inst->data.angle_raw_mdeg;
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
