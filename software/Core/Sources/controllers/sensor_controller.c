/*
 * sensor_controller.c
 *
 * Buendelt die Einzelsensoren (Winkelgeber, PT1000, VBUS, TMP102, Motor-Encoder
 * und Menue-Geber) hinter einer gemeinsamen Schnittstelle.
 * SENSOR_CONTROLLER_UPDATE() uebernimmt fertige ADC-DMA-Werte und aktualisiert
 * die Sensoren sowie das gemeinsame sensor_data_t im Vordergrund.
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

/*
 * ---------------------------------------------------------------------
 * I2C-Adresse des TMP102  --  HIER ANPASSEN
 * ---------------------------------------------------------------------
 * Abhaengig von der Beschaltung des ADD0-Pins (siehe hardware/tmp102.h).
 */
#define TMP102_I2C_ADDR7    TMP102_ADDR_ADD0_GND

/*
 * ---------------------------------------------------------------------
 * TMP102-Aktualisierungsintervall  --  HIER ANPASSEN
 * ---------------------------------------------------------------------
 * Der TMP102 wird ueber den (blockierenden) I2C-Bus gelesen und konvertiert
 * per Default mit 4 Hz. Er wird daher hoechstens alle
 * TMP102_UPDATE_INTERVAL_MS gelesen, damit ein schnell aufgerufener
 * SENSOR_CONTROLLER_UPDATE() nicht durch I2C-Transfers blockiert wird.
 * Muss zur Konvertierungsrate (Tmp102_Config_t::conv_rate) passen.
 */
#define TMP102_UPDATE_INTERVAL_MS   250U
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

void SENSOR_CONTROLLER_INIT(sensor_controller_t *inst, I2C_HandleTypeDef *hi2c)
{
    const Tmp102_Config_t tmp102_config = TMP102_CONFIG_DEFAULT;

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

    inst->last_motion_tick = HAL_GetTick();
    inst->last_tmp102_tick = inst->last_motion_tick - TMP102_UPDATE_INTERVAL_MS;

    if (Tmp102_Init(&inst->tmp102, hi2c, TMP102_I2C_ADDR7, &tmp102_config) != TMP102_OK)
    {
        Error_Handler(ERROR_TMP102_INIT);
    }
}

void SENSOR_CONTROLLER_UPDATE(sensor_controller_t *inst)
{
    uint16_t samples[ADC_REG_COUNT];

    if ((inst == NULL) || (adc_regular_ready == 0U))
    {
        return;
    }

    samples[ADC_REG_BUS_VOLTAGE] = adc_regular[ADC_REG_BUS_VOLTAGE];
    samples[ADC_REG_PT1000] = adc_regular[ADC_REG_PT1000];
    samples[ADC_REG_ANALOG_A] = adc_regular[ADC_REG_ANALOG_A];
    samples[ADC_REG_ANALOG_B] = adc_regular[ADC_REG_ANALOG_B];
    adc_regular_ready = 0U;

    SENSOR_CONTROLLER_UPDATE_RAW(inst, samples[ADC_REG_ANALOG_A], samples[ADC_REG_ANALOG_B], samples[ADC_REG_PT1000], samples[ADC_REG_BUS_VOLTAGE]);
}

void SENSOR_CONTROLLER_UPDATE_RAW(sensor_controller_t *inst, uint16_t adc_angle_a, uint16_t adc_angle_b, uint16_t adc_pt1000, uint16_t adc_vbus)
{
    if (inst == NULL)
    {
        return;
    }

    uint32_t now = HAL_GetTick();
    uint32_t dt_ms;
    int16_t tmp102_lsb = 0;

    /* Encoder and motion-control samples share a 10 ms time base. */
    dt_ms = now - inst->last_motion_tick;
    if (dt_ms >= MOTION_SENSOR_UPDATE_INTERVAL_MS)
    {
        inst->last_motion_tick = now;

        /* Winkelgeber: Winkel und Winkelgeschwindigkeit aus den ADC-Rohwerten. */
        MOTOR_SENSORS_UPDATE_ANGLE(&inst->motor, adc_angle_a, adc_angle_b, dt_ms);
        inst->data.angle_mdeg = angle_sensor_to_rocker(
            MOTOR_SENSORS_GET_ANGLE(&inst->motor));
        inst->data.angle_velocity_mdps = angle_sensor_to_rocker(
            MOTOR_SENSORS_GET_ANGLE_VELOCITY(&inst->motor));
        inst->data.angle_valid         = true;

        /* Motor-Encoder (TIM2): Position und Drehzahl. */
        MOTOR_SENSORS_UPDATE_ENCODER(&inst->motor, Encoder_GetCount(&htim2), dt_ms);
        inst->data.encoder1_position_mdeg = MOTOR_SENSORS_GET_POSITION(&inst->motor);
        inst->data.encoder1_rpm           = MOTOR_SENSORS_GET_RPM(&inst->motor);
        inst->data.encoder1_valid         = inst->motor.encoder.valid;
    }

    /* Menue-Geber (TIM3): Schritte und Richtung. Der Z-Index laeuft ueber EXTI. */
    MENU_ENCODER_UPDATE(&inst->menu, Encoder_GetCount(&htim3));
    inst->data.menu_steps         = MENU_ENCODER_GET_STEPS(&inst->menu);
    inst->data.menu_direction     = MENU_ENCODER_GET_DIRECTION(&inst->menu);
    inst->data.menu_index_count   = inst->menu.index_count;
    inst->data.menu_encoder_valid = inst->menu.valid;

    PT1000_SENSOR_UPDATE(&inst->pt1000, adc_pt1000);
    inst->pt1000.valid = true;
    inst->data.pt1000_temperature_cdeg = PT1000_SENSOR_GET_TEMPERATURE(&inst->pt1000);
    inst->data.pt1000_valid = true;

    VBUS_SENSOR_UPDATE(&inst->vbus, adc_vbus);
    inst->vbus.valid = true;
    inst->data.vbus_mV = VBUS_SENSOR_GET_VOLTAGE(&inst->vbus);
    inst->data.vbus_valid = true;

    /* Digitaler Sensor: nur im Intervall lesen, da der I2C-Zugriff blockiert. */
    if ((now - inst->last_tmp102_tick) >= TMP102_UPDATE_INTERVAL_MS)
    {
        inst->last_tmp102_tick = now;

        if (Tmp102_ReadTemperatureRaw(&inst->tmp102, &tmp102_lsb) == TMP102_OK)
        {
            inst->data.mosfet_temperature_mC = Tmp102_LsbToMilliCelsius(tmp102_lsb);
            inst->data.mosfet_temperature_valid = true;
        }
        else
        {
            /* Alter Wert bleibt erhalten, wird aber als ungueltig markiert. */
            inst->data.mosfet_temperature_valid = false;
        }
    }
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
