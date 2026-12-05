#include "hardware/serial_telemetry.h"

#include <stdio.h>
#include <stddef.h>

#include "common/error_handler.h"

#define SERIAL_TELEMETRY_BAUD_RATE       115200U
#define SERIAL_TELEMETRY_INTERVAL_MS     100U
#define SERIAL_TELEMETRY_TX_TIMEOUT_MS   50U
#define SERIAL_TELEMETRY_LINE_CAPACITY   256U

static UART_HandleTypeDef huart3;
static uint32_t last_transmit_tick;

static void transmit(const uint8_t *data, uint16_t length)
{
    if (HAL_UART_Transmit(&huart3, (uint8_t *)data, length,
                          SERIAL_TELEMETRY_TX_TIMEOUT_MS) != HAL_OK)
    {
        Error_Handler(ERROR_UART_COMMUNICATION);
    }
}

void SERIAL_TELEMETRY_INIT(void)
{
    static const char header[] =
        "time_ms,angle_mdeg,angle_velocity_mdps,current_mA,"
        "pt1000_temperature_cdeg,mosfet_temperature_mC,vbus_mV,"
        "encoder1_position_mdeg,encoder1_rpm,menu_steps,menu_direction,"
        "menu_index_count,overvoltage_irq,angle_valid,current_valid,"
        "pt1000_valid,mosfet_temperature_valid,vbus_valid,encoder1_valid,"
        "menu_encoder_valid,position_setpoint_mdeg,"
        "speed_setpoint_mdps,motion_current_setpoint_mA,current_setpoint_mA\r\n";

    huart3.Instance = USART3;
    huart3.Init.BaudRate = SERIAL_TELEMETRY_BAUD_RATE;
    huart3.Init.WordLength = UART_WORDLENGTH_8B;
    huart3.Init.StopBits = UART_STOPBITS_1;
    huart3.Init.Parity = UART_PARITY_NONE;
    huart3.Init.Mode = UART_MODE_TX_RX;
    huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart3.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart3) != HAL_OK)
    {
        Error_Handler(ERROR_UART_INIT);
        return;
    }

    last_transmit_tick = HAL_GetTick();
    transmit((const uint8_t *)header, (uint16_t)(sizeof(header) - 1U));
}

void SERIAL_TELEMETRY_UPDATE(const sensor_data_t *sensors, const motion_controller_t *motion, const current_controller_t *current)
{
    char line[SERIAL_TELEMETRY_LINE_CAPACITY];
    int length;
    uint32_t now;

    if ((sensors == NULL) || (motion == NULL) || (current == NULL))
    {
        return;
    }

    now = HAL_GetTick();
    if ((uint32_t)(now - last_transmit_tick) < SERIAL_TELEMETRY_INTERVAL_MS)
    {
        return;
    }
    last_transmit_tick = now;

    length = snprintf(
        line,
        sizeof(line),
        "%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%d,%lu,%u,%u,%u,%u,%u,%u,%u,%u,"
        "%ld,%ld,%ld,%ld\r\n",
        (unsigned long)now,
        (long)sensors->angle_mdeg,
        (long)sensors->angle_velocity_mdps,
        (long)sensors->current_mA,
        (long)sensors->pt1000_temperature_cdeg,
        (long)sensors->mosfet_temperature_mC,
        (long)sensors->vbus_mV,
        (long)sensors->encoder1_position_mdeg,
        (long)sensors->encoder1_rpm,
        (long)sensors->menu_steps,
        (int)sensors->menu_direction,
        (unsigned long)sensors->menu_index_count,
        (unsigned int)sensors->ov_irq_flag,
        (unsigned int)sensors->angle_valid,
        (unsigned int)sensors->current_valid,
        (unsigned int)sensors->pt1000_valid,
        (unsigned int)sensors->mosfet_temperature_valid,
        (unsigned int)sensors->vbus_valid,
        (unsigned int)sensors->encoder1_valid,
        (unsigned int)sensors->menu_encoder_valid,
        (long)motion->position_setpoint_mdeg,
        (long)motion->speed_setpoint_mdps,
        (long)motion->current_setpoint_mA,
        (long)current->current_setpoint);

    if ((length < 0) || ((size_t)length >= sizeof(line)))
    {
        Error_Handler(ERROR_UART_COMMUNICATION);
        return;
    }

    transmit((const uint8_t *)line, (uint16_t)length);
}
