/*
 * can_controller.c
 *
 *  Created on: Nov 14, 2026
 *      Author: gustj
 */

/**
 * @file    can_controller.c
 * @brief   Anwendungsschicht ueber dem bxCAN: Telemetrie senden.
 *
 * Der Controller sendet Telemetrie im Main-Loop; CAN-Empfang wird hier nicht
 * verwendet.
 */
#include "controllers/can_controller.h"
#include "common/error_handler.h"
#include "hardware/can_transport.h"

#include <string.h>


/* ========================================================================== */
/* 1. Helfer                                                                  */
/* ========================================================================== */
/* Little-Endian ohne Alignment-Annahme (byteweise). */
static void put_u16(uint8_t *dst, uint16_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void put_i16(uint8_t *dst, int16_t v)
{
    put_u16(dst, (uint16_t)v);
}

static void put_i32(uint8_t *dst, int32_t v)
{
    const uint32_t u = (uint32_t)v;

    dst[0] = (uint8_t)(u & 0xFFu);
    dst[1] = (uint8_t)((u >> 8) & 0xFFu);
    dst[2] = (uint8_t)((u >> 16) & 0xFFu);
    dst[3] = (uint8_t)((u >> 24) & 0xFFu);
}

static int16_t clamp_i16(int32_t v)
{
    if (v > 32767)
    {
        return 32767;
    }
    if (v < -32768)
    {
        return -32768;
    }
    return (int16_t)v;
}

/* ========================================================================== */
/* 2. Telemetrie senden                                                       */
/* ========================================================================== */
static void can_controller_tx(can_controller_t *inst, uint32_t id,
                              const uint8_t *data, uint8_t dlc)
{
    transport_message_type_t type;

    (void)id;
    type = (id == CAN_ID_TELEM_STATUS)
               ? TRANSPORT_MSG_STATUS
               : TRANSPORT_MSG_TELEMETRY;
    if (CAN_TRANSPORT_ENQUEUE(type, data, dlc))
    {
        inst->tx_count++;
    }
}

static void can_controller_send_angle(can_controller_t *inst)
{
    uint8_t d[8];

    put_i32(&d[0], inst->telem.angle_mdeg);
    put_i32(&d[4], inst->telem.velocity_mdps);
    can_controller_tx(inst, CAN_ID_TELEM_ANGLE, d, 8u);
}

static void can_controller_send_measured(can_controller_t *inst)
{
    uint8_t d[8];

    put_i32(&d[0], inst->telem.current_mA);
    put_i16(&d[4], clamp_i16(inst->telem.vbus_mV));
    put_i16(&d[6], clamp_i16(inst->telem.temp_mosfet_mC));
    can_controller_tx(inst, CAN_ID_TELEM_MEASURED, d, 8u);
}

/* Regler-Innengroessen einer Schleife: setpoint (i32), output (i16), error (i16). */
static void can_controller_send_loop(can_controller_t *inst, can_loop_id_t loop, uint32_t id)
{
    uint8_t          d[8];
    const can_loop_t *l;

    if ((uint32_t)loop >= (uint32_t)CAN_LOOP_COUNT)
    {
        return;
    }

    l = &inst->loops[loop];

    put_i32(&d[0], l->setpoint);
    put_i16(&d[4], clamp_i16(l->output));
    put_i16(&d[6], clamp_i16(l->error));
    can_controller_tx(inst, id, d, 8u);
}

static void can_controller_send_status(can_controller_t *inst)
{
    uint8_t         d[5];
    uint8_t fault;
    uint8_t tx_errors;
    uint8_t rx_errors;
    uint8_t bus_error;

    CAN_TRANSPORT_GET_STATUS(&fault, &tx_errors, &rx_errors, &bus_error);

    d[0] = 0u;
    d[1] = fault;
    d[2] = tx_errors;
    d[3] = rx_errors;
    d[4] = bus_error;

    can_controller_tx(inst, CAN_ID_TELEM_STATUS, d, 5u);
}

/* ========================================================================== */
/* 3. Oeffentliche API                                                        */
/* ========================================================================== */
bool CAN_CONTROLLER_INIT(can_controller_t *inst, current_controller_t *current)
{
    if (inst == NULL)
    {
        return false;
    }

    (void)memset(inst, 0, sizeof(*inst));
    inst->telem_rate_ms = CAN_TELEM_RATE_MS_DEFAULT;
    inst->telem_mask    = CAN_TELEM_ALL;
    inst->current       = current;

    if (!CAN_TRANSPORT_INIT())
    {
        return false;
    }

    inst->last_tx_tick = HAL_GetTick();

    return true;
}

void CAN_CONTROLLER_SET_TELEMETRY(can_controller_t *inst, uint32_t rate_ms, uint32_t mask)
{
    if (inst == NULL)
    {
        return;
    }

    inst->telem_rate_ms = rate_ms;
    inst->telem_mask    = mask & CAN_TELEM_ALL;
}

void CAN_CONTROLLER_SEND_TELEMETRY(can_controller_t *inst, uint32_t mask)
{
    if (inst == NULL)
    {
        return;
    }

    if ((mask & CAN_TELEM_ANGLE) != 0u)
    {
        can_controller_send_angle(inst);
    }
    if ((mask & CAN_TELEM_MEASURED) != 0u)
    {
        can_controller_send_measured(inst);
    }
    if ((mask & CAN_TELEM_LOOP_CURRENT) != 0u)
    {
        can_controller_send_loop(inst, CAN_LOOP_CURRENT, CAN_ID_TELEM_LOOP);
    }
    if ((mask & CAN_TELEM_STATUS) != 0u)
    {
        can_controller_send_status(inst);
    }
    if ((mask & CAN_TELEM_LOOP_POSITION) != 0u)
    {
        can_controller_send_loop(inst, CAN_LOOP_POSITION, CAN_ID_TELEM_LOOP_POS);
    }
    if ((mask & CAN_TELEM_LOOP_SPEED) != 0u)
    {
        can_controller_send_loop(inst, CAN_LOOP_SPEED, CAN_ID_TELEM_LOOP_SPEED);
    }
}

void CAN_CONTROLLER_SET_LOOP_STATE(can_controller_t *inst, can_loop_id_t loop,
                                   int32_t output, int32_t error)
{
    if ((inst == NULL) || ((uint32_t)loop >= (uint32_t)CAN_LOOP_COUNT))
    {
        return;
    }

    inst->loops[loop].output = output;
    inst->loops[loop].error  = error;
}

bool CAN_CONTROLLER_READ_MESSAGE(can_controller_t *inst,
                                 transport_message_t *message)
{
    if (inst == NULL)
    {
        return false;
    }
    return CAN_TRANSPORT_READ_MESSAGE(message);
}

void CAN_CONTROLLER_UPDATE(can_controller_t *inst, sensor_controller_t *sensor)
{
    uint32_t   now;
    can_loop_t *cur;

    if (inst == NULL)
    {
        return;
    }

    if (sensor != NULL)
    {
        const sensor_data_t data = SENSOR_CONTROLLER_GET_DATA(sensor);

        inst->telem.angle_mdeg     = data.angle_mdeg;
        inst->telem.velocity_mdps  = data.angle_velocity_mdps;
        inst->telem.current_mA     = data.current_mA;
        inst->telem.vbus_mV        = data.vbus_mV;
        inst->telem.temp_mosfet_mC = data.mosfet_temperature_mC;
    }

    /* Stromschleife: Innengroessen des gebundenen Reglers einspiegeln. */
    if (inst->current != NULL)
    {
        cur = &inst->loops[CAN_LOOP_CURRENT];
        cur->setpoint = inst->current->current_setpoint;
        cur->output   = inst->current->last_output;
        cur->error    = inst->current->last_error;
    }

    /* Periodische Telemetrie; rate_ms == 0 schaltet sie ab. */
    if (inst->telem_rate_ms == 0u)
    {
        return;
    }

    now = HAL_GetTick();
    if ((now - inst->last_tx_tick) >= inst->telem_rate_ms)
    {
        inst->last_tx_tick = now;
        CAN_CONTROLLER_SEND_TELEMETRY(inst, inst->telem_mask);
    }
}

