/*
 * comm_config_service.c
 *
 * Config-Requests aus dem Kommunikationsstack auswerten (Protokoll siehe
 * controllers/comm_config_service.h).
 */
#include "controllers/comm_config_service.h"

#include <stddef.h>

#include "comm/comm.h"
#include "common/runtime_config.h"

#define RESPONSE_HEADER_SIZE  4U   /* op, request_sequence (u16), status */

static int32_t get_i32(const uint8_t *src)
{
    return (int32_t)COMM_GET_U32(src);
}

static bool drive_active(const config_manager_t *manager)
{
    return (manager->bind.supervisor != NULL) && manager->bind.supervisor->drive_active;
}

static void send_response(const comm_config_request_t *request, uint8_t op,
                          uint8_t status, const uint8_t *data, uint16_t length)
{
    uint8_t payload[COMM_FRAME_MAX_PAYLOAD];
    uint16_t i;

    if (length > (COMM_FRAME_MAX_PAYLOAD - RESPONSE_HEADER_SIZE))
    {
        length = 0U;
    }
    payload[0] = op;
    COMM_PUT_U16(&payload[1], request->sequence);
    payload[3] = status;
    for (i = 0U; i < length; i++)
    {
        payload[RESPONSE_HEADER_SIZE + i] = data[i];
    }
    (void)COMM_SEND(COMM_MSG_CONFIG_RESPONSE, payload,
                    (uint16_t)(RESPONSE_HEADER_SIZE + length));
}

static uint8_t set_gains(config_manager_t *manager, const uint8_t *args)
{
    const int32_t kp = get_i32(&args[1]);
    const int32_t ki = get_i32(&args[5]);

    switch (args[0])
    {
    case COMM_CONFIG_LOOP_CURRENT:
        return (uint8_t)CONFIG_SET_CURRENT_GAINS(manager, kp, ki);
    case COMM_CONFIG_LOOP_STIFFNESS:
        return (uint8_t)CONFIG_SET_STIFFNESS_GAINS(manager, kp, ki);
    case COMM_CONFIG_LOOP_DAMPING:
        return (uint8_t)CONFIG_SET_DAMPING_GAINS(manager, kp, ki);
    default:
        return (uint8_t)CONFIG_ERR_PARAM;
    }
}

static uint8_t set_limit(config_manager_t *manager, uint8_t id, int32_t value)
{
    runtime_config_t cfg;
    safety_limits_t *l = &cfg.limits;

    if (CONFIG_GET(manager, &cfg) != CONFIG_OK)
    {
        return (uint8_t)CONFIG_ERR_PARAM;
    }

    switch ((comm_config_limit_id_t)id)
    {
    case COMM_CONFIG_LIMIT_MAX_ABS_CURRENT_MA:         l->max_abs_current_mA = value; break;
    case COMM_CONFIG_LIMIT_MAX_MOSFET_TEMP_MC:         l->max_mosfet_temp_mC = value; break;
    case COMM_CONFIG_LIMIT_MAX_PT1000_TEMP_CDEG:       l->max_pt1000_temp_cdeg = value; break;
    case COMM_CONFIG_LIMIT_MIN_VBUS_MV:                l->min_vbus_mV = value; break;
    case COMM_CONFIG_LIMIT_MAX_VBUS_MV:                l->max_vbus_mV = value; break;
    case COMM_CONFIG_LIMIT_MIN_ANGLE_MDEG:             l->min_angle_mdeg = value; break;
    case COMM_CONFIG_LIMIT_MAX_ANGLE_MDEG:             l->max_angle_mdeg = value; break;
    case COMM_CONFIG_LIMIT_MAX_ABS_VELOCITY_MDPS:      l->max_abs_velocity_mdps = value; break;
    case COMM_CONFIG_LIMIT_LIMIT_CURRENT_MA:           l->limit_current_mA = value; break;
    case COMM_CONFIG_LIMIT_LIMIT_MIN_PROGRESS_MDEG:    l->limit_min_progress_mdeg = value; break;
    case COMM_CONFIG_LIMIT_LIMIT_STALL_TIME_MS:
        if (value < 0) { return (uint8_t)CONFIG_ERR_RANGE; }
        l->limit_stall_time_ms = (uint32_t)value;
        break;
    case COMM_CONFIG_LIMIT_OVERCURRENT_CONFIRM_SAMPLES:
        if ((value < 0) || (value > 0xFFFF)) { return (uint8_t)CONFIG_ERR_RANGE; }
        l->overcurrent_confirm_samples = (uint16_t)value;
        break;
    case COMM_CONFIG_LIMIT_MOTION_CONFIRM_SAMPLES:
        if ((value < 0) || (value > 0xFFFF)) { return (uint8_t)CONFIG_ERR_RANGE; }
        l->motion_confirm_samples = (uint16_t)value;
        break;
    case COMM_CONFIG_LIMIT_ANGLE_SOURCE:
        if ((value < 0) || (value > 0xFF)) { return (uint8_t)CONFIG_ERR_RANGE; }
        l->angle_source = (uint8_t)value;
        break;
    case COMM_CONFIG_LIMIT_REQUIRE_VALID_FLAGS:
        if ((value < 0) || (value > 0xFF)) { return (uint8_t)CONFIG_ERR_RANGE; }
        l->require_valid_flags = (uint8_t)value;
        break;
    default:
        return (uint8_t)CONFIG_ERR_PARAM;
    }

    /* Validierung des gesamten Satzes macht der Config-Manager. */
    return (uint8_t)CONFIG_SET_SAFETY_LIMITS(manager, l);
}

static void send_all(config_manager_t *manager, const comm_config_request_t *request)
{
    uint8_t data[1U + RUNTIME_CONFIG_SERIALIZED_SIZE];
    runtime_config_t cfg;
    config_status_t status = CONFIG_GET(manager, &cfg);

    if (status != CONFIG_OK)
    {
        send_response(request, COMM_CONFIG_OP_GET_ALL, (uint8_t)status, NULL, 0U);
        return;
    }

    data[0] = (uint8_t)((CONFIG_IS_DIRTY(manager) ? 0x01U : 0U) |
                        (manager->loaded_from_storage ? 0x02U : 0U) |
                        (CONFIG_MANAGER_MOTOR_RELEASE_ALLOWED(manager) ? 0x04U : 0U));
    RUNTIME_CONFIG_SERIALIZE(&cfg, &data[1]);
    send_response(request, COMM_CONFIG_OP_GET_ALL, (uint8_t)CONFIG_OK,
                  data, (uint16_t)sizeof(data));
}

/* Erwartete Argumentlaenge (ohne op-Byte); -1 = unbekannte Operation. */
static int32_t expected_args(uint8_t op)
{
    switch (op)
    {
    case COMM_CONFIG_OP_GET_ALL:
    case COMM_CONFIG_OP_SAVE:
    case COMM_CONFIG_OP_RESET_DEFAULTS:
    case COMM_CONFIG_OP_ACCEPT_DEFAULTS:
        return 0;
    case COMM_CONFIG_OP_SET_GAINS:
    case COMM_CONFIG_OP_SET_CALIBRATION:
        return 9;
    case COMM_CONFIG_OP_SET_LIMIT:
        return 5;
    case COMM_CONFIG_OP_SET_STREAMING:
        return 1;
    case COMM_CONFIG_OP_SET_ZERO_ANGLE:
        return 4;
    default:
        return -1;
    }
}

static void handle_request(config_manager_t *manager, const comm_config_request_t *request)
{
    const uint8_t op = (request->length > 0U) ? request->payload[0] : 0U;
    const uint8_t *args = &request->payload[1];
    const int32_t expected = expected_args(op);
    uint8_t status;

    if (expected < 0)
    {
        send_response(request, op, COMM_CONFIG_STATUS_UNKNOWN_OP, NULL, 0U);
        return;
    }
    if ((int32_t)request->length != (expected + 1))
    {
        send_response(request, op, COMM_CONFIG_STATUS_BAD_LENGTH, NULL, 0U);
        return;
    }
    if (op == COMM_CONFIG_OP_SET_STREAMING)
    {
        COMM_SET_STREAMING(args[0] != 0U);
        send_response(request, op, (uint8_t)CONFIG_OK, NULL, 0U);
        return;
    }
    if (manager == NULL)
    {
        send_response(request, op, COMM_CONFIG_STATUS_NO_MANAGER, NULL, 0U);
        return;
    }

    switch (op)
    {
    case COMM_CONFIG_OP_GET_ALL:
        send_all(manager, request);
        return;
    case COMM_CONFIG_OP_SET_GAINS:
        status = set_gains(manager, args);
        break;
    case COMM_CONFIG_OP_SET_CALIBRATION:
        status = (uint8_t)CONFIG_SET_CALIBRATION(manager, (calibration_id_t)args[0],
                                                 get_i32(&args[1]), get_i32(&args[5]));
        break;
    case COMM_CONFIG_OP_SET_LIMIT:
        status = set_limit(manager, args[0], get_i32(&args[1]));
        break;
    case COMM_CONFIG_OP_SET_ZERO_ANGLE:
        status = (uint8_t)CONFIG_SET_ZERO_ANGLE(manager, get_i32(&args[0]));
        break;
    case COMM_CONFIG_OP_SAVE:
        /* Blockierender EEPROM-Zugriff: nie bei laufendem Antrieb. */
        status = drive_active(manager) ? (uint8_t)CONFIG_ERR_DRIVE_ACTIVE
                                       : (uint8_t)CONFIG_SAVE(manager);
        break;
    case COMM_CONFIG_OP_RESET_DEFAULTS:
        status = (uint8_t)CONFIG_RESET_TO_DEFAULTS(manager);
        break;
    case COMM_CONFIG_OP_ACCEPT_DEFAULTS:
        CONFIG_MANAGER_ACCEPT_DEFAULTS(manager);
        status = (uint8_t)CONFIG_OK;
        break;
    default:
        status = COMM_CONFIG_STATUS_UNKNOWN_OP;
        break;
    }
    send_response(request, op, status, NULL, 0U);
}

void COMM_CONFIG_SERVICE_PROCESS(config_manager_t *manager)
{
    comm_config_request_t request;

    while (COMM_READ_CONFIG_REQUEST(&request))
    {
        handle_request(manager, &request);
    }
}
