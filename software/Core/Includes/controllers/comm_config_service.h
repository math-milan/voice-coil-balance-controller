#ifndef COMM_CONFIG_SERVICE_H_
#define COMM_CONFIG_SERVICE_H_

/*
 * comm_config_service.h
 *
 * Bindeglied zwischen Kommunikationsstack (comm/comm.h) und Config-Manager:
 * wertet COMM_MSG_CONFIG_REQUEST-Nachrichten aus, schreibt neue Werte
 * ausschliesslich ueber die typisierten CONFIG_SET_*-Funktionen (Validierung
 * und Sicherheitsregeln bleiben im Config-Manager) und beantwortet jeden
 * Request mit genau einer COMM_MSG_CONFIG_RESPONSE.
 *
 * Kanalunabhaengig: funktioniert unveraendert ueber UART und CAN.
 *
 * Request-Nutzlast (Little-Endian):
 *   u8 op, danach op-abhaengige Argumente
 *
 *   op   Name             Argumente                         Antwortdaten
 *   0x01 GET_ALL          -                                 u8 flags, runtime_config (serialisiert)
 *   0x10 SET_GAINS        u8 loop, i32 kp_q16, i32 ki_q16   -
 *   0x11 SET_CALIBRATION  u8 cal_id, i32 slope_q12, i32 off -
 *   0x12 SET_LIMIT        u8 limit_id, i32 value            -
 *   0x13 SET_STREAMING    u8 on                             -
 *   0x14 SET_ZERO_ANGLE   i32 zero_angle_mdeg (absolut)     -
 *   0x20 SAVE             -                                 -
 *   0x21 RESET_DEFAULTS   -                                 -
 *   0x22 ACCEPT_DEFAULTS  -                                 -
 *
 * Response-Nutzlast:
 *   u8 op, u16 request_sequence, u8 status, Daten...
 *   status: config_status_t (0 = OK) oder COMM_CONFIG_STATUS_*.
 *
 * GET_ALL-flags: Bit0 dirty, Bit1 aus EEPROM geladen, Bit2 Motorfreigabe erlaubt.
 * runtime_config: RUNTIME_CONFIG_SERIALIZE-Format (common/runtime_config.h).
 * Ab Format 3 sind die Winkelgrenzen (SET_LIMIT MIN/MAX_ANGLE) relativ zum
 * Nullpunkt (SET_ZERO_ANGLE); SET_ZERO_ANGLE wird wie SET_LIMIT bei aktivem
 * Antrieb abgelehnt und erst mit SAVE persistent.
 *
 * SAVE schreibt blockierend ins EEPROM und wird deshalb bei aktivem Antrieb
 * mit CONFIG_ERR_DRIVE_ACTIVE abgelehnt.
 */

#include <stdbool.h>
#include <stdint.h>

#include "controllers/config_manager.h"

#define COMM_CONFIG_OP_GET_ALL          0x01U
#define COMM_CONFIG_OP_SET_GAINS        0x10U
#define COMM_CONFIG_OP_SET_CALIBRATION  0x11U
#define COMM_CONFIG_OP_SET_LIMIT        0x12U
#define COMM_CONFIG_OP_SET_STREAMING    0x13U
#define COMM_CONFIG_OP_SET_ZERO_ANGLE   0x14U
#define COMM_CONFIG_OP_SAVE             0x20U
#define COMM_CONFIG_OP_RESET_DEFAULTS   0x21U
#define COMM_CONFIG_OP_ACCEPT_DEFAULTS  0x22U

/* Zusaetzliche Statuscodes (ausserhalb config_status_t). */
#define COMM_CONFIG_STATUS_UNKNOWN_OP   0x80U
#define COMM_CONFIG_STATUS_BAD_LENGTH   0x81U
#define COMM_CONFIG_STATUS_NO_MANAGER   0x82U

/* SET_GAINS: loop */
#define COMM_CONFIG_LOOP_CURRENT        0U
#define COMM_CONFIG_LOOP_STIFFNESS      1U  /* Kp_i [mA/mdeg] Q16 (Formatversion 2) */
#define COMM_CONFIG_LOOP_DAMPING        2U  /* Kd [mA/mdps] Q16 */

/* SET_LIMIT: limit_id = Feld in safety_limits_t (Reihenfolge der Deklaration). */
typedef enum
{
    COMM_CONFIG_LIMIT_MAX_ABS_CURRENT_MA = 0,
    COMM_CONFIG_LIMIT_MAX_MOSFET_TEMP_MC,
    COMM_CONFIG_LIMIT_MAX_PT1000_TEMP_CDEG,
    COMM_CONFIG_LIMIT_MIN_VBUS_MV,
    COMM_CONFIG_LIMIT_MAX_VBUS_MV,
    COMM_CONFIG_LIMIT_MIN_ANGLE_MDEG,
    COMM_CONFIG_LIMIT_MAX_ANGLE_MDEG,
    COMM_CONFIG_LIMIT_MAX_ABS_VELOCITY_MDPS,
    COMM_CONFIG_LIMIT_LIMIT_CURRENT_MA,
    COMM_CONFIG_LIMIT_LIMIT_MIN_PROGRESS_MDEG,
    COMM_CONFIG_LIMIT_LIMIT_STALL_TIME_MS,
    COMM_CONFIG_LIMIT_OVERCURRENT_CONFIRM_SAMPLES,
    COMM_CONFIG_LIMIT_MOTION_CONFIRM_SAMPLES,
    COMM_CONFIG_LIMIT_ANGLE_SOURCE,
    COMM_CONFIG_LIMIT_REQUIRE_VALID_FLAGS,
    COMM_CONFIG_LIMIT_COUNT
} comm_config_limit_id_t;

/* Bearbeitet alle anstehenden Config-Requests und sendet die Antworten.
 * manager darf NULL sein (Applikation ohne Config-Manager): dann wird nur
 * SET_STREAMING ausgefuehrt, alles andere mit NO_MANAGER beantwortet.
 * Zyklisch aus dem Vordergrund aufrufen, nie aus einer ISR. */
void COMM_CONFIG_SERVICE_PROCESS(config_manager_t *manager);

#endif /* COMM_CONFIG_SERVICE_H_ */
