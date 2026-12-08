#ifndef COMM_H_
#define COMM_H_

/*
 * comm.h
 *
 * Kommunikationsstack - einzige Schnittstelle fuer die Application.
 * Die Aufrufe sind fuer UART und CAN identisch; der Kanal wird zur
 * Compile-Zeit ueber COMM_INTERFACE in comm/comm_config.h gewaehlt.
 *
 * Schichten:
 *   comm.c              Nachrichten: Telemetrie, Text, Kommandos, Config
 *   comm_frame.c        Rahmen (Magic, Version, Typ, Sequenz, Laenge, CRC16)
 *   comm_link_uart.c |  Bytestrom ueber USART3
 *   comm_link_can.c     Bytestrom ueber CAN1
 *
 * Senderichtung (MCU -> PC):
 *   COMM_MSG_TELEMETRY       CSV-Zeile, Spalten siehe COMM_TELEMETRY_HEADER
 *   COMM_MSG_STEP_RESPONSE   Text (Kommandoantworten, Messdaten)
 *   COMM_MSG_CONFIG_RESPONSE binaer (controllers/comm_config_service.h)
 *
 * Empfangsrichtung (PC -> MCU):
 *   COMM_MSG_COMMAND         Textkommando, eine Zeile je Rahmen
 *   COMM_MSG_CONFIG_REQUEST  binaer (controllers/comm_config_service.h)
 *   UART zusaetzlich: ungerahmte ASCII-Zeilen (Terminal), CR/LF-terminiert
 *
 * Alle Funktionen nur aus dem Vordergrund aufrufen, nie aus einer ISR.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "config/comm_config.h"
#include "comm/comm_frame.h"
#include "controllers/current_controller.h"
#include "controllers/motion_controller.h"
#include "controllers/sensor_controller.h"
#include "controllers/supervisor_controller.h"

/* Groesster angenommener Config-Request; laengere werden verworfen. */
#define COMM_CONFIG_REQUEST_MAX_PAYLOAD  32U

/* Ein empfangener Config-Request (Nutzlast eines COMM_MSG_CONFIG_REQUEST). */
typedef struct
{
    uint16_t sequence;                       /* Sequenz des Request-Rahmens */
    uint16_t length;
    uint8_t  payload[COMM_CONFIG_REQUEST_MAX_PAYLOAD];
} comm_config_request_t;

typedef struct
{
    uint32_t tx_dropped;        /* Nachrichten, die nicht in den TX-Ring passten */
    uint32_t rx_crc_errors;
    uint32_t rx_overflows;      /* Bytes (Link) + Nachrichten (Warteschlangen) */
    uint32_t rx_unknown;        /* Rahmen mit unbekanntem Typ */
} comm_stats_t;

/* Initialisiert den gewaehlten Kanal und sendet den Telemetrie-Header. */
bool COMM_INIT(void);

/* Zyklisch aus dem Vordergrund (z.B. 1-ms-Telemetrietask): wertet
 * empfangene Bytes aus und haelt das Senden in Gang. */
void COMM_SERVICE(void);

/* ---- Senden ---- */

/* Generisch: eine Nachricht (<= COMM_FRAME_MAX_PAYLOAD) einreihen.
 * false, wenn kein Platz ist (nichts wird gesendet). */
bool COMM_SEND(comm_msg_type_t type, const uint8_t *payload, uint16_t length);

/* Zyklische Telemetrie; sendet hoechstens alle COMM_TELEMETRY_INTERVAL_MS
 * eine CSV-Zeile, sofern Streaming aktiv ist. motion darf NULL sein
 * (Applikationen ohne Motion-Controller), die Spalten sind dann 0. Die
 * Motion-Werte kommen aus MOTION_CONTROLLER_GET_DIAG (Seqlock).
 * motion_wcet_ticks: max. Laufzeit des Motion-Tasks (DWT-Takte, Scheduler
 * max_execution_ticks), ausgegeben in us. */
void COMM_TELEMETRY_UPDATE(const sensor_data_t *sensors,
                           const motion_controller_t *motion,
                           const current_controller_t *current,
                           const supervisor_controller_t *supervisor,
                           uint32_t motion_wcet_ticks);

/* RUNTIME-CONFIGURATION: Zyklische Telemetrie ein-/ausschalten. */
void COMM_SET_STREAMING(bool enable);
bool COMM_IS_STREAMING(void);

/* Text (Typ COMM_MSG_STEP_RESPONSE). WRITE teilt auf mehrere Rahmen auf und
 * zaehlt nicht passende Teile als verworfen; TRY_WRITE ist alles oder nichts
 * (length <= COMM_FRAME_MAX_PAYLOAD) und eignet sich fuer Wiederholversuche. */
void COMM_WRITE(const char *text, size_t length);
void COMM_WRITE_STRING(const char *text);
bool COMM_TRY_WRITE(const char *text, size_t length);

/* ---- Empfangen ---- */

/* Naechstes Textkommando ohne CR/LF, nullterminiert. */
bool COMM_READ_LINE(char *line, size_t capacity);

/* Naechster Config-Request (Auswertung: controllers/comm_config_service.h). */
bool COMM_READ_CONFIG_REQUEST(comm_config_request_t *request);

/* ---- Diagnose ---- */
void COMM_GET_STATS(comm_stats_t *stats);

#endif /* COMM_H_ */
