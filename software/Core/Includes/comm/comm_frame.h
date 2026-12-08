#ifndef COMM_FRAME_H_
#define COMM_FRAME_H_

/*
 * comm_frame.h
 *
 * Rahmenformat des Kommunikationsstacks (identisch fuer UART und CAN,
 * kompatibel zur bisherigen seriellen Telemetrie, tools/transport_frames.py).
 * Alle Mehrbyte-Felder Little-Endian:
 *
 *   0  0xA5            Magic 0
 *   1  0x5A            Magic 1
 *   2  version         COMM_FRAME_VERSION
 *   3  type            comm_msg_type_t
 *   4  sequence u16    je Sender fortlaufend
 *   6  length   u16    Nutzlastlaenge (max. COMM_FRAME_MAX_PAYLOAD)
 *   8  reserved (0)
 *   9  payload[length]
 *   .. crc16    u16    CRC-16/MODBUS ueber Header + Nutzlast
 *
 * Das Modul ist hardwareunabhaengig (kein HAL) und damit auf dem Host testbar.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define COMM_FRAME_MAGIC_0       0xA5U
#define COMM_FRAME_MAGIC_1       0x5AU
#define COMM_FRAME_VERSION       1U
#define COMM_FRAME_MAX_PAYLOAD   208U  /* 1-kHz-Telemetrie: 37 Spalten (vorher 192) */
#define COMM_FRAME_HEADER_SIZE   9U
#define COMM_FRAME_CRC_SIZE      2U
#define COMM_FRAME_OVERHEAD      (COMM_FRAME_HEADER_SIZE + COMM_FRAME_CRC_SIZE)
#define COMM_FRAME_MAX_SIZE      (COMM_FRAME_OVERHEAD + COMM_FRAME_MAX_PAYLOAD)

typedef enum
{
    COMM_MSG_TELEMETRY       = 0x01, /* MCU->PC  CSV-Textzeile(n)              */
    COMM_MSG_STATUS          = 0x02, /* MCU->PC  Text (Statusmeldungen)        */
    COMM_MSG_COMMAND         = 0x03, /* PC->MCU  Textkommando (eine Zeile)     */
    COMM_MSG_STEP_RESPONSE   = 0x04, /* MCU->PC  Text (Antworten, Messdaten)   */
    COMM_MSG_CONFIG_REQUEST  = 0x05, /* PC->MCU  binaer, siehe comm_config_service.h */
    COMM_MSG_CONFIG_RESPONSE = 0x06  /* MCU->PC  binaer, siehe comm_config_service.h */
} comm_msg_type_t;

typedef struct
{
    uint8_t  type;
    uint16_t sequence;
    uint16_t length;
    uint8_t  payload[COMM_FRAME_MAX_PAYLOAD];
} comm_frame_t;

/* Wird je gueltig empfangenem Rahmen aufgerufen. */
typedef void (*comm_frame_handler_t)(const comm_frame_t *frame, void *context);

typedef struct
{
    uint8_t  buffer[COMM_FRAME_MAX_SIZE];
    uint16_t length;
    uint32_t crc_errors;
    comm_frame_handler_t handler;
    void *context;
} comm_frame_decoder_t;

uint16_t COMM_FRAME_CRC16(const uint8_t *data, size_t length);

/* Kodiert einen Rahmen nach out (Kapazitaet >= COMM_FRAME_OVERHEAD + length).
 * Rueckgabe: Rahmenlaenge in Byte, 0 bei ungueltigen Parametern. */
size_t COMM_FRAME_ENCODE(uint8_t type, uint16_t sequence,
                         const uint8_t *payload, uint16_t length,
                         uint8_t *out, size_t capacity);

void COMM_FRAME_DECODER_INIT(comm_frame_decoder_t *decoder,
                             comm_frame_handler_t handler, void *context);

/* Fuettert ein Byte. Rueckgabe true, wenn das Byte Teil eines (moeglichen)
 * Rahmens war; false, wenn es ausserhalb eines Rahmens lag (z.B. Klartext). */
bool COMM_FRAME_DECODER_FEED(comm_frame_decoder_t *decoder, uint8_t byte);

/* Little-Endian-Helfer fuer Nutzlasten. */
void     COMM_PUT_U16(uint8_t *dst, uint16_t value);
void     COMM_PUT_U32(uint8_t *dst, uint32_t value);
uint16_t COMM_GET_U16(const uint8_t *src);
uint32_t COMM_GET_U32(const uint8_t *src);

#ifdef __cplusplus
}
#endif

#endif /* COMM_FRAME_H_ */
