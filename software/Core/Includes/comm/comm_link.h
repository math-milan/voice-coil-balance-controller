#ifndef COMM_LINK_H_
#define COMM_LINK_H_

/*
 * comm_link.h
 *
 * Physische Schicht des Kommunikationsstacks: transportiert einen
 * ungerahmten Bytestrom. Es gibt genau eine Implementierung pro Build,
 * ausgewaehlt ueber COMM_INTERFACE (comm/comm_config.h):
 *
 *   comm_link_uart.c  USART3, TXE-/RXNE-Interrupt
 *   comm_link_can.c   CAN1, Bytestrom in 8-Byte-Datenrahmen
 *
 * Senden: Bytes landen im TX-Ring und werden im Interrupt ausgegeben, der
 * Aufrufer wartet nie. Empfang: der Interrupt schreibt in den RX-Ring, der
 * Vordergrund liest mit COMM_LINK_READ().
 *
 * Nur comm.c verwendet diese Schnittstelle.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

bool COMM_LINK_INIT(void);

/* Alles oder nichts: false, wenn nicht genug Platz im TX-Ring ist. */
bool COMM_LINK_WRITE(const uint8_t *data, size_t length);

/* Freier Platz im TX-Ring in Byte. */
size_t COMM_LINK_TX_FREE(void);

/* true, solange noch Bytes im TX-Ring oder in der Hardware sind. */
bool COMM_LINK_TX_BUSY(void);

/* Liest bis zu capacity empfangene Bytes; Rueckgabe: Anzahl. */
size_t COMM_LINK_READ(uint8_t *data, size_t capacity);

/* Zyklisch aus dem Vordergrund: stoesst ggf. haengengebliebenes Senden an. */
void COMM_LINK_SERVICE(void);

/* Diagnose: verlorene Empfangsbytes (RX-Ring voll / Hardware-Ueberlauf). */
uint32_t COMM_LINK_GET_RX_OVERFLOWS(void);

#endif /* COMM_LINK_H_ */
