#ifndef COMM_CONFIG_H_
#define COMM_CONFIG_H_

/*
 * comm_config.h
 *
 * Compile-Zeit-Auswahl des Kommunikationskanals. Die Application ruft
 * ausschliesslich die COMM_*-Funktionen (comm/comm.h) auf; welcher physische
 * Kanal darunter liegt, wird nur hier (oder per -DCOMM_INTERFACE=...)
 * festgelegt:
 *
 *   COMM_INTERFACE_UART : USART3, 115200 Bd, 8N1 (PB10/PB11)
 *   COMM_INTERFACE_CAN  : CAN1, 500 kbit/s (PA11/PA12)
 *
 * Auf beiden Kanaelen laeuft derselbe gerahmte Bytestrom
 * (comm/comm_frame.h). Bei CAN wird der Strom in Datenrahmen zu je 8 Byte
 * zerlegt (TX-ID COMM_CAN_TX_ID, RX-ID COMM_CAN_RX_ID).
 */

#define COMM_INTERFACE_UART  1
#define COMM_INTERFACE_CAN   2

#ifndef COMM_INTERFACE
#define COMM_INTERFACE  COMM_INTERFACE_UART
#endif

#if (COMM_INTERFACE != COMM_INTERFACE_UART) && (COMM_INTERFACE != COMM_INTERFACE_CAN)
#error "COMM_INTERFACE must be COMM_INTERFACE_UART or COMM_INTERFACE_CAN"
#endif

/* ---- UART ---- */
#define COMM_UART_BAUD_RATE        115200U
#define COMM_UART_IRQ_PRIORITY     4U      /* unter Stromregler und Motion-Interrupt (Prio 3) */

/* ---- CAN (11-Bit-IDs) ---- */
#define COMM_CAN_TX_ID             0x1F0U  /* MCU -> PC */
#define COMM_CAN_RX_ID             0x1F1U  /* PC -> MCU */

/* ---- Puffer (Bytes, Zweierpotenzen) ---- */
#define COMM_TX_RING_SIZE          1024U
#define COMM_RX_RING_SIZE          256U

/* ---- Telemetrie ---- */
#ifndef COMM_TELEMETRY_INTERVAL_MS
#define COMM_TELEMETRY_INTERVAL_MS 10U
#endif

/* ---- Empfang ---- */
#define COMM_LINE_CAPACITY         96U     /* Textkommando inkl. '\0' */
#define COMM_LINE_QUEUE_SIZE       2U
#define COMM_CONFIG_QUEUE_SIZE     4U

#endif /* COMM_CONFIG_H_ */
