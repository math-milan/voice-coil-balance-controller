#ifndef HARDWARE_SERIAL_TELEMETRY_H_
#define HARDWARE_SERIAL_TELEMETRY_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "controllers/current_controller.h"
#include "controllers/motion_controller.h"
#include "controllers/sensor_controller.h"

void SERIAL_TELEMETRY_INIT(void);
void SERIAL_TELEMETRY_UPDATE(const sensor_data_t *sensors,
                             const motion_controller_t *motion,
                             const current_controller_t *current);

/* RUNTIME-CONFIGURATION: Zyklische CSV-Telemetrie ein-/ausschalten
 * (z.B. waehrend einer Sprungantwort-Messung und deren Ausgabe). */
void SERIAL_TELEMETRY_SET_STREAMING(bool enable);
bool SERIAL_TELEMETRY_IS_STREAMING(void);

/* Blockierende Ausgabe eines Textes (z.B. Messdaten, Kommandoantworten). */
void SERIAL_TELEMETRY_WRITE(const char *text, size_t length);
void SERIAL_TELEMETRY_WRITE_STRING(const char *text);

/* Liefert true, wenn eine vollstaendige Kommandozeile empfangen wurde. Die
 * Zeile wird ohne CR/LF und nullterminiert nach line kopiert. Empfang laeuft
 * per USART3-RXNE-Interrupt in einen Ringpuffer. */
bool SERIAL_TELEMETRY_READ_LINE(char *line, size_t capacity);

#endif /* HARDWARE_SERIAL_TELEMETRY_H_ */
