#ifndef MENU_ENCODER_H_
#define MENU_ENCODER_H_

#include <stdint.h>
#include <stdbool.h>

/*
 * Drehgeber fuer die Menuebedienung.
 * Der Sensor liefert nur, was das Menue braucht:
 *   - Schritte (mit Vorzeichen) seit dem Nullpunkt,
 *   - die Richtung der letzten Drehung.
 * Der Geber hat zusaetzlich eine Z-Achse (Index/Nullimpuls, Hardware PB12).
 * Eine Z-Flanke setzt den Schrittzaehler ueber MENU_ENCODER_INDEX() auf die
 * Referenzlage zurueck.
 */

typedef struct
{
    int32_t steps;         /* Kumulierte Schritte seit Nullpunkt (Vorzeichen = Richtung) */
    int8_t  direction;     /* Richtung der letzten Drehung: -1, 0, +1 */

    int32_t last_count;    /* Letzter gelesener Rohzaehlerstand */
    bool    started;       /* Erster Update nur als Referenz */
    bool    valid;

    bool    index_seen;    /* Seit dem letzten Reset eine Z-Flanke gesehen */
    volatile uint32_t index_count; /* Anzahl Z-Flanken, auch bei erneutem Umlauf */

} menu_encoder_t;


/// @brief  Initialisiert den Menue-Geber.
/// @param inst
void MENU_ENCODER_INIT(menu_encoder_t *inst);

/// @brief  Verarbeitet einen neuen Rohzaehlerstand (Schritte und Richtung).
/// @param inst
/// @param raw_count  16-Bit-Rohzaehlerstand der Hardware (0..0xFFFF)
void MENU_ENCODER_UPDATE(menu_encoder_t *inst, int32_t raw_count);

/// @brief  Z-Flanke (Index): Schrittzaehler auf Null setzen (Referenzlage).
/// @param inst
void MENU_ENCODER_INDEX(menu_encoder_t *inst);

/// @brief  Aktuelle Schritte seit dem Nullpunkt (Vorzeichen = Richtung).
int32_t MENU_ENCODER_GET_STEPS(const menu_encoder_t *inst);

/// @brief  Richtung der letzten Drehung: -1, 0, +1.
int8_t MENU_ENCODER_GET_DIRECTION(const menu_encoder_t *inst);

/// @brief  RUNTIME-CONFIGURATION: Setzt den Schrittzaehler auf 0.
void MENU_ENCODER_SET_ZERO(menu_encoder_t *inst);

#endif /* MENU_ENCODER_H_ */
