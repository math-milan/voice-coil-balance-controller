#ifndef ZERO_POINT_SETUP_H_
#define ZERO_POINT_SETUP_H_

/*
 * zero_point_setup.h
 *
 * Einstellmodus fuer den Nullpunkt der Wippe (Sollwinkel, "Mitte" der
 * Tauchspule). Der Wert ersetzt das fruehere Define
 * MOTION_INITIAL_POSITION_SETPOINT_MDEG und wird im EEPROM abgelegt
 * (runtime_config_t.zero_angle_mdeg ueber den config_manager).
 *
 * Wirkung eines neuen Nullpunkts:
 *   - Positionssollwert der Regelung (CONFIG_MANAGER_BIND_ZERO_SETPOINT),
 *   - Bezug des Supervisor-Winkelbands: erlaubt ist
 *     [zero + min_angle_mdeg, zero + max_angle_mdeg] (supervisor_config.h).
 *     Verschiebt sich das Winkelsignal, genuegt es, den Nullpunkt neu
 *     einzustellen; das Band wandert mit.
 *
 * Bedienablauf (Aufruf aus Display/Encoder, noch nicht angebunden):
 *   ZERO_POINT_SETUP_ENTER       Modus starten, Editierwert = aktueller Nullpunkt
 *   ZERO_POINT_SETUP_ADJUST      Encoder-Rasten: Editierwert +- n * STEP_MDEG
 *   ZERO_POINT_SETUP_CAPTURE     Teach-in: aktuellen Winkel uebernehmen
 *                                (Wippe von Hand in die gewuenschte Lage bringen)
 *   ZERO_POINT_SETUP_GET_VALUE   Anzeige des Editierwerts
 *   ZERO_POINT_SETUP_CONFIRM     uebernehmen und ins EEPROM speichern
 *   ZERO_POINT_SETUP_CANCEL      verwerfen, nichts geaendert
 *
 * Bis CONFIRM bleibt der aktive Nullpunkt unveraendert. Der Modus ist nur
 * bei abgeschaltetem Antrieb zulaessig: ENTER und CONFIRM liefern sonst
 * CONFIG_ERR_DRIVE_ACTIVE. CONFIRM schreibt blockierend ins EEPROM.
 *
 * Nur aus dem Vordergrund aufrufen, nie aus einer ISR.
 */

#include <stdbool.h>
#include <stdint.h>

#include "controllers/config_manager.h"
#include "controllers/sensor_controller.h"

/* Aufloesung einer Encoder-Raste beim Einstellen. */
#ifndef ZERO_POINT_SETUP_STEP_MDEG
#define ZERO_POINT_SETUP_STEP_MDEG  (100)
#endif

typedef enum
{
    ZERO_POINT_SETUP_IDLE = 0,
    ZERO_POINT_SETUP_EDITING
} zero_point_setup_state_t;

typedef struct
{
    config_manager_t *config;
    zero_point_setup_state_t state;
    int32_t edit_mdeg;               /* Editierwert (absolut, mdeg) */
    int32_t previous_mdeg;           /* Nullpunkt beim Eintritt */
    config_status_t last_status;     /* Ergebnis des letzten ENTER/CONFIRM */
} zero_point_setup_t;

void ZERO_POINT_SETUP_INIT(zero_point_setup_t *inst, config_manager_t *config);

/* Startet den Modus. CONFIG_ERR_DRIVE_ACTIVE bei laufendem Antrieb. */
config_status_t ZERO_POINT_SETUP_ENTER(zero_point_setup_t *inst);

/* Verschiebt den Editierwert um steps * ZERO_POINT_SETUP_STEP_MDEG. Werte,
 * fuer die das absolute Supervisor-Band ungueltig wuerde, werden nicht
 * uebernommen (Editierwert bleibt). Liefert true bei Aenderung. */
bool ZERO_POINT_SETUP_ADJUST(zero_point_setup_t *inst, int32_t steps);

/* Setzt den Editierwert direkt (z.B. Zahleneingabe). false bei ungueltigem Wert. */
bool ZERO_POINT_SETUP_SET_VALUE(zero_point_setup_t *inst, int32_t zero_angle_mdeg);

/* Teach-in: uebernimmt den aktuellen (gefilterten) Winkel als Editierwert.
 * false, wenn der Winkel ungueltig ist oder kein gueltiger Nullpunkt waere. */
bool ZERO_POINT_SETUP_CAPTURE(zero_point_setup_t *inst, const sensor_data_t *sensors);

int32_t ZERO_POINT_SETUP_GET_VALUE(const zero_point_setup_t *inst);
bool ZERO_POINT_SETUP_IS_ACTIVE(const zero_point_setup_t *inst);

/* Uebernimmt den Editierwert (CONFIG_SET_ZERO_ANGLE) und speichert ihn
 * (CONFIG_SAVE). Bei Erfolg zurueck nach IDLE. Schlaegt das Speichern fehl,
 * ist der neue Nullpunkt im RAM aktiv (dirty), der Modus bleibt offen und
 * CONFIRM kann wiederholt werden. */
config_status_t ZERO_POINT_SETUP_CONFIRM(zero_point_setup_t *inst);

/* Verlaesst den Modus ohne Aenderung. Hatte ein vorheriges CONFIRM den Wert
 * schon uebernommen, aber nicht gespeichert, wird der alte Nullpunkt
 * wiederhergestellt. */
void ZERO_POINT_SETUP_CANCEL(zero_point_setup_t *inst);

#endif /* ZERO_POINT_SETUP_H_ */
