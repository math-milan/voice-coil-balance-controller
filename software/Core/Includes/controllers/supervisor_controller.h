
#ifndef SUPERVISOR_CONTROLLER_H_
#define SUPERVISOR_CONTROLLER_H_

#include <stdbool.h>
#include <stdint.h>

#include "controllers/sensor_controller.h"
#include "controllers/supervisor_config.h"
#include "common/runtime_config.h"

typedef enum
{
    SUPERVISOR_EVENT_NONE                         = 0u,
    SUPERVISOR_EVENT_SENSOR_DATA_MISSING          = (1u << 0),
    SUPERVISOR_EVENT_CURRENT_INVALID              = (1u << 1),
    SUPERVISOR_EVENT_OVERCURRENT                  = (1u << 2),
    SUPERVISOR_EVENT_VBUS_INVALID                 = (1u << 3),
    SUPERVISOR_EVENT_VBUS_UNDERVOLTAGE            = (1u << 4),
    SUPERVISOR_EVENT_VBUS_OVERVOLTAGE             = (1u << 5),
    SUPERVISOR_EVENT_MOSFET_TEMPERATURE_INVALID   = (1u << 6),
    SUPERVISOR_EVENT_MOSFET_OVERTEMPERATURE       = (1u << 7),
    SUPERVISOR_EVENT_PT1000_INVALID               = (1u << 8),
    SUPERVISOR_EVENT_PT1000_OVERTEMPERATURE       = (1u << 9),
    SUPERVISOR_EVENT_ANGLE_INVALID                = (1u << 10),
    SUPERVISOR_EVENT_ANGLE_OUT_OF_RANGE           = (1u << 11),
    SUPERVISOR_EVENT_ANGLE_VELOCITY_INVALID       = (1u << 12),
    SUPERVISOR_EVENT_ANGLE_VELOCITY_TOO_HIGH      = (1u << 13),
    SUPERVISOR_EVENT_LIMIT_STALL                  = (1u << 14),
    /* Motion-Interrupt laeuft nicht (Sequenzzaehler steht laenger als
     * MOTION_STALL_TIMEOUT_TICKS), ersetzt die Deadline-Pruefung im Vordergrund. */
    SUPERVISOR_EVENT_MOTION_STALLED               = (1u << 15)
} supervisor_event_t;

typedef struct
{
    volatile uint32_t active_events;
    volatile uint32_t latched_events;
    volatile bool tripped;
    volatile uint32_t regular_active_events;
    volatile uint32_t current_active_events;
    uint32_t overcurrent_confirm_samples;
    uint32_t motion_confirm_samples;
    bool limit_stall_active;
    uint32_t limit_stall_start_tick;
    int32_t limit_stall_start_angle_mdeg;
    uint32_t limit_stall_current_sum_mA;
    uint32_t limit_stall_samples;
    volatile bool drive_active;
    /* Aktiver Positionssollwert der Motion-Regelung (nur fuer die
     * Stall-Erkennung). Ohne gemeldeten Sollwert gilt das alte Verhalten. */
    volatile int32_t position_setpoint_mdeg;
    volatile bool position_setpoint_known;
    /* Vom Vordergrund gemeldet: Motion-Takt steht (SET_MOTION_STALLED). */
    volatile bool motion_stalled;
    /* Laufzeitgrenzen; Default aus supervisor_config.h, aenderbar ueber
     * SUPERVISOR_CONTROLLER_SET_LIMITS (config_manager). Die Winkelgrenzen
     * limits.min/max_angle_mdeg gelten relativ zu zero_angle_mdeg. */
    safety_limits_t limits;
    /* Nullpunkt (Sollwinkel) im absoluten, kalibrierten Winkel [mdeg];
     * Default CAL_ZERO_ANGLE_MDEG, aenderbar ueber
     * SUPERVISOR_CONTROLLER_SET_ZERO_ANGLE (config_manager). */
    int32_t zero_angle_mdeg;
} supervisor_controller_t;

void SUPERVISOR_CONTROLLER_INIT(supervisor_controller_t *inst);

/* Evaluates the regular sensor checks and latches any active event. */
bool SUPERVISOR_CONTROLLER_UPDATE(supervisor_controller_t *inst,
                                  const sensor_data_t *data);

/* Checks only overcurrent and the hardware overvoltage IRQ state. */
bool SUPERVISOR_CONTROLLER_UPDATE_CURRENT(supervisor_controller_t *inst,
                                          const sensor_data_t *data);

/* Clears the trip only when the current sensor snapshot has no active events. */
bool SUPERVISOR_CONTROLLER_RESET(supervisor_controller_t *inst,
                                 const sensor_data_t *data);

/* Antrieb (Stromregler/Bruecke) aktiv? Nur dann wird das Haengen am
 * Anschlag bewertet; die passive Wippe in Ruhelage loest nichts aus. */
void SUPERVISOR_CONTROLLER_SET_DRIVE_ACTIVE(supervisor_controller_t *inst, bool active);

/* Meldet den aktiven (gerampten) Positionssollwert (absolut, wie
 * sensor_data_t.angle_mdeg). Betrifft nur die Stall-Erkennung: Sie startet
 * erst, wenn der Sollwert in [zero + MIN, zero + MAX] liegt,
 * damit ein gewollter Anlauf vom Anschlag nicht als Haengen gilt. Wird beim
 * Abschalten des Antriebs verworfen. */
void SUPERVISOR_CONTROLLER_SET_POSITION_SETPOINT(supervisor_controller_t *inst,
                                                 int32_t setpoint_mdeg);

/* RUNTIME-CONFIGURATION: Uebernimmt validierte Grenzen (atomar gegenueber
 * dem Strom-ISR). Liefert false bei ungueltigen Werten oder aktivem Antrieb;
 * die bisherigen Grenzen bleiben dann erhalten. */
/* Meldet, ob der Motion-Takt (Interrupt) laeuft. stalled = true loest in
 * SUPERVISOR_CONTROLLER_UPDATE SUPERVISOR_EVENT_MOTION_STALLED aus; RESET
 * gelingt erst wieder, wenn der Takt laeuft. */
void SUPERVISOR_CONTROLLER_SET_MOTION_STALLED(supervisor_controller_t *inst, bool stalled);

bool SUPERVISOR_CONTROLLER_SET_LIMITS(supervisor_controller_t *inst,
                                      const safety_limits_t *limits);

/* RUNTIME-CONFIGURATION: Neuer Nullpunkt (absoluter Winkel, mdeg), auf den
 * sich die Winkelgrenzen beziehen. Liefert false bei aktivem Antrieb oder
 * wenn das absolute Band ausserhalb des gueltigen Winkelbereichs laege
 * (RUNTIME_CONFIG_VALIDATE_ZERO_ANGLE); der alte Nullpunkt bleibt dann. */
bool SUPERVISOR_CONTROLLER_SET_ZERO_ANGLE(supervisor_controller_t *inst,
                                          int32_t zero_angle_mdeg);
int32_t SUPERVISOR_CONTROLLER_GET_ZERO_ANGLE(const supervisor_controller_t *inst);

/* true, wenn der absolute Winkel angle_mdeg im erlaubten Band
 * [zero + MIN, zero + MAX] liegt (Grenzen eingeschlossen). */
bool SUPERVISOR_CONTROLLER_IS_INSIDE_BAND(const supervisor_controller_t *inst,
                                          int32_t angle_mdeg);

bool SUPERVISOR_CONTROLLER_IS_TRIPPED(const supervisor_controller_t *inst);
uint32_t SUPERVISOR_CONTROLLER_GET_ACTIVE_EVENTS(const supervisor_controller_t *inst);
uint32_t SUPERVISOR_CONTROLLER_GET_LATCHED_EVENTS(const supervisor_controller_t *inst);

#endif /* SUPERVISOR_CONTROLLER_H_ */
