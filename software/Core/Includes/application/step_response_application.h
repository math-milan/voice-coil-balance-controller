#ifndef STEP_RESPONSE_APPLICATION_H_
#define STEP_RESPONSE_APPLICATION_H_

/*
 * Mess-Applikation fuer die Reglerauslegung (Alternative zu
 * voice_coil_controller_application, Auswahl zur Compile-Zeit in main.c).
 *
 * Nur Sensorik, Supervisor und Stromregler laufen; Positions- und
 * Drehzahlregler sind nicht aktiv. Der Versuch ist zur Compile-Zeit in
 * step_response_config.h festgelegt und startet nach dem Anlauf
 * selbststaendig (optional wiederholt). Die Daten werden im RAM gepuffert
 * und nach der Messung ueber USART3 ausgegeben. Die Kommandos (HELP) bleiben
 * zusaetzlich verfuegbar, falls der Empfangsweg angeschlossen ist.
 */

#include <stdbool.h>
#include <stdint.h>

#include "application/step_response.h"
#include "application/sysid.h"
#include "controllers/current_controller.h"
#include "controllers/motion_controller.h"
#include "controllers/sensor_controller.h"
#include "controllers/supervisor_controller.h"
#include "controllers/task_scheduler.h"

typedef enum {
    SR_APP_INITIATED = 0,   /* Sensor-Anlauf und 0-A-Kalibrierung */
    SR_APP_IDLE,            /* Bruecke aus, wartet auf Kommandos */
    SR_APP_MEASURING,       /* Sprungantwort bzw. SYSID laeuft */
    SR_APP_DUMPING,         /* Nichtblockierende Ausgabe der Messdaten */
    SR_APP_ERROR            /* Supervisor ausgeloest, RESET noetig */
} step_response_application_state_t;

typedef struct
{
    sensor_controller_t sensor;
    supervisor_controller_t supervisor;
    current_controller_t current;
    step_response_t step;
    sysid_t sysid;
    task_scheduler_t scheduler;

    /* Motion-Controller (Kp_i/Kd, Motion-Interrupt): nur waehrend SYSID und
     * MECH_OP aktiv, sonst fuer die CSV-Telemetrie (Spalten = 0). */
    motion_controller_t motion;
    bool sysid_mode;                /* laufende/letzte Messung ist SYSID */
    /* MECH_OP: Sprung am Arbeitspunkt (step_response_config.h) */
    bool mech_op_mode;              /* laufende/letzte Messung ist MECH_OP */
    volatile bool mech_op_holding;  /* Motion-Controller haelt den Arbeitspunkt */
    volatile bool mech_op_failed;   /* Abbruch vor dem Sprung */
    uint32_t mech_op_hold_left;     /* Motion-Takte bis zum Sprung */
    int32_t mech_op_setpoint_mdeg;
    int32_t mech_op_step_mA;

    /* Der Motion-Interrupt regelt nur in MEASURING; Startfunktionen setzen
     * den Zustand zuletzt, Fehler setzen ERROR vor dem Abschalten. */
    volatile step_response_application_state_t state;
    bool initialized;
    uint32_t startup_tick;
    uint32_t startup_report_tick;   /* letzte Anlauf-Diagnosemeldung */
    /* Automatischer Versuch (step_response_config.h) */
    bool auto_pending;              /* naechste Messung ist eingeplant */
    uint32_t auto_due_tick;         /* HAL-Tick, ab dem sie startet */
    uint32_t auto_runs;             /* gestartete automatische Messungen */
    uint32_t foreground_loop_max_ticks;
    uint32_t foreground_loop_overruns;
    /* Per RESET quittierte Zaehlerstaende des Supervisor-Tasks; nur neue
     * Deadline-/WCET-Verletzungen fuehren wieder zu ERROR. */
    uint32_t supervisor_missed_ack;
    uint32_t supervisor_wcet_ack;
    uint32_t motion_missed_ack;
    uint32_t motion_wcet_ack;
    bool stream_after_step;     /* Telemetrie-Streaming nach der Messung wiederherstellen */

} step_response_application_t;

/* Call after HAL_Init(), system-clock setup, and I2C1 initialization. */
bool STEP_RESPONSE_APPLICATION_INIT(step_response_application_t *inst,
                                    I2C_HandleTypeDef *hi2c);

/* Call continuously from the foreground loop. */
void STEP_RESPONSE_APPLICATION_UPDATE(step_response_application_t *inst);

#endif /* STEP_RESPONSE_APPLICATION_H_ */
