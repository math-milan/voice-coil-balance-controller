/*
 * step_response.h
 *
 * Sprungantwort-Messung fuer die Reglerauslegung.
 *
 * Drei Versuche, bei jeder neuen Strommessung (10-kHz-TIM4-Update) erzeugt
 * und aufgezeichnet:
 *
 *   STEP_TYPE_VOLTAGE    Spannungssprung im offenen Kreis (Duty-Sprung, PI
 *                        umgangen) -> Strecke Spannung -> Strom (R, L, Totzeit)
 *   STEP_TYPE_CURRENT    Sollwertsprung des geschlossenen Stromregelkreises
 *                        -> Fuehrungsverhalten des Stromreglers
 *   STEP_TYPE_MECHANICAL Stromsollwertsprung bei geschlossenem Stromregler,
 *                        Positions-/Drehzahlregler aus
 *                        -> Strecke Strom -> Winkel (Kt/J, Daempfung, Feder)
 *
 * Ablauf: Grundwert (base) anlegen, settle_ms einschwingen lassen, dann
 * pretrigger Samples mit base aufzeichnen, auf base + step springen und bis
 * zum vollen Puffer weiter aufzeichnen. Danach wird der Sollwert auf 0
 * gesetzt; die Anwendung schaltet die Bruecke ab und gibt die Daten aus.
 *
 * Je gespeichertem Sample werden decimation Regeltakte gemittelt
 * (Strom, Duty, Winkel-Rohwert); der Sprung liegt immer auf einer
 * Fenstergrenze. Sample i deckt die Zeit [t_i, t_i + Ts) ab mit
 * t_i = (i - pretrigger) * Ts, Ts = decimation / 10 kHz.
 */

#ifndef APPLICATION_STEP_RESPONSE_H_
#define APPLICATION_STEP_RESPONSE_H_

#include <stdbool.h>
#include <stdint.h>

#include "controllers/current_controller.h"
#include "controllers/sensor_controller.h"

/* Puffergroesse: 8 Byte je Sample -> 12000 Byte RAM. */
#define STEP_RESPONSE_MAX_SAMPLES      1500U
#define STEP_RESPONSE_MAX_DECIMATION   1000U
#define STEP_RESPONSE_MAX_SETTLE_MS    10000U

/* Betragsgrenzen fuer die Versuchsparameter (vor Hardwarebetrieb pruefen). */
#define STEP_RESPONSE_MAX_CURRENT_MA   500
#define STEP_RESPONSE_MAX_DUTY         OUTPUT_LIMIT

typedef enum
{
    STEP_TYPE_VOLTAGE = 0,
    STEP_TYPE_CURRENT,
    STEP_TYPE_MECHANICAL
} step_type_t;

typedef enum
{
    STEP_STATE_IDLE = 0,
    STEP_STATE_SETTLING,
    STEP_STATE_RECORDING,
    STEP_STATE_DONE,
    STEP_STATE_ABORTED
} step_state_t;

typedef enum
{
    STEP_ABORT_NONE = 0,
    STEP_ABORT_USER,
    STEP_ABORT_SUPERVISOR,      /* Stromregler hat abgeschaltet (Ueberstrom, OV-IRQ) */
    STEP_ABORT_ANGLE,           /* Winkel ausserhalb der erlaubten Grenzen */
    STEP_ABORT_SENSOR           /* Pflichtsensor ungueltig */
} step_abort_reason_t;

typedef struct
{
    step_type_t type;
    int32_t base;           /* Grundwert: mA (CURRENT/MECHANICAL) bzw. Duty (VOLTAGE) */
    int32_t step;           /* Sprunghoehe in derselben Einheit */
    uint32_t decimation;    /* Regeltakte je gespeichertem Sample (1 = 10 kHz) */
    uint32_t pretrigger;    /* gespeicherte Samples vor dem Sprung */
    uint32_t samples;       /* gespeicherte Samples insgesamt */
    uint32_t settle_ms;     /* Einschwingzeit auf base vor der Aufzeichnung */
    int32_t op_setpoint_mdeg; /* MECH_OP: Arbeitspunkt, an dem der Sprung startet
                                 (Wippe frei, Strom = Haltestrom); 0 = vom Anschlag */
} step_response_config_t;

typedef struct
{
    int16_t command;        /* im Fenster wirksamer Sollwert (mA bzw. Duty) */
    int16_t current_mA;     /* Mittelwert ungefilterter Strom */
    int16_t duty;           /* Mittelwert Stellgroesse (Bezug PWM_ARR) */
    int16_t angle_raw_x8;   /* Mittelwert ADC-Rohwert Winkelgeber * 8 */
} step_sample_t;

typedef struct
{
    step_response_config_t cfg;
    current_controller_t *current;

    volatile step_state_t state;
    volatile step_abort_reason_t abort_reason;

    /* nur im Sample-Hook benutzt */
    uint32_t settle_left;
    uint32_t window_count;
    int32_t acc_current;
    int32_t acc_duty;
    uint32_t acc_angle;
    int32_t command;
    volatile uint32_t count;

    /* Randbedingungen fuer die Auswertung */
    uint32_t start_tick;
    int32_t vbus_start_mV;
    int32_t vbus_end_mV;
    int32_t angle_start_mdeg;
    int32_t angle_end_mdeg;
    int32_t mosfet_temperature_mC;
    bool dump_active;
    uint32_t dump_phase;
    uint32_t dump_index;
    const sensor_controller_t *dump_sensor;
} step_response_t;

/* Bindet den Recorder an den Stromregler (registriert den Sample-Hook). */
void STEP_RESPONSE_INIT(step_response_t *inst, current_controller_t *current);

/* Prueft die Parameter. Liefert NULL bei Erfolg, sonst einen Fehlertext. */
const char *STEP_RESPONSE_VALIDATE(const step_response_config_t *cfg);

/* Startet einen Versuch: legt base an und gibt den Stromregler frei.
 * Liefert false, wenn die Parameter ungueltig sind oder der Regler nicht
 * freigegeben werden kann. */
bool STEP_RESPONSE_START(step_response_t *inst,
                         const step_response_config_t *cfg,
                         const sensor_data_t *sensors);

/* Bricht einen laufenden Versuch ab; bereits gespeicherte Samples bleiben. */
void STEP_RESPONSE_ABORT(step_response_t *inst, step_abort_reason_t reason);

/* true, solange der Versuch Strom fuehrt (SETTLING oder RECORDING). */
bool STEP_RESPONSE_IS_ACTIVE(const step_response_t *inst);

/* true, wenn der Versuch fertig oder abgebrochen ist und Daten vorliegen. */
bool STEP_RESPONSE_IS_FINISHED(const step_response_t *inst);

/* Startet die gepufferte, nichtblockierende Ausgabe bei abgeschalteter Bruecke. */
bool STEP_RESPONSE_DUMP(step_response_t *inst,
                        const sensor_controller_t *sensor,
                        const sensor_data_t *sensors_end);
/* Schreibt höchstens eine Zeile; true bedeutet, dass weitere Ausgabe ansteht. */
bool STEP_RESPONSE_DUMP_UPDATE(step_response_t *inst);
bool STEP_RESPONSE_IS_DUMPING(const step_response_t *inst);

const char *STEP_RESPONSE_TYPE_NAME(step_type_t type);

/* Messpuffer, den der SYSID-Versuch (sysid.h) mitbenutzt: beide Versuche
 * laufen nie gleichzeitig, und der Controller hat nur 20 KB RAM. */
void *STEP_RESPONSE_SHARED_BUFFER(uint32_t *size_bytes);

#endif /* APPLICATION_STEP_RESPONSE_H_ */
