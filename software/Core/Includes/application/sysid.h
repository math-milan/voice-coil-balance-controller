/*
 * sysid.h
 *
 * Systemidentifikation im geschlossenen Kreis am Arbeitspunkt.
 *
 * Positions- und Drehzahlregler (motion_controller) halten die Wippe auf dem
 * Sollwinkel. Auf ihren Stromsollwert wird eine kleine periodische
 * Multisinus-Anregung r addiert (sysid_multisine_table.h, 0.5..40 Hz).
 * Je Motion-Sample (100 Hz) werden Anregung, Stromsollwert, Strom, Winkel
 * (gefiltert und roh) und Winkelgeschwindigkeit aufgezeichnet.
 *
 * Ablauf:
 *   HOLD     Regler rampt auf den Sollwinkel und schwingt danach hold_ms ein
 *   SETTLE   Anregung an, eine Periode ohne Aufzeichnung (Einschwingen)
 *   RECORD   periods volle Perioden aufzeichnen
 *   danach   Anregung aus, Regler haelt weiter, bis die Applikation abschaltet
 *
 * Auswertung (tools/sysid_fit.py) ueber die bekannte Anregung r:
 *   Strecke   P(jw) = S_theta,r / S_i,r      (Strom -> Winkel, unverfaelscht
 *                                             durch die Rueckfuehrung)
 *   Regelkreis L(jw) = -S_u,r / S_i,r         (u = Reglerausgang = i_cmd - r)
 *   Sensorkette Winkel/Geschwindigkeit gegen den Rohwinkel.
 */
#ifndef APPLICATION_SYSID_H_
#define APPLICATION_SYSID_H_

#include <stdbool.h>
#include <stdint.h>

#include "controllers/sensor_controller.h"

#define SYSID_MAX_AMPLITUDE_MA     200
#define SYSID_MAX_HOLD_MS          10000U
#define SYSID_MAX_PERIODS          16U

typedef enum
{
    SYSID_STATE_IDLE = 0,
    SYSID_STATE_HOLD,
    SYSID_STATE_SETTLE,
    SYSID_STATE_RECORD,
    SYSID_STATE_DONE,
    SYSID_STATE_ABORTED
} sysid_state_t;

typedef enum
{
    SYSID_ABORT_NONE = 0,
    SYSID_ABORT_USER,
    SYSID_ABORT_SUPERVISOR,
    SYSID_ABORT_ANGLE,          /* Abweichung vom Arbeitspunkt zu gross */
    SYSID_ABORT_SENSOR
} sysid_abort_reason_t;

typedef struct
{
    int32_t setpoint_mdeg;      /* Arbeitspunkt (Positionssollwert) */
    int32_t amplitude_mA;       /* Spitzenwert der Anregung */
    uint32_t periods;           /* aufgezeichnete Perioden */
    uint32_t hold_ms;           /* Einschwingzeit am Arbeitspunkt vor der Anregung */
    int32_t max_deviation_mdeg; /* Abbruch bei groesserer Abweichung waehrend der Anregung */
} sysid_config_t;

/* 12 Byte je Sample; Winkel relativ zum Arbeitspunkt. */
typedef struct
{
    int16_t excitation_mA;      /* r */
    int16_t command_mA;         /* an den Stromregler: Reglerausgang + r */
    int16_t current_mA;         /* gemessener Strom */
    int16_t angle_mdeg;         /* gefilterter Winkel - Arbeitspunkt (Reglereingang) */
    int16_t angle_raw_mdeg;     /* nur blockgemittelter Winkel - Arbeitspunkt */
    int16_t velocity_10mdps;    /* Winkelgeschwindigkeit / 10 (Reglereingang) */
} sysid_sample_t;

typedef struct
{
    sysid_config_t cfg;
    sysid_state_t state;
    sysid_abort_reason_t abort_reason;

    sysid_sample_t *buffer;
    uint32_t capacity;          /* Samples im Puffer */
    uint32_t count;
    uint32_t phase;             /* Index in der Multisinus-Tabelle */
    uint32_t hold_left;         /* Motion-Samples */
    uint32_t settle_left;

    /* Randbedingungen fuer die Auswertung */
    int32_t vbus_mV;
    int32_t mosfet_temperature_mC;
    int32_t position_kp_q16;
    int32_t position_ki_q16;
    int32_t speed_kp_q16;
    int32_t speed_ki_q16;
    int32_t feedforward_mA;

    bool dump_active;
    uint32_t dump_phase;
    uint32_t dump_index;
} sysid_t;

/* Liefert NULL bei gueltiger Konfiguration, sonst einen Fehlertext. */
const char *SYSID_VALIDATE(const sysid_t *inst, const sysid_config_t *cfg);

void SYSID_INIT(sysid_t *inst);

/* Startet den Versuch (Zustand HOLD). Der Aufrufer muss den Positionsregler
 * auf cfg->setpoint_mdeg setzen und ab jetzt je Motion-Sample SYSID_UPDATE
 * aufrufen. */
bool SYSID_START(sysid_t *inst, const sysid_config_t *cfg, const sensor_data_t *sensors);

/*
 * Je Motion-Sample nach MOTION_CONTROLLER_UPDATE aufrufen.
 * controller_mA: Stromsollwert des Motion-Controllers (inkl. Vorsteuerung).
 * raw_angle_mdeg: nur blockgemittelter Winkel ohne Nullpunkt-Korrektur abzgl.
 *                 Nullpunkt (gleiche Skala wie sensors->angle_mdeg).
 * at_setpoint: Sollwert-Rampe des Positionsreglers hat das Ziel erreicht;
 *              erst dann laeuft die Haltezeit hold_ms.
 * Liefert den Stromsollwert fuer den Stromregler (controller_mA + Anregung).
 */
int32_t SYSID_UPDATE(sysid_t *inst,
                     const sensor_data_t *sensors,
                     int32_t controller_mA,
                     int32_t raw_angle_mdeg,
                     bool at_setpoint);

void SYSID_ABORT(sysid_t *inst, sysid_abort_reason_t reason);

bool SYSID_IS_ACTIVE(const sysid_t *inst);      /* HOLD, SETTLE, RECORD */
bool SYSID_IS_FINISHED(const sysid_t *inst);    /* DONE oder ABORTED */

/* Nichtblockierende Ausgabe "#SYSID_BEGIN" ... "#SYSID_END". */
bool SYSID_DUMP(sysid_t *inst);
bool SYSID_DUMP_UPDATE(sysid_t *inst);          /* true = weitere Ausgabe ansteht */
bool SYSID_IS_DUMPING(const sysid_t *inst);

#endif /* APPLICATION_SYSID_H_ */
