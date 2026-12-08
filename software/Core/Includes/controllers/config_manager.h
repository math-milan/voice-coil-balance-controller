#ifndef CONFIG_MANAGER_H_
#define CONFIG_MANAGER_H_

/*
 * config_manager.h
 *
 * Einzige oeffentliche Schreibschnittstelle fuer persistente
 * Laufzeitparameter (docs/runtime-parameter-architecture.md).
 *
 * - besitzt den aktiven, validierten RAM-Snapshot,
 * - laedt beim Start aus dem EEPROM (config_store / eeprom_24xx),
 * - Setter validieren eine Kopie, uebernehmen sie erst danach und wenden
 *   den Wert auf die gebundenen Komponenten an (kurz und atomar gegenueber
 *   dem Strom-ISR),
 * - Speichern erfolgt nur explizit ueber CONFIG_SAVE.
 *
 * Alle Funktionen nur aus dem Vordergrund aufrufen, nie aus einer ISR.
 *
 * Sicherheitsregeln:
 *   - Kalibrierung, Supervisor-Grenzen und Nullpunkt werden bei aktivem
 *     Antrieb abgelehnt (CONFIG_ERR_DRIVE_ACTIVE).
 *   - PI-Verstaerkungen duerfen fuer das Tuning auch bei aktivem Antrieb
 *     geaendert werden; pi_set_gains() prueft den Ueberlaufschutz.
 *   - Motorfreigabe: CONFIG_MANAGER_MOTOR_RELEASE_ALLOWED().
 */

#include <stdbool.h>
#include <stdint.h>

#include "stm32f1xx_hal.h"

#include "common/calibration.h"
#include "common/config_store.h"
#include "common/pi_controller.h"
#include "common/runtime_config.h"
#include "controllers/motion_controller.h"
#include "controllers/supervisor_controller.h"
#include "hardware/eeprom_24xx.h"

/* 1: Bei leerem EEPROM (Erstinbetriebnahme) Defaults verwenden und den
 *    Motor freigeben. 0: auch dann sperren bis CONFIG_MANAGER_ACCEPT_DEFAULTS.
 * Ungueltige Daten und I2C-Fehler sperren immer. */
#ifndef CONFIG_MANAGER_ALLOW_DEFAULTS_ON_EMPTY
#define CONFIG_MANAGER_ALLOW_DEFAULTS_ON_EMPTY  1
#endif

#define CONFIG_MANAGER_MAX_CAL_BINDINGS  (2U)   /* z.B. Winkelgeber Kanal A/B */

typedef enum
{
    CONFIG_OK = 0,
    CONFIG_ERR_PARAM,           /* NULL, unbekannte ID, nicht gebunden */
    CONFIG_ERR_RANGE,           /* Validierung fehlgeschlagen */
    CONFIG_ERR_DRIVE_ACTIVE,    /* Aenderung bei aktivem Antrieb nicht erlaubt */
    CONFIG_ERR_STORAGE_BUSY,    /* I2C belegt, spaeter erneut versuchen */
    CONFIG_ERR_STORAGE,         /* I2C-/EEPROM-Fehler */
    CONFIG_ERR_EMPTY,           /* kein gespeicherter Datensatz, Defaults aktiv */
    CONFIG_ERR_INVALID_DATA,    /* CRC/Laenge/Wertebereich, Defaults aktiv */
    CONFIG_ERR_VERSION          /* unbekannte Formatversion, Defaults aktiv */
} config_status_t;

typedef calibration_type_t calibration_id_t;

typedef struct
{
    calibration_t *calibration[CAL_TYPE_COUNT][CONFIG_MANAGER_MAX_CAL_BINDINGS];
    pi_ctrl_t *current_pi;
    pi_ctrl_t *stiffness_gain;
    pi_ctrl_t *damping_gain;
    supervisor_controller_t *supervisor;
    motion_controller_t *motion;   /* Positionssollwert = Nullpunkt (optional) */
} config_bindings_t;

typedef struct
{
    runtime_config_t active;      /* validierter, aktiver Snapshot */
    config_bindings_t bind;
    eeprom_24xx_t eeprom;
    config_store_t store;

    config_status_t load_status;  /* Ergebnis von CONFIG_MANAGER_LOAD */
    config_status_t save_status;  /* Ergebnis des letzten CONFIG_SAVE */
    bool dirty;                   /* ungespeicherte Aenderungen */
    bool loaded_from_storage;
    bool defaults_accepted;       /* Fehlerpfad explizit behandelt */
    bool initialized;
} config_manager_t;

/* Legt Defaults an und bereitet EEPROM/Store vor (kein Buszugriff). */
config_status_t CONFIG_MANAGER_INIT(config_manager_t *manager, I2C_HandleTypeDef *hi2c);

/* Laedt den neuesten gueltigen Datensatz. Bei Fehler bleiben die Defaults
 * aktiv und der Status wird zurueckgegeben und in load_status gemerkt. */
config_status_t CONFIG_MANAGER_LOAD(config_manager_t *manager);

/* Bindungen an die Zielkomponenten (vor CONFIG_MANAGER_APPLY). */
config_status_t CONFIG_MANAGER_BIND_CALIBRATION(config_manager_t *manager,
                                                calibration_id_t id,
                                                calibration_t *cal);
void CONFIG_MANAGER_BIND_CONTROLLERS(config_manager_t *manager,
                                     pi_ctrl_t *current_pi,
                                     pi_ctrl_t *stiffness_gain,
                                     pi_ctrl_t *damping_gain);
void CONFIG_MANAGER_BIND_SUPERVISOR(config_manager_t *manager,
                                    supervisor_controller_t *supervisor);
/* Optional: Der Nullpunkt wird bei APPLY/RESET/CONFIG_SET_ZERO_ANGLE als
 * Positionssollwert und als Bezug der Haltestrom-Kennlinie dieses
 * Motion-Controllers gesetzt. Nur binden, wenn die
 * Applikation die Wippe auf dem Nullpunkt regelt (nicht im Versuchsbetrieb). */
void CONFIG_MANAGER_BIND_ZERO_SETPOINT(config_manager_t *manager,
                                       motion_controller_t *motion);

/* Wendet den gesamten aktiven Snapshot auf alle gebundenen Komponenten an.
 * Schlaegt das Anwenden fehl (z.B. pi_set_gains), werden die Defaults
 * angewendet und CONFIG_ERR_INVALID_DATA geliefert. */
config_status_t CONFIG_MANAGER_APPLY(config_manager_t *manager);

/* true, wenn die Konfiguration aus dem EEPROM stammt, bei leerem EEPROM
 * Defaults erlaubt sind oder der Fehlerpfad explizit akzeptiert wurde. */
bool CONFIG_MANAGER_MOTOR_RELEASE_ALLOWED(const config_manager_t *manager);

/* Behandelt den Fehlerpfad explizit: die (aktiven) Defaults werden
 * akzeptiert, die Motorfreigabe ist danach erlaubt. Speichert nicht. */
void CONFIG_MANAGER_ACCEPT_DEFAULTS(config_manager_t *manager);

/* Setzt den RAM-Snapshot auf Defaults und wendet sie an (ungespeichert). */
config_status_t CONFIG_RESET_TO_DEFAULTS(config_manager_t *manager);

/* ---- Typisierte Setter/Getter ---- */
config_status_t CONFIG_SET_CURRENT_GAINS(config_manager_t *manager, int32_t kp_q16, int32_t ki_q16);
config_status_t CONFIG_SET_STIFFNESS_GAINS(config_manager_t *manager, int32_t kp_q16, int32_t ki_q16);
config_status_t CONFIG_SET_DAMPING_GAINS(config_manager_t *manager, int32_t kp_q16, int32_t ki_q16);
config_status_t CONFIG_SET_CALIBRATION(config_manager_t *manager, calibration_id_t id, int32_t slope_q12, int32_t offset);
/* Winkelgrenzen in limits relativ zum Nullpunkt (min < 0 < max). */
config_status_t CONFIG_SET_SAFETY_LIMITS(config_manager_t *manager, const safety_limits_t *limits);
/* Nullpunkt (Sollwinkel, absoluter kalibrierter Winkel in mdeg): verschiebt
 * das Supervisor-Band und den gebundenen Positionssollwert. Ungespeichert;
 * persistent erst mit CONFIG_SAVE (application/zero_point_setup.h). */
config_status_t CONFIG_SET_ZERO_ANGLE(config_manager_t *manager, int32_t zero_angle_mdeg);
int32_t CONFIG_GET_ZERO_ANGLE(const config_manager_t *manager);
config_status_t CONFIG_GET(const config_manager_t *manager, runtime_config_t *out);

/* Speichert den aktiven Snapshot. Ohne Aenderung kein Schreibzugriff. */
config_status_t CONFIG_SAVE(config_manager_t *manager);

bool CONFIG_IS_DIRTY(const config_manager_t *manager);

#endif /* CONFIG_MANAGER_H_ */
