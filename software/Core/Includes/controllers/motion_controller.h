#ifndef MOTION_CONTROLLER_H_
#define MOTION_CONTROLLER_H_

#include <stdbool.h>
#include <stdint.h>

#include "common/pi_controller.h"
#include "controllers/controller_gains_config.h"
#include "controllers/sensor_controller.h"

/*
 * Positionsregelung der Wippe mit Zustandsbeobachter, Motion-Takt
 * MOTION_FS_HZ (1 kHz) im Motion-Interrupt (motion_irq.c,
 * docs/arbeitspaket-bandbreite-5x-code.md C2/C4/C5):
 *
 *   Beobachter (SYSID-Modell, Q MOTION_OBS_Q, int64): Winkel, Geschwindigkeit
 *   und Laststrom d^ aus Rohwinkel (1-ms-Blockmittel) und ausgegebenem Strom.
 *   i = i_halte(theta^) - d^ + Kp_i * (r - theta^p) - Kd * (omega^p - v_ff) + Kff * v_ff
 *
 * Kp_i = stiffness_gain.kp [mA/mdeg], Kd = damping_gain.kp [mA/mdps], beide
 * Q16 und ueber EEPROM/CAN einstellbar (stiffness_gains/damping_gains); die
 * ki-Werte werden nicht verwendet: d^ wirkt als I-Anteil.
 * Herleitung und Auslegung: tools/observer_design.py.
 *
 * Nebenlaeufigkeit: MOTION_CONTROLLER_UPDATE laeuft im Motion-Interrupt.
 * Der Vordergrund liest die Diagnose nur ueber MOTION_CONTROLLER_GET_DIAG
 * (Sequenzzaehler), nicht aus den laufenden Feldern.
 */

/// @brief Diagnose-Schnappschuss eines Motion-Takts (Telemetrie, Supervisor).
typedef struct
{
    int32_t position_setpoint_mdeg;        /* aktiver (gerampter) Sollwert */
    int32_t position_target_mdeg;          /* Zielwert der Rampe */
    int32_t velocity_feedforward_mdps;     /* v_ff der Rampe */
    int32_t current_setpoint_mA;           /* begrenzter Stromsollwert */
    int32_t position_error_mdeg;           /* r - theta^p */
    int32_t u_p_mA;                        /* Kp_i * (r - theta^p) */
    int32_t u_d_mA;                        /* -Kd * (omega^p - v_ff) */
    int32_t hold_feedforward_mA;           /* Haltestrom aus der Kennlinie */
    int32_t obs_angle_mdeg;                /* theta^ */
    int32_t obs_velocity_mdps;             /* omega^ */
    int32_t obs_load_mA;                   /* -d^ = aufgeschalteter Laststrom */
    uint32_t update_count;                 /* Anzahl Motion-Takte */
} motion_diag_t;

typedef struct
{
    pi_ctrl_t stiffness_gain;              /* nur kp: Kp_i [mA/mdeg] Q16 */
    pi_ctrl_t damping_gain;                /* nur kp: Kd [mA/mdps] Q16 */

    /* Sollwert-Rampe in Q16 mdeg: bei 1 kHz ist ein Schritt oft kein ganzes mdeg. */
    int64_t position_setpoint_q16;
    volatile int32_t position_target_mdeg; /* Zielwert (Vordergrund schreibt) */
    int32_t velocity_feedforward_mdps;
    int32_t current_setpoint_mA;
    int32_t position_error_mdeg;
    int32_t u_p_mA;
    int32_t u_d_mA;
    int32_t hold_feedforward_mA;

    /* Beobachter: Zustaende in Q16 (mdeg, mdps, mA). */
    int64_t obs_angle_q16;
    int64_t obs_velocity_q16;
    int64_t obs_load_q16;                  /* d^: Laststrom, positiv = zieht die Wippe hoch */
    int32_t obs_input_mA[MOTION_OBS_DELAY_SAMPLES + 1]; /* u[k-1] .. u[k-1-D] ohne Haltestrom */
    int32_t obs_velocity_mdps;
    int32_t obs_load_mA;                   /* -d^ */
    bool obs_initialized;

    /* Nullpunkt [mdeg absolut], Bezug der Haltestrom-Kennlinie
     * (HOLD_CURRENT_TABLE_ANGLES_REL_MDEG). INIT setzt CAL_ZERO_ANGLE_MDEG,
     * danach MOTION_CONTROLLER_SET_ZERO_ANGLE (config_manager). */
    volatile int32_t zero_angle_mdeg;

    volatile bool position_setpoint_configured;
    volatile bool position_ramp_initialized; /* Rampe startet an theta^ */

    /* Diagnose fuer den Vordergrund (Seqlock: ungerade = wird geschrieben). */
    motion_diag_t diag;
    volatile uint32_t diag_seq;
    uint32_t update_count;
} motion_controller_t;

bool MOTION_CONTROLLER_INIT(motion_controller_t *inst);

/* Haltestrom-Kennlinie (HOLD_CURRENT_TABLE_*), linear interpoliert, am
 * absoluten Winkel angle_mdeg; die Tabelle gilt relativ zum Nullpunkt der
 * Instanz (inst->zero_angle_mdeg). */
int32_t MOTION_CONTROLLER_HOLD_CURRENT_MA(const motion_controller_t *inst, int32_t angle_mdeg);

/* RUNTIME-CONFIGURATION: Nullpunkt (absolut, mdeg) als Bezug der
 * Haltestrom-Kennlinie. Nur bei abgeschaltetem Antrieb aufrufen (config_manager). */
void MOTION_CONTROLLER_SET_ZERO_ANGLE(motion_controller_t *inst, int32_t zero_angle_mdeg);

/* Uebergabe aus dem Startmodus: Rampe startet am Istwinkel, Beobachter steht
 * am Istwinkel (Rohwinkel) in Ruhe, der Laststrom d^ ist so vorbelegt, dass der
 * Stromsollwert stetig bei current_mA weiterlaeuft. Der Zielwert
 * (SET_POSITION_SETPOINT) bleibt erhalten. Im Motion-Kontext aufrufen. */
void MOTION_CONTROLLER_START_FROM_CURRENT(motion_controller_t *inst,
                                          int32_t angle_mdeg,
                                          int32_t current_mA);

/* RUNTIME-CONFIGURATION: Positions-Sollwert setzen (auch aus dem Vordergrund).
 * Der Sollwert wird nicht gesprungen, sondern ab theta^ mit
 * MOTION_POSITION_RAMP_RATE_MDPS auf den Zielwert gerampt.
 * Position is relative to the encoder origin and measured in millidegrees. */
void MOTION_CONTROLLER_SET_POSITION_SETPOINT(motion_controller_t *inst,
                                              int32_t position_mdeg);

/* Ein Motion-Takt (MOTION_FS_HZ) mit dem neuen Rohwinkel des Regelpfads. */
bool MOTION_CONTROLLER_UPDATE(motion_controller_t *inst,
                              const sensor_data_t *sensors);

/* Vordergrund: konsistenten Diagnose-Schnappschuss lesen. */
void MOTION_CONTROLLER_GET_DIAG(const motion_controller_t *inst, motion_diag_t *out);

/* Kern des Regelgesetzes ohne Haltestrom und ohne Begrenzung (Host-Test gegen
 * tools/observer_design.py --vector): Beobachter- und Praediktionsschritt mit
 * Messung y_mdeg, Sollwert r (Q16 mdeg) und Vorsteuerung v_ff.
 * Rueckgabe: -d^ + u_p + u_d + Kff * v_ff [mA]. Danach den tatsaechlich
 * ausgegebenen Strom (ohne Haltestrom) mit MOTION_CONTROLLER_OBSERVER_INPUT
 * nachtragen. */
int32_t MOTION_CONTROLLER_LAW_STEP(motion_controller_t *inst, int32_t y_mdeg,
                                   int64_t r_q16, int32_t v_ff_mdps);
void MOTION_CONTROLLER_OBSERVER_INPUT(motion_controller_t *inst, int32_t u_mA);

/* Beobachter am Winkel in Ruhe setzen, Regler gibt dann input_mA (ohne Haltestrom) aus. */
void MOTION_CONTROLLER_OBSERVER_RESET(motion_controller_t *inst, int32_t angle_mdeg,
                                      int32_t input_mA);

#endif /* MOTION_CONTROLLER_H_ */
