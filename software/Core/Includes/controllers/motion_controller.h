#ifndef MOTION_CONTROLLER_H_
#define MOTION_CONTROLLER_H_

#include <stdbool.h>
#include <stdint.h>

#include "common/pi_controller.h"
#include "controllers/controller_gains_config.h"
#include "controllers/sensor_controller.h"

/*
 * Positionsregelung der Wippe mit Zustandsbeobachter (100 Hz):
 *
 *   Beobachter (SYSID-Modell, Q24, int64): Winkel, Geschwindigkeit und
 *   Laststrom d^ aus Rohwinkel und ausgegebenem Strom.
 *   u = i_halte(theta) - d^ + Kv * (Kp * (r - theta^p) + v_ff - omega^p) + Kff * v_ff
 *
 * Kp = position_pi.kp, Kv = speed_pi.kp (Q16, ueber EEPROM/CAN einstellbar);
 * die Ki-Werte der beiden PI-Strukturen werden nicht verwendet: d^ wirkt als
 * I-Anteil. Herleitung und Auslegung: tools/observer_design.py.
 */
typedef struct
{
    pi_ctrl_t position_pi;                 /* nur kp: Kp [1/s] */
    pi_ctrl_t speed_pi;                    /* nur kp: Kv [mA/mdps] */

    int32_t position_setpoint_mdeg;        /* aktiver (gerampter) Sollwert */
    int32_t position_target_mdeg;          /* Zielwert der Rampe */
    int32_t speed_setpoint_mdps;
    int32_t current_setpoint_mA;
    volatile int32_t position_error_mdeg;  /* Sollwert - praedizierter Winkel */
    volatile int32_t position_output_mdps; /* Geschwindigkeits-Sollwert */
    volatile int32_t speed_error_mdps;     /* Sollwert - praedizierte Geschwindigkeit */
    volatile int32_t speed_output_mA;      /* Kv * speed_error */
    int32_t hold_feedforward_mA;           /* Haltestrom aus der Kennlinie (Diagnose) */

    /* Beobachter: Zustaende in Q16 (mdeg, mdps, mA). */
    int64_t obs_angle_q16;
    int64_t obs_velocity_q16;
    int64_t obs_load_q16;                  /* d^: Laststrom, positiv = zieht die Wippe hoch */
    int32_t obs_input_mA[MOTION_OBS_DELAY_SAMPLES + 1]; /* u[k-1] .. u[k-1-D] ohne Haltestrom */
    volatile int32_t obs_velocity_mdps;    /* Diagnose */
    volatile int32_t obs_load_mA;          /* Diagnose: -d^ = aufgeschalteter Laststrom */
    bool obs_initialized;

    bool position_setpoint_configured;
    bool position_ramp_initialized;        /* Rampe startet am Istwinkel */
} motion_controller_t;

bool MOTION_CONTROLLER_INIT(motion_controller_t *inst);

/* Haltestrom-Kennlinie (HOLD_CURRENT_TABLE_*), linear interpoliert. */
int32_t MOTION_CONTROLLER_HOLD_CURRENT_MA(int32_t angle_mdeg);

/* Uebergabe aus dem Startmodus: Rampe startet am Istwinkel, Beobachter steht
 * am Istwinkel in Ruhe, der Laststrom d^ ist so vorbelegt, dass der Strom-
 * sollwert stetig bei current_mA weiterlaeuft. Der Zielwert
 * (SET_POSITION_SETPOINT) bleibt erhalten. */
void MOTION_CONTROLLER_START_FROM_CURRENT(motion_controller_t *inst,
                                          int32_t angle_mdeg,
                                          int32_t current_mA);

/* RUNTIME-CONFIGURATION: Positions-Sollwert setzen.
 * Der Sollwert wird nicht gesprungen, sondern ab dem aktuellen Istwinkel mit
 * MOTION_POSITION_RAMP_RATE_MDPS auf den Zielwert gerampt.
 * Position is relative to the encoder origin and measured in millidegrees. */
void MOTION_CONTROLLER_SET_POSITION_SETPOINT(motion_controller_t *inst,
                                              int32_t position_mdeg);

/* Call once for each fresh encoder sample (nominally every 10 ms). */
bool MOTION_CONTROLLER_UPDATE(motion_controller_t *inst,
                              const sensor_data_t *sensors);

#endif /* MOTION_CONTROLLER_H_ */
