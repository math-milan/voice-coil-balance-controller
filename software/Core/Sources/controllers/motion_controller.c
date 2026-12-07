#include "controllers/motion_controller.h"

#include <stddef.h>

/*
 * Konservative Inbetriebnahmewerte fuer eine 10-ms-Positionsschleife.
 * Position PI: mdeg -> mdps; speed PI: mdps -> mA.
 * Erst nach ruhigem Einschwingen langsam erhoehen.
 */
// #define POSITION_PI_KP_Q16        4192
// #define POSITION_PI_KI_Q16        0

// #define SPEED_PI_KP_Q16           1147
// #define SPEED_PI_KI_Q16           600
#define POSITION_PI_KP_Q16  205887
#define POSITION_PI_KI_Q16  0
#define SPEED_PI_KP_Q16     77     /* controller_design.py: fc 2 Hz, PM 61 deg (vorher 1500) */
#define SPEED_PI_KI_Q16     2      /* controller_design.py (vorher 452), Q16-Aufloesung grob */

#define SPEED_SETPOINT_LIMIT_MDPS 15000
#define CURRENT_SETPOINT_LIMIT_MA 150

/* Vorsteuerung: konstanter Haltestrom gegen das Gewicht der Wippe.
 * Wird zum Ausgang des Drehzahlreglers addiert, damit der I-Anteil nicht erst
 * hochlaufen muss. Wert aus Messung bestimmen (Strom, bei dem die Wippe im
 * Arbeitspunkt gerade schwebt). Muss unter dem Losreissstrom liegen. */
#define MOTION_CURRENT_FEEDFORWARD_MA 59   /* Haltestrom aus MECH-Fit (controller_design.py) */

#if (MOTION_CURRENT_FEEDFORWARD_MA < 0) || (MOTION_CURRENT_FEEDFORWARD_MA >= CURRENT_SETPOINT_LIMIT_MA)
#error "MOTION_CURRENT_FEEDFORWARD_MA must be in [0, CURRENT_SETPOINT_LIMIT_MA)"
#endif

/* Sollwert-Rampe: maximale Aenderung des Positionssollwerts.
 * 2000 mdps bei 10 ms Takt = 20 mdeg pro Schritt (z. B. 40.5 -> 46 Grad in ca. 2.8 s). */
#define MOTION_POSITION_RAMP_RATE_MDPS   2000
#define MOTION_UPDATE_PERIOD_MS          10
#define MOTION_POSITION_RAMP_STEP_MDEG       ((MOTION_POSITION_RAMP_RATE_MDPS * MOTION_UPDATE_PERIOD_MS) / 1000)

static int32_t ramp_towards(int32_t value, int32_t target, int32_t step)
{
    if (target > value)
    {
        return ((target - value) > step) ? (value + step) : target;
    }
    return ((value - target) > step) ? (value - step) : target;
}

bool MOTION_CONTROLLER_INIT(motion_controller_t *inst)
{
    if (inst == NULL)
    {
        return false;
    }

    inst->position_setpoint_mdeg = 0;
    inst->position_target_mdeg = 0;
    inst->position_ramp_initialized = false;
    inst->speed_setpoint_mdps = 0;
    inst->current_setpoint_mA = 0;
    inst->position_error_mdeg = 0;
    inst->position_output_mdps = 0;
    inst->speed_error_mdps = 0;
    inst->speed_output_mA = 0;
    inst->position_setpoint_configured = false;

    return (pi_init(&inst->position_pi, POSITION_PI_KP_Q16, POSITION_PI_KI_Q16, -SPEED_SETPOINT_LIMIT_MDPS, SPEED_SETPOINT_LIMIT_MDPS) == PI_OK) &&
           (pi_init(&inst->speed_pi, SPEED_PI_KP_Q16, SPEED_PI_KI_Q16,
                    /* PI-Grenzen so verschoben, dass Vorsteuerung + PI in
                     * [-CURRENT_SETPOINT_LIMIT_MA, CURRENT_SETPOINT_LIMIT_MA] bleibt. */
                    -CURRENT_SETPOINT_LIMIT_MA - MOTION_CURRENT_FEEDFORWARD_MA,
                    CURRENT_SETPOINT_LIMIT_MA - MOTION_CURRENT_FEEDFORWARD_MA) == PI_OK);
}

void MOTION_CONTROLLER_SET_POSITION_SETPOINT(motion_controller_t *inst,
                                              int32_t position_mdeg)
{
    if (inst != NULL)
    {
        inst->position_target_mdeg = position_mdeg;
        inst->position_setpoint_configured = true;
        /* Rampe beim naechsten UPDATE am Istwinkel neu starten. */
        inst->position_ramp_initialized = false;
        pi_reset(&inst->position_pi, 0);
    }
}

bool MOTION_CONTROLLER_UPDATE(motion_controller_t *inst, const sensor_data_t *sensors)
{
    if ((inst == NULL) || (sensors == NULL) || !sensors->encoder1_valid)
    {
        return false;
    }

    if (!inst->position_setpoint_configured)
    {
        /* Hold the position at startup unless the application sets a target. */
        inst->position_target_mdeg = sensors->angle_mdeg;
        inst->position_setpoint_configured = true;
        inst->position_ramp_initialized = false;
    }
    if (!inst->position_ramp_initialized)
    {
        /* Rampe startet am aktuellen Istwinkel: kein Sollwertsprung. */
        inst->position_setpoint_mdeg = sensors->angle_mdeg;
        inst->position_ramp_initialized = true;
    }
    inst->position_setpoint_mdeg = ramp_towards(inst->position_setpoint_mdeg,
                                                inst->position_target_mdeg,
                                                MOTION_POSITION_RAMP_STEP_MDEG);
    const int32_t position_error_mdeg =
        inst->position_setpoint_mdeg - sensors->angle_mdeg;
    inst->position_error_mdeg = position_error_mdeg;
    /* Kein Totband: ein Totband macht aus der Sollwert-Rampe einen Sprung
     * im Geschwindigkeits-Sollwert (0 -> Kp*Totband). */
    inst->speed_setpoint_mdps =
        pi_update(&inst->position_pi, inst->position_setpoint_mdeg,
                  sensors->angle_mdeg);
    inst->position_output_mdps = inst->speed_setpoint_mdps;
    inst->speed_error_mdps =
        inst->speed_setpoint_mdps - sensors->angle_velocity_mdps;
    inst->speed_output_mA =
        pi_update(&inst->speed_pi, inst->speed_setpoint_mdps,
                  sensors->angle_velocity_mdps);
    inst->current_setpoint_mA =
        inst->speed_output_mA + MOTION_CURRENT_FEEDFORWARD_MA;

    return true;
}
