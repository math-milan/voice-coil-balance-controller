#include "controllers/motion_controller.h"

#include <stddef.h>

#include "controllers/controller_gains_config.h"

/*
 * Positionsregelung mit Zustandsbeobachter und Stoergroessenaufschaltung
 * (Arbeitspaket docs/arbeitspaket-regler-dynamik-lastsprung.md).
 *
 * Vorher: Positions-P -> Drehzahl-P auf der LS-Geschwindigkeit (+ PT1) und ein
 * langsamer Haltestrom-Integrator (+-200 mA). Der Verzug der Geschwindigkeits-
 * schaetzung (~30 ms) begrenzte Kv auf ~0.0006 mA/mdps; eine Last wurde nur
 * ueber den Integrator (Ti ~ 1 s, max. 200 mA) abgefangen. Das war auch die
 * beobachtete "Strombegrenzung bei ~200 mA" (Integrator 200 + Kennlinie ~25
 * + gesaettigter Drehzahl-P ~10 mA).
 *
 * Jetzt (alle 10 ms):
 *   1. Beobachter, Modell aus der SYSID (tools/observer_design.py):
 *        x = [theta, omega, d],  omega' = b (u - i_halte + d) - a1 omega
 *      Messung: Rohwinkel (Blockmittel, ohne IIR), Eingang: der vor D+1 Takten
 *      ausgegebene Strom (Totzeit der Strecke ~20 ms). Stromschaetzer-Form:
 *        x^- = A x^ + B u[k-1-D],   x^ = x^- + L (y - theta^-)
 *   2. Praediktion um MOTION_OBS_PREDICT_SAMPLES Takte mit den schon
 *      ausgegebenen, noch nicht wirksamen Stroemen.
 *   3. u = i_halte(theta) - d^ + Kv (Kp (r - theta^p) + v_ff - omega^p) + Kff v_ff
 *
 * d^ ersetzt den Haltestrom-Integrator: stationaer ist omega^ = 0, also
 * u = i_halte - d^ und damit theta = r. Der Beobachter bekommt den begrenzten
 * Strom; laeuft der Strom in die Grenze, bleibt d^ richtig (kein Windup).
 *
 * Rechnung: Zustaende int64 in Q16, Modell- und Beobachter-Koeffizienten Q24
 * (Vorschlag aus dem Arbeitspaket). Bei 100 Hz ist int64 unkritisch; die
 * 32-Bit-only-Regel gilt fuer den 10-kHz-Stromregler.
 */

/* Begrenzung des Geschwindigkeitssollwerts (Positionsanteil + Rampe).
 * Vorher 15000 (PI_OUT_ABSMAX-Grenze): ein Fehler ueber 0.6 deg sah dann
 * keine hoehere Steifigkeit mehr. */
#define SPEED_SETPOINT_LIMIT_MDPS        MOTION_SPEED_SETPOINT_LIMIT_MDPS
#define CURRENT_SETPOINT_LIMIT_MA        MOTION_CURRENT_LIMIT_MA

/* Haltestrom-Kennlinie ueber dem Winkel (controller_gains_config.h). Der
 * Haltestrom faellt zwischen 42 und 46 deg um ~45 mA (~12 mA/deg). Ein
 * konstanter Wert liess die Wippe nach dem Abheben nach oben weglaufen
 * (Telemetrie 06.12.). Den Rest gleicht d^ aus. */
static const int32_t hold_table_angle_mdeg[] = HOLD_CURRENT_TABLE_ANGLES_MDEG;
static const int32_t hold_table_current_mA[] = HOLD_CURRENT_TABLE_MA;
#define HOLD_TABLE_SIZE ((uint32_t)(sizeof(hold_table_angle_mdeg) / sizeof(hold_table_angle_mdeg[0])))

/* Sollwert-Rampe wartet, wenn die Wippe weiter als dies zurueckliegt
 * (z. B. Haftreibung). */
#define MOTION_RAMP_MAX_LEAD_MDEG        300

/* Sollwert-Rampe: maximale Aenderung des Positionssollwerts.
 * 2000 mdps bei 10 ms Takt = 20 mdeg pro Schritt (z. B. 40.5 -> 46 Grad in ca. 2.8 s). */
#define MOTION_POSITION_RAMP_RATE_MDPS   2000
#define MOTION_UPDATE_PERIOD_MS          10
#define MOTION_POSITION_RAMP_STEP_MDEG   ((MOTION_POSITION_RAMP_RATE_MDPS * MOTION_UPDATE_PERIOD_MS) / 1000)

/* Wertebereiche der Beobachterzustaende: halten alle int64-Produkte mit den
 * Q24-Koeffizienten unter 2^63 (Koeffizienten < 2^32, Zustaende Q16 < 2^37). */
#define OBS_VELOCITY_LIMIT_MDPS          1000000
#define OBS_LOAD_LIMIT_MA                4000
#define OBS_INNOVATION_LIMIT_MDEG        30000

#define Q16_ONE                          ((int64_t)1 << 16)
#define Q24_ROUND                        ((int64_t)1 << 23)

#if (MOTION_OBS_PREDICT_SAMPLES < 0) || (MOTION_OBS_PREDICT_SAMPLES > MOTION_OBS_DELAY_SAMPLES)
#error "MOTION_OBS_PREDICT_SAMPLES must be 0..MOTION_OBS_DELAY_SAMPLES"
#endif

/* x * c / 2^24, gerundet; |x| < 2^37, |c| < 2^32 (siehe Grenzen oben).
 * Die Koeffizienten sind int64, weil A23/B2 (~112 mdps/mA in Q24) schon nahe
 * an INT32_MAX liegen. */
static int64_t mul_q24(int64_t x, int64_t c)
{
    const int64_t p = x * c;

    return (p >= 0) ? ((p + Q24_ROUND) >> 24) : -((-p + Q24_ROUND) >> 24);
}

static int64_t clamp_i64(int64_t v, int64_t limit)
{
    if (v > limit)
    {
        return limit;
    }
    if (v < -limit)
    {
        return -limit;
    }
    return v;
}

static int32_t clamp_i32(int32_t v, int32_t limit)
{
    if (v > limit)
    {
        return limit;
    }
    if (v < -limit)
    {
        return -limit;
    }
    return v;
}

static int32_t q16_to_i32(int64_t v)
{
    return (int32_t)((v >= 0) ? ((v + (Q16_ONE / 2)) >> 16) : -((-v + (Q16_ONE / 2)) >> 16));
}

/* Ein Modellschritt x <- A x + B u (u in mA, ohne Haltestrom). */
static void observer_propagate(int64_t *angle, int64_t *velocity, int64_t load, int32_t u_mA)
{
    const int64_t u_q16 = (int64_t)u_mA * Q16_ONE;
    const int64_t a = *angle + mul_q24(*velocity, MOTION_OBS_A12_Q24) +
                      mul_q24(load, MOTION_OBS_A13_Q24) + mul_q24(u_q16, MOTION_OBS_B1_Q24);
    const int64_t v = mul_q24(*velocity, MOTION_OBS_A22_Q24) +
                      mul_q24(load, MOTION_OBS_A23_Q24) + mul_q24(u_q16, MOTION_OBS_B2_Q24);

    *angle = a;
    *velocity = clamp_i64(v, (int64_t)OBS_VELOCITY_LIMIT_MDPS * Q16_ONE);
}

/* Beobachter in Ruhe am Winkel angle_mdeg, mit Laststrom so, dass der
 * Regler gerade input_mA (ohne Haltestrom) ausgibt. */
static void observer_reset(motion_controller_t *inst, int32_t angle_mdeg, int32_t input_mA)
{
    uint32_t i;

    input_mA = clamp_i32(input_mA, OBS_LOAD_LIMIT_MA);
    inst->obs_angle_q16 = (int64_t)angle_mdeg * Q16_ONE;
    inst->obs_velocity_q16 = 0;
    inst->obs_load_q16 = -(int64_t)input_mA * Q16_ONE;
    for (i = 0U; i < (uint32_t)(MOTION_OBS_DELAY_SAMPLES + 1); i++)
    {
        inst->obs_input_mA[i] = input_mA;
    }
    inst->obs_velocity_mdps = 0;
    inst->obs_load_mA = input_mA;
    inst->obs_initialized = true;
}

int32_t MOTION_CONTROLLER_HOLD_CURRENT_MA(int32_t angle_mdeg)
{
    uint32_t i;

    if (angle_mdeg <= hold_table_angle_mdeg[0])
    {
        return hold_table_current_mA[0];
    }
    for (i = 1U; i < HOLD_TABLE_SIZE; i++)
    {
        if (angle_mdeg <= hold_table_angle_mdeg[i])
        {
            const int32_t da = hold_table_angle_mdeg[i] - hold_table_angle_mdeg[i - 1U];
            const int32_t di = hold_table_current_mA[i] - hold_table_current_mA[i - 1U];
            return hold_table_current_mA[i - 1U] +
                   (int32_t)(((int64_t)(angle_mdeg - hold_table_angle_mdeg[i - 1U]) * di) / da);
        }
    }
    return hold_table_current_mA[HOLD_TABLE_SIZE - 1U];
}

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
    inst->hold_feedforward_mA = 0;
    inst->obs_initialized = false;
    inst->obs_velocity_mdps = 0;
    inst->obs_load_mA = 0;
    inst->position_setpoint_configured = false;

    /* Die PI-Strukturen tragen nur noch Kp und Kv (EEPROM/CAN-Tuning ueber
     * config_manager); die Grenzen entsprechen den Stellbereichen. */
    return (pi_init(&inst->position_pi, POSITION_PI_KP_Q16, POSITION_PI_KI_Q16,
                    -PI_OUT_ABSMAX, PI_OUT_ABSMAX) == PI_OK) &&
           (pi_init(&inst->speed_pi, SPEED_PI_KP_Q16, SPEED_PI_KI_Q16,
                    -CURRENT_SETPOINT_LIMIT_MA, CURRENT_SETPOINT_LIMIT_MA) == PI_OK);
}

void MOTION_CONTROLLER_START_FROM_CURRENT(motion_controller_t *inst,
                                          int32_t angle_mdeg,
                                          int32_t current_mA)
{
    if (inst == NULL)
    {
        return;
    }
    /* Rampe am Istwinkel neu starten, Beobachter in Ruhe; d^ uebernimmt den
     * Strom des Startmodus, der Sollwert laeuft stetig weiter. */
    inst->position_ramp_initialized = false;
    observer_reset(inst, angle_mdeg, current_mA - MOTION_CONTROLLER_HOLD_CURRENT_MA(angle_mdeg));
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
    }
}

bool MOTION_CONTROLLER_UPDATE(motion_controller_t *inst, const sensor_data_t *sensors)
{
    int64_t angle_p;
    int64_t velocity_p;
    int32_t i;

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
    if (!inst->obs_initialized)
    {
        /* Ohne Uebergabe aus dem Startmodus: in Ruhe, Last 0 (nur Kennlinie). */
        observer_reset(inst, sensors->angle_raw_mdeg, 0);
    }

    /* ---- 1. Beobachter ---------------------------------------------------- */
    {
        int64_t innovation;

        observer_propagate(&inst->obs_angle_q16, &inst->obs_velocity_q16, inst->obs_load_q16,
                           inst->obs_input_mA[MOTION_OBS_DELAY_SAMPLES]);
        innovation = clamp_i64((int64_t)sensors->angle_raw_mdeg * Q16_ONE - inst->obs_angle_q16,
                               (int64_t)OBS_INNOVATION_LIMIT_MDEG * Q16_ONE);
        inst->obs_angle_q16 += mul_q24(innovation, MOTION_OBS_L1_Q24);
        inst->obs_velocity_q16 = clamp_i64(inst->obs_velocity_q16 + mul_q24(innovation, MOTION_OBS_L2_Q24),
                                           (int64_t)OBS_VELOCITY_LIMIT_MDPS * Q16_ONE);
        inst->obs_load_q16 = clamp_i64(inst->obs_load_q16 + mul_q24(innovation, MOTION_OBS_L3_Q24),
                                       (int64_t)OBS_LOAD_LIMIT_MA * Q16_ONE);
    }

    /* ---- 2. Praediktion mit den noch nicht wirksamen Stroemen ------------- */
    angle_p = inst->obs_angle_q16;
    velocity_p = inst->obs_velocity_q16;
    for (i = 0; i < MOTION_OBS_PREDICT_SAMPLES; i++)
    {
        observer_propagate(&angle_p, &velocity_p, inst->obs_load_q16,
                           inst->obs_input_mA[MOTION_OBS_DELAY_SAMPLES - 1 - i]);
    }
    inst->obs_velocity_mdps = q16_to_i32(inst->obs_velocity_q16);
    inst->obs_load_mA = -q16_to_i32(inst->obs_load_q16);

    /* ---- Sollwert-Rampe ---------------------------------------------------- */
    if (!inst->position_ramp_initialized)
    {
        /* Rampe startet am aktuellen Istwinkel: kein Sollwertsprung. */
        inst->position_setpoint_mdeg = sensors->angle_mdeg;
        inst->position_ramp_initialized = true;
    }
    const int32_t previous_setpoint_mdeg = inst->position_setpoint_mdeg;
    {
        int32_t next = ramp_towards(inst->position_setpoint_mdeg, inst->position_target_mdeg,
                                    MOTION_POSITION_RAMP_STEP_MDEG);
        /* Rampe nicht weiter als MOTION_RAMP_MAX_LEAD_MDEG vor der Wippe. */
        if ((next > previous_setpoint_mdeg) && (next > (sensors->angle_mdeg + MOTION_RAMP_MAX_LEAD_MDEG)))
        {
            next = sensors->angle_mdeg + MOTION_RAMP_MAX_LEAD_MDEG;
            if (next < previous_setpoint_mdeg)
            {
                next = previous_setpoint_mdeg;
            }
        }
        else if ((next < previous_setpoint_mdeg) &&
                 (next < (sensors->angle_mdeg - MOTION_RAMP_MAX_LEAD_MDEG)))
        {
            next = sensors->angle_mdeg - MOTION_RAMP_MAX_LEAD_MDEG;
            if (next > previous_setpoint_mdeg)
            {
                next = previous_setpoint_mdeg;
            }
        }
        inst->position_setpoint_mdeg = next;
    }
    /* Geschwindigkeitsvorsteuerung der Sollwert-Rampe. */
    const int32_t ramp_velocity_mdps =
        ((inst->position_setpoint_mdeg - previous_setpoint_mdeg) * 1000) / MOTION_UPDATE_PERIOD_MS;

    /* ---- 3. Regelgesetz ---------------------------------------------------- */
    {
        /* Fehler in Q16 begrenzt: Kp (Q16, < 2^31) * e (< 2^37) bleibt < 2^63. */
        const int64_t e_q16 = clamp_i64((int64_t)inst->position_setpoint_mdeg * Q16_ONE - angle_p,
                                        (int64_t)OBS_INNOVATION_LIMIT_MDEG * Q16_ONE);
        int64_t v_sp_q16;
        int64_t ev_q16;
        int32_t u_fb;
        int32_t u_obs;
        int32_t total;

        inst->position_error_mdeg = q16_to_i32(e_q16);
        v_sp_q16 = ((e_q16 * (int64_t)inst->position_pi.kp) >> 16) + (int64_t)ramp_velocity_mdps * Q16_ONE;
        v_sp_q16 = clamp_i64(v_sp_q16, (int64_t)SPEED_SETPOINT_LIMIT_MDPS * Q16_ONE);
        inst->speed_setpoint_mdps = q16_to_i32(v_sp_q16);
        inst->position_output_mdps = inst->speed_setpoint_mdps;

        ev_q16 = clamp_i64(v_sp_q16 - velocity_p, (int64_t)OBS_VELOCITY_LIMIT_MDPS * Q16_ONE);
        inst->speed_error_mdps = q16_to_i32(ev_q16);
        /* Kv (Q16) * ev (Q16) -> mA in Q32: ev < 2^36, Kv < 2^31 -> < 2^63 erst nach >> 16 */
        u_fb = q16_to_i32((ev_q16 >> 8) * (int64_t)inst->speed_pi.kp >> 8);
        u_fb = clamp_i32(u_fb, 2 * CURRENT_SETPOINT_LIMIT_MA);
        inst->speed_output_mA = u_fb;

        /* Stromvorsteuerung der Rampengeschwindigkeit (Daempfung d/Kt). */
        const int32_t ramp_current_mA =
            (int32_t)mul_q24((int64_t)ramp_velocity_mdps, MOTION_SPEED_FF_Q24);

        const int32_t hold_ff_mA = MOTION_CONTROLLER_HOLD_CURRENT_MA(sensors->angle_mdeg);
        inst->hold_feedforward_mA = hold_ff_mA;

        total = clamp_i32(hold_ff_mA + inst->obs_load_mA + u_fb + ramp_current_mA,
                          CURRENT_SETPOINT_LIMIT_MA);
        inst->current_setpoint_mA = total;

        /* Beobachtereingang: tatsaechlich ausgegebener (begrenzter) Strom
         * ohne Haltestrom. Bei Strombegrenzung bleibt d^ dadurch richtig. */
        u_obs = total - hold_ff_mA;
        for (i = MOTION_OBS_DELAY_SAMPLES; i > 0; i--)
        {
            inst->obs_input_mA[i] = inst->obs_input_mA[i - 1];
        }
        inst->obs_input_mA[0] = u_obs;
    }

    return true;
}
