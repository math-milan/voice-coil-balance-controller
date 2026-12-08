#include "controllers/motion_controller.h"

#include <stddef.h>

#include "common/calibration_config.h"
#include "controllers/controller_gains_config.h"
#include "controllers/motion_timing_config.h"

/*
 * Positionsregelung mit Zustandsbeobachter und Stoergroessenaufschaltung
 * (docs/arbeitspaket-regler-dynamik-lastsprung.md, Umstellung auf 1 kHz:
 * docs/arbeitspaket-bandbreite-5x-code.md C4/C5).
 *
 * Bis 12/2026: 100 Hz im Vordergrund, Kaskade Kv * (Kp * e + v_ff - omega^p).
 * Jetzt (alle 1/MOTION_FS_HZ im Motion-Interrupt):
 *   1. Beobachter, Modell aus der SYSID (tools/observer_design.py):
 *        x = [theta, omega, d],  omega' = b (u - i_halte + d) - a1 omega
 *      Messung: Rohwinkel (1-ms-Blockmittel, ohne IIR), Eingang: der vor D+1
 *      Takten ausgegebene Strom. Stromschaetzer-Form:
 *        x^- = A x^ + B u[k-1-D],   x^ = x^- + L (y - theta^-)
 *   2. Praediktion um MOTION_OBS_PREDICT_SAMPLES Takte mit den schon
 *      ausgegebenen, noch nicht wirksamen Stroemen.
 *   3. i = i_halte(theta^) - d^ + Kp_i (r - theta^p) - Kd (omega^p - v_ff) + Kff v_ff
 *
 * Kp_i und Kd wirken direkt auf den Strom (keine Geschwindigkeitsbegrenzung
 * mehr dazwischen); es bleibt nur die Strombegrenzung
 * [MOTION_CURRENT_MIN_MA, MOTION_CURRENT_MAX_MA]. Der Beobachter bekommt den
 * begrenzten Strom; laeuft der Strom in die Grenze, bleibt d^ richtig (kein
 * Windup). Stationaer ist omega^ = 0, also i = i_halte - d^ und theta = r.
 *
 * Rechnung: Zustaende int64 in Q16, Koeffizienten im Q-Format MOTION_OBS_Q
 * (24, optional 30 mit geteilter Multiplikation). Ueberlaufnachweis bei den
 * Grenzen unten. Laufzeit ~30 int64-Multiplikationen (WCET per DWT im
 * Task-Scheduler, Budget MOTION_WCET_BUDGET_US).
 */

/* Haltestrom-Kennlinie ueber dem Winkel (controller_gains_config.h). Der
 * Haltestrom faellt zwischen 42 und 46 deg um ~45 mA (~12 mA/deg). Den Rest
 * gleicht d^ aus. Ausgewertet an theta^ (kein IIR-Verzug im Regelpfad). */
static const int32_t hold_table_angle_mdeg[] = HOLD_CURRENT_TABLE_ANGLES_REL_MDEG;
static const int32_t hold_table_current_mA[] = HOLD_CURRENT_TABLE_MA;
#define HOLD_TABLE_SIZE ((uint32_t)(sizeof(hold_table_angle_mdeg) / sizeof(hold_table_angle_mdeg[0])))

/* Sollwert-Rampe wartet, wenn theta^ weiter als dies zurueckliegt
 * (z. B. Haftreibung). */
#define MOTION_RAMP_MAX_LEAD_MDEG        300

/* Sollwert-Rampe: maximale Aenderung des Positionssollwerts (z. B. 40.5 ->
 * 46 Grad in ca. 2.8 s). Schritt je Takt in Q16 mdeg: 2000 mdps bei 1 kHz
 * sind 2 mdeg; bei anderen Raten ist der Schritt kein ganzes mdeg. */
#define MOTION_POSITION_RAMP_RATE_MDPS   2000
#define MOTION_POSITION_RAMP_STEP_Q16    \
    (((int64_t)MOTION_POSITION_RAMP_RATE_MDPS * Q16_ONE) / (int64_t)MOTION_FS_HZ)

/* Wertebereiche der Zustaende. Ueberlaufnachweis (|Produkt| < 2^63):
 *   Beobachter Q24: Zustaende Q16 |v| < 2^36 (1e6 mdps), |d| < 2^28,
 *     Innovation < 2^31, Koeffizienten < 2^31 (L2 = 1.07e9) -> < 2^62.
 *   Beobachter Q30: geteilte Multiplikation (mul_q), Teilprodukte < 2^58.
 *   Kp_i (Q16, < 2^31) * e (Q16, |e| < 2^31)         -> < 2^62.
 *   Kd (Q16, < 2^31) * (ev >> 8) (|ev| < 2^36 -> 2^28) -> < 2^59.
 * Die Gains sind zusaetzlich auf 5x Auslegung begrenzt (runtime_config). */
#define OBS_VELOCITY_LIMIT_MDPS          1000000
#define OBS_LOAD_LIMIT_MA                4000
#define OBS_INNOVATION_LIMIT_MDEG        30000
#define CTRL_ERROR_LIMIT_MDEG            30000

#define Q16_ONE                          ((int64_t)1 << 16)

#if (MOTION_OBS_PREDICT_SAMPLES < 0) || (MOTION_OBS_PREDICT_SAMPLES > MOTION_OBS_DELAY_SAMPLES)
#error "MOTION_OBS_PREDICT_SAMPLES must be 0..MOTION_OBS_DELAY_SAMPLES"
#endif

/* x * c / 2^MOTION_OBS_Q, gerundet. Die Koeffizienten sind int64, weil
 * A23/B2/L2 (Q24 ~2^28..2^30) nahe an bzw. (Q30) ueber INT32_MAX liegen. */
static int64_t mul_q(int64_t x, int64_t c)
{
#if MOTION_OBS_Q <= 24
    const int64_t round = (int64_t)1 << (MOTION_OBS_Q - 1);
    const int64_t p = x * c;

    return (p >= 0) ? ((p + round) >> MOTION_OBS_Q) : -((-p + round) >> MOTION_OBS_Q);
#else
    /* Q30: x = xh * 2^16 + xl (0 <= xl < 2^16), damit kein Teilprodukt 2^63
     * erreicht: |xh| < 2^21, |c| < 2^37 -> 2^58; xl * c < 2^53. */
    const int64_t xh = x / Q16_ONE;
    const int64_t xl = x - (xh * Q16_ONE);
    const int64_t hi = xh * c;
    const int64_t lo = xl * c;
    const int64_t hi_int = hi / ((int64_t)1 << (MOTION_OBS_Q - 16));
    const int64_t hi_rem = hi - (hi_int * ((int64_t)1 << (MOTION_OBS_Q - 16)));
    const int64_t rest = (hi_rem * Q16_ONE) + lo;

    return hi_int + (rest / ((int64_t)1 << MOTION_OBS_Q));
#endif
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

static int32_t clamp_range_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v > hi)
    {
        return hi;
    }
    if (v < lo)
    {
        return lo;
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
    const int64_t a = *angle + mul_q(*velocity, MOTION_OBS_A12) +
                      mul_q(load, MOTION_OBS_A13) + mul_q(u_q16, MOTION_OBS_B1);
    const int64_t v = mul_q(*velocity, MOTION_OBS_A22) +
                      mul_q(load, MOTION_OBS_A23) + mul_q(u_q16, MOTION_OBS_B2);

    *angle = a;
    *velocity = clamp_i64(v, (int64_t)OBS_VELOCITY_LIMIT_MDPS * Q16_ONE);
}

void MOTION_CONTROLLER_OBSERVER_RESET(motion_controller_t *inst, int32_t angle_mdeg, int32_t input_mA)
{
    uint32_t i;

    if (inst == NULL)
    {
        return;
    }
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

int32_t MOTION_CONTROLLER_HOLD_CURRENT_MA(const motion_controller_t *inst, int32_t abs_angle_mdeg)
{
    /* Tabelle relativ zum Nullpunkt. |Winkel|, |Nullpunkt| <= 360 deg: kein Ueberlauf. */
    const int32_t angle_mdeg =
        abs_angle_mdeg - ((inst != NULL) ? inst->zero_angle_mdeg : CAL_ZERO_ANGLE_MDEG);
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

static int64_t ramp_towards_q16(int64_t value, int64_t target, int64_t step)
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

    inst->position_setpoint_q16 = 0;
    inst->position_target_mdeg = 0;
    inst->position_ramp_initialized = false;
    inst->velocity_feedforward_mdps = 0;
    inst->current_setpoint_mA = 0;
    inst->position_error_mdeg = 0;
    inst->u_p_mA = 0;
    inst->u_d_mA = 0;
    inst->hold_feedforward_mA = 0;
    inst->obs_angle_q16 = 0;
    inst->obs_velocity_q16 = 0;
    inst->obs_load_q16 = 0;
    inst->obs_initialized = false;
    inst->obs_velocity_mdps = 0;
    inst->obs_load_mA = 0;
    inst->position_setpoint_configured = false;
    inst->zero_angle_mdeg = CAL_ZERO_ANGLE_MDEG;
    inst->diag_seq = 0U;
    inst->update_count = 0U;
    {
        static const motion_diag_t zero = { 0 };
        inst->diag = zero;
    }

    /* Die pi_ctrl_t-Strukturen tragen nur Kp_i und Kd (EEPROM/CAN-Tuning ueber
     * config_manager); Ausgangsgrenzen nur fuer pi_init. */
    return (pi_init(&inst->stiffness_gain, MOTION_KP_I_Q16, MOTION_KI_UNUSED_Q16,
                    -PI_OUT_ABSMAX, PI_OUT_ABSMAX) == PI_OK) &&
           (pi_init(&inst->damping_gain, MOTION_KD_Q16, MOTION_KI_UNUSED_Q16,
                    -PI_OUT_ABSMAX, PI_OUT_ABSMAX) == PI_OK);
}

void MOTION_CONTROLLER_START_FROM_CURRENT(motion_controller_t *inst,
                                          int32_t angle_mdeg,
                                          int32_t current_mA)
{
    if (inst == NULL)
    {
        return;
    }
    /* Rampe an theta^ neu starten, Beobachter in Ruhe; d^ uebernimmt den
     * Strom des Startmodus, der Sollwert laeuft stetig weiter. */
    inst->position_ramp_initialized = false;
    MOTION_CONTROLLER_OBSERVER_RESET(inst, angle_mdeg,
                                     current_mA - MOTION_CONTROLLER_HOLD_CURRENT_MA(inst, angle_mdeg));
}

void MOTION_CONTROLLER_SET_ZERO_ANGLE(motion_controller_t *inst, int32_t zero_angle_mdeg)
{
    if (inst != NULL)
    {
        inst->zero_angle_mdeg = zero_angle_mdeg;
    }
}

void MOTION_CONTROLLER_SET_POSITION_SETPOINT(motion_controller_t *inst,
                                              int32_t position_mdeg)
{
    if (inst != NULL)
    {
        inst->position_target_mdeg = position_mdeg;
        inst->position_setpoint_configured = true;
        /* Rampe beim naechsten UPDATE an theta^ neu starten. */
        inst->position_ramp_initialized = false;
    }
}

void MOTION_CONTROLLER_OBSERVER_INPUT(motion_controller_t *inst, int32_t u_mA)
{
    int32_t i;

    if (inst == NULL)
    {
        return;
    }
    for (i = MOTION_OBS_DELAY_SAMPLES; i > 0; i--)
    {
        inst->obs_input_mA[i] = inst->obs_input_mA[i - 1];
    }
    inst->obs_input_mA[0] = u_mA;
}

int32_t MOTION_CONTROLLER_LAW_STEP(motion_controller_t *inst, int32_t y_mdeg,
                                   int64_t r_q16, int32_t v_ff_mdps)
{
    int64_t angle_p;
    int64_t velocity_p;
    int32_t i;

    if (inst == NULL)
    {
        return 0;
    }

    /* ---- 1. Beobachter ---------------------------------------------------- */
    {
        int64_t innovation;

        observer_propagate(&inst->obs_angle_q16, &inst->obs_velocity_q16, inst->obs_load_q16,
                           inst->obs_input_mA[MOTION_OBS_DELAY_SAMPLES]);
        innovation = clamp_i64((int64_t)y_mdeg * Q16_ONE - inst->obs_angle_q16,
                               (int64_t)OBS_INNOVATION_LIMIT_MDEG * Q16_ONE);
        inst->obs_angle_q16 += mul_q(innovation, MOTION_OBS_L1);
        inst->obs_velocity_q16 = clamp_i64(inst->obs_velocity_q16 + mul_q(innovation, MOTION_OBS_L2),
                                           (int64_t)OBS_VELOCITY_LIMIT_MDPS * Q16_ONE);
        inst->obs_load_q16 = clamp_i64(inst->obs_load_q16 + mul_q(innovation, MOTION_OBS_L3),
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

    /* ---- 3. Regelgesetz (ohne Haltestrom) --------------------------------- */
    {
        const int64_t e_q16 = clamp_i64(r_q16 - angle_p, (int64_t)CTRL_ERROR_LIMIT_MDEG * Q16_ONE);
        const int64_t ev_q16 = clamp_i64(velocity_p - ((int64_t)v_ff_mdps * Q16_ONE),
                                         (int64_t)OBS_VELOCITY_LIMIT_MDPS * Q16_ONE);
        /* Kp_i (Q16) * e (Q16) -> mA in Q32. */
        const int64_t u_p_q16 = (e_q16 * (int64_t)inst->stiffness_gain.kp) / Q16_ONE;
        /* Kd (Q16) * ev (Q16) -> mA in Q32, ev vorher um 8 Bit geschoben. */
        const int64_t u_d_q16 = -(((ev_q16 / 256) * (int64_t)inst->damping_gain.kp) / 256);
        /* Stromvorsteuerung der Rampengeschwindigkeit (Daempfung d/Kt). */
        const int32_t u_ff_mA = (int32_t)mul_q((int64_t)v_ff_mdps, MOTION_SPEED_FF_Q);
        const int32_t range = 2 * (MOTION_CURRENT_MAX_MA - MOTION_CURRENT_MIN_MA);

        inst->position_error_mdeg = q16_to_i32(e_q16);
        inst->u_p_mA = clamp_i32(q16_to_i32(u_p_q16), range);
        inst->u_d_mA = clamp_i32(q16_to_i32(u_d_q16), range);

        return inst->obs_load_mA + inst->u_p_mA + inst->u_d_mA + u_ff_mA;
    }
}

bool MOTION_CONTROLLER_UPDATE(motion_controller_t *inst, const sensor_data_t *sensors)
{
    int32_t y_mdeg;
    int32_t theta_mdeg;
    int32_t hold_ff_mA;
    int32_t total;

    if ((inst == NULL) || (sensors == NULL) || !sensors->angle_raw_valid)
    {
        return false;
    }
    y_mdeg = sensors->angle_raw_mdeg;

    if (!inst->obs_initialized)
    {
        /* Ohne Uebergabe aus dem Startmodus: in Ruhe, Last 0 (nur Kennlinie). */
        MOTION_CONTROLLER_OBSERVER_RESET(inst, y_mdeg, 0);
    }
    if (!inst->position_setpoint_configured)
    {
        /* Hold the position at startup unless the application sets a target. */
        inst->position_target_mdeg = y_mdeg;
        inst->position_setpoint_configured = true;
        inst->position_ramp_initialized = false;
    }

    /* ---- Sollwert-Rampe (Q16), Vorsprung gegen theta^ begrenzt ----------- */
    {
        const int64_t previous = inst->position_setpoint_q16;
        const int64_t lead = (int64_t)MOTION_RAMP_MAX_LEAD_MDEG * Q16_ONE;
        int64_t next;

        if (!inst->position_ramp_initialized)
        {
            /* Rampe startet an theta^: kein Sollwertsprung. */
            inst->position_setpoint_q16 = inst->obs_angle_q16;
            inst->position_ramp_initialized = true;
            inst->velocity_feedforward_mdps = 0;
            next = inst->position_setpoint_q16;
        }
        else
        {
            next = ramp_towards_q16(previous, (int64_t)inst->position_target_mdeg * Q16_ONE,
                                    MOTION_POSITION_RAMP_STEP_Q16);
            if ((next > previous) && (next > (inst->obs_angle_q16 + lead)))
            {
                next = inst->obs_angle_q16 + lead;
                if (next < previous)
                {
                    next = previous;
                }
            }
            else if ((next < previous) && (next < (inst->obs_angle_q16 - lead)))
            {
                next = inst->obs_angle_q16 - lead;
                if (next > previous)
                {
                    next = previous;
                }
            }
            /* Geschwindigkeitsvorsteuerung = tatsaechlicher Rampenschritt * FS
             * (gleich der Rate, solange die Rampe laeuft). */
            inst->velocity_feedforward_mdps = q16_to_i32((next - previous) * (int64_t)MOTION_FS_HZ);
        }
        inst->position_setpoint_q16 = next;
    }

    /* ---- Beobachter + Regelgesetz, Haltestrom, Begrenzung ----------------- */
    total = MOTION_CONTROLLER_LAW_STEP(inst, y_mdeg, inst->position_setpoint_q16,
                                       inst->velocity_feedforward_mdps);
    theta_mdeg = q16_to_i32(inst->obs_angle_q16);
    hold_ff_mA = MOTION_CONTROLLER_HOLD_CURRENT_MA(inst, theta_mdeg);
    inst->hold_feedforward_mA = hold_ff_mA;
    total = clamp_range_i32(hold_ff_mA + total, MOTION_CURRENT_MIN_MA, MOTION_CURRENT_MAX_MA);
    inst->current_setpoint_mA = total;

    /* Beobachtereingang: tatsaechlich ausgegebener (begrenzter) Strom ohne
     * Haltestrom. Bei Strombegrenzung bleibt d^ dadurch richtig. */
    MOTION_CONTROLLER_OBSERVER_INPUT(inst, total - hold_ff_mA);

    /* ---- Diagnose fuer den Vordergrund (Seqlock) -------------------------- */
    inst->update_count++;
    inst->diag_seq++;
    __asm__ volatile ("" ::: "memory");
    inst->diag.position_setpoint_mdeg = q16_to_i32(inst->position_setpoint_q16);
    inst->diag.position_target_mdeg = inst->position_target_mdeg;
    inst->diag.velocity_feedforward_mdps = inst->velocity_feedforward_mdps;
    inst->diag.current_setpoint_mA = total;
    inst->diag.position_error_mdeg = inst->position_error_mdeg;
    inst->diag.u_p_mA = inst->u_p_mA;
    inst->diag.u_d_mA = inst->u_d_mA;
    inst->diag.hold_feedforward_mA = hold_ff_mA;
    inst->diag.obs_angle_mdeg = theta_mdeg;
    inst->diag.obs_velocity_mdps = inst->obs_velocity_mdps;
    inst->diag.obs_load_mA = inst->obs_load_mA;
    inst->diag.update_count = inst->update_count;
    __asm__ volatile ("" ::: "memory");
    inst->diag_seq++;

    return true;
}

void MOTION_CONTROLLER_GET_DIAG(const motion_controller_t *inst, motion_diag_t *out)
{
    uint32_t seq;

    if ((inst == NULL) || (out == NULL))
    {
        return;
    }
    /* Der Motion-Interrupt unterbricht den Leser, nie umgekehrt: bei
     * ungeradem oder geaendertem Zaehler erneut lesen. */
    do
    {
        seq = inst->diag_seq;
        __asm__ volatile ("" ::: "memory");
        *out = *(const motion_diag_t *)&inst->diag;
        __asm__ volatile ("" ::: "memory");
    } while (((seq & 1U) != 0U) || (seq != inst->diag_seq));
}
