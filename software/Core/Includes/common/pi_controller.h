/**
 * pi.h - PI-Regler, rein 32-Bit-Integer (kein float, kein int64_t)
 *
 * Diskretisierung (Vorwaerts-Euler):
 *   e[n]     = soll[n] + (-ist[n])
 *   integ   += ki * e[n]                 ki = Ki * Ts   (Q16)
 *   u[n]     = (kp * e[n] + integ) >> 16 kp in Q16
 *
 * - Verstaerkungen in Q16 (PI_GAIN_FRAC), nur >= 0
 *     kp_q16 = round(Kp * 65536),  ki_q16 = round(Ki * Ts * 65536)
 * - Ausgang wird auf [out_min, out_max] begrenzt (z.B. PWM-Duty)
 * - Anti-Windup: bedingte Integration (Integrator friert ein, solange der Ausgang
 *   in Richtung des Fehlers saturiert ist) plus Integratorbegrenzung
 * - Ueberlaufschutz per Konstruktion: pi_init() berechnet aus den Verstaerkungen
 *   den maximal zulaessigen Betrag des Fehlers (e_lim); der Fehler wird darauf
 *   begrenzt. Akkumulator und Stellgroesse werden zusätzlich saturierend
 *   zusammengezählt, damit keine 32-Bit-Zwischenergebnisse umbrechen.
 * - Eingaenge (soll, ist) werden auf +-2^29 begrenzt, typisch sind ADC-Werte
 * - Das Update enthaelt keine Subtraktion und keine Multiplikation mit 64 Bit
 */
#ifndef PI_H
#define PI_H

#include <stdint.h>
#include <stddef.h>

#define PI_GAIN_FRAC    (16U)
#define PI_OUT_ABSMAX   ((int32_t)1 << (30U - PI_GAIN_FRAC))   /* max. |out_min|, |out_max| = 16384 */

typedef enum
{
    PI_OK        = 0,
    PI_ERR_PARAM = 1,       /* NULL, negative Verstaerkung, out_min >= out_max */
    PI_ERR_RANGE = 2        /* Ausgangsgrenzen zu gross oder Verstaerkungen lassen keinen Fehlerbereich */
} pi_status_t;

typedef struct
{
    int32_t kp;             /* Q16 */
    int32_t ki;             /* Q16, = Ki*Ts */
    int32_t out_min;
    int32_t out_max;
    int32_t i_lim;          /* Betragsgrenze Integrator (Q16) */
    int32_t e_lim;          /* max. |Fehler| */
    int32_t integ;          /* Integrator (Q16) */
} pi_ctrl_t;

pi_status_t pi_init(pi_ctrl_t *p, int32_t kp, int32_t ki, int32_t out_min, int32_t out_max);

/* Integrator so setzen, dass der Regler bei e = 0 gerade "value" ausgibt (stossfreies Einschalten). */
void pi_reset(pi_ctrl_t *p, int32_t value);

/* RUNTIME-CONFIGURATION: Verstaerkungen (Q16) zur Laufzeit aendern.
 * Der Integrator und die Ausgangs-
 * grenzen bleiben erhalten; nur kp/ki sowie die abgeleiteten Grenzen (i_lim,
 * e_lim) werden neu berechnet. Rueckgabe wie pi_init(). Wird fuer das Tuning
 * ueber CAN (Rahmen 0x210) verwendet. */
pi_status_t pi_set_gains(pi_ctrl_t *p, int32_t kp, int32_t ki);

/* Ein Regelschritt. Rueckgabe: Stellgroesse in [out_min, out_max]. */
int32_t pi_update(pi_ctrl_t *p, int32_t setpoint, int32_t measurement);

/* Maximal zulaessiger Betrag des Fehlers (darueber wird begrenzt). */
int32_t pi_get_error_limit(const pi_ctrl_t *p);

#endif /* PI_H */
