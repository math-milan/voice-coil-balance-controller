#include "common/pi_controller.h"

#define PI_ROUND    ((int32_t)1 << (PI_GAIN_FRAC - 1U))
#define PI_IN_MAX   ((int32_t)1 << 29)

static int32_t pi_clamp(int32_t v, int32_t lo, int32_t hi)
{
    int32_t r = v;

    if (v > hi)
    {
        r = hi;
    }
    else if (v < lo)
    {
        r = lo;
    }
    else
    {
        /* unveraendert */
    }

    return r;
}

static int32_t pi_abs(int32_t v)
{
    return (v < 0) ? -v : v;    /* nur fuer begrenzte Werte (|v| <= 2^30) */
}

static int32_t pi_saturating_add(int32_t a, int32_t b)
{
    if (b > 0)
    {
        if (a > (INT32_MAX - b))
        {
            return INT32_MAX;
        }
    }
    else if (b < 0)
    {
        if (a < (INT32_MIN - b))
        {
            return INT32_MIN;
        }
    }

    return a + b;
}

static int32_t pi_saturating_sub(int32_t a, int32_t b)
{
    if (b > 0)
    {
        if (a < (INT32_MIN + b))
        {
            return INT32_MIN;
        }
    }
    else if (b < 0)
    {
        if (a > (INT32_MAX + b))
        {
            return INT32_MAX;
        }
    }

    return a - b;
}

pi_status_t pi_init(pi_ctrl_t *p, int32_t kp, int32_t ki, int32_t out_min, int32_t out_max)
{
    pi_status_t status = PI_ERR_PARAM;

    if ((p != NULL) && (kp >= 0) && (ki >= 0) && (out_min < out_max))
    {
        status = PI_ERR_RANGE;

        if ((out_min >= -PI_OUT_ABSMAX) && (out_max <= PI_OUT_ABSMAX))
        {
            const int32_t m = (pi_abs(out_min) > pi_abs(out_max)) ? pi_abs(out_min) : pi_abs(out_max);
            const int32_t i_lim = m * ((int32_t)1 << PI_GAIN_FRAC);
            const int32_t head_p = (INT32_MAX - PI_ROUND) - i_lim;   /* Platz fuer kp*e */
            const int32_t head_i = INT32_MAX - i_lim;                /* Platz fuer ki*e */
            const int32_t e_p = (kp > 0) ? (head_p / kp) : INT32_MAX;
            const int32_t e_i = (ki > 0) ? (head_i / ki) : INT32_MAX;
            const int32_t e_lim = (e_p < e_i) ? e_p : e_i;

            if (e_lim >= 1)
            {
                p->kp      = kp;
                p->ki      = ki;
                p->out_min = out_min;
                p->out_max = out_max;
                p->i_lim   = i_lim;
                p->e_lim   = e_lim;
                p->integ   = 0;
                status = PI_OK;
            }
        }
    }

    return status;
}

void pi_reset(pi_ctrl_t *p, int32_t value)
{
    const int32_t v = pi_clamp(value, p->out_min, p->out_max);

    p->integ = v * ((int32_t)1 << PI_GAIN_FRAC);
}

pi_status_t pi_set_gains(pi_ctrl_t *p, int32_t kp, int32_t ki)
{
    pi_status_t status = PI_ERR_PARAM;

    if ((p != NULL) && (kp >= 0) && (ki >= 0))
    {
        const int32_t m       = (pi_abs(p->out_min) > pi_abs(p->out_max)) ? pi_abs(p->out_min) : pi_abs(p->out_max);
        const int32_t i_lim   = m * ((int32_t)1 << PI_GAIN_FRAC);
        const int32_t head_p  = (INT32_MAX - PI_ROUND) - i_lim;   /* Platz fuer kp*e */
        const int32_t head_i  = INT32_MAX - i_lim;                /* Platz fuer ki*e */
        const int32_t e_p     = (kp > 0) ? (head_p / kp) : INT32_MAX;
        const int32_t e_i     = (ki > 0) ? (head_i / ki) : INT32_MAX;
        const int32_t e_lim   = (e_p < e_i) ? e_p : e_i;

        status = PI_ERR_RANGE;

        if (e_lim >= 1)
        {
            p->kp    = kp;
            p->ki    = ki;
            p->i_lim = i_lim;
            p->e_lim = e_lim;
            status   = PI_OK;
        }
    }

    return status;
}

int32_t pi_update(pi_ctrl_t *p, int32_t setpoint, int32_t measurement)
{
    const int32_t r   = pi_clamp(setpoint, -PI_IN_MAX, PI_IN_MAX);
    const int32_t y   = pi_clamp(measurement, -PI_IN_MAX, PI_IN_MAX);
    const int32_t e   = pi_clamp(r + (-y), -p->e_lim, p->e_lim);
    const int32_t tmp = pi_clamp(pi_saturating_add(p->integ, p->ki * e),
                                 -p->i_lim, p->i_lim);
    int32_t acc = pi_saturating_add(p->kp * e, tmp);
    int32_t out;

    acc = (acc >= 0) ? pi_saturating_add(acc, PI_ROUND)
                     : pi_saturating_sub(acc, PI_ROUND);
    out = acc >> PI_GAIN_FRAC;

    /* Anti-Windup: Integrator nur uebernehmen, wenn der Ausgang nicht
     * in Richtung des Fehlers weiter gesättigt ist. */
    if (out > p->out_max)
    {
        out = p->out_max;
        if (e <= 0)
        {
            p->integ = tmp;
        }
    }
    else if (out < p->out_min)
    {
        out = p->out_min;
        if (e >= 0)
        {
            p->integ = tmp;
        }
    }
    else
    {
        p->integ = tmp;
    }

    return out;
}

int32_t pi_get_error_limit(const pi_ctrl_t *p)
{
    return p->e_lim;
}
