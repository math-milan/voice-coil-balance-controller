#include "common/filter.h"

#define IIR_ROUND       ((int32_t)1 << (IIR_COEF_FRAC - 1U))
#define IIR_COEF_ABSMAX ((int32_t)1 << 27)   /* je Koeffizient; Summe aus 9 Termen bleibt < 2^31 */

static int32_t iir_clamp(int32_t v, int32_t limit)
{
    int32_t r = v;

    if (v > limit)
    {
        r = limit;
    }
    else if (v < -limit)
    {
        r = -limit;
    }
    else
    {
        /* unveraendert */
    }

    return r;
}

static int32_t iir_abs(int32_t v)
{
    return (v < 0) ? -v : v;   /* v ist durch IIR_COEF_ABSMAX begrenzt */
}

iir_status_t iir_init(iir_filter_t *f, uint8_t order, const int32_t *b, const int32_t *a)
{
    iir_status_t status = IIR_ERR_PARAM;

    if ((f != NULL) && (b != NULL) && (a != NULL) &&
        (order >= 1U) && (order <= IIR_MAX_ORDER))
    {
        int32_t sum = iir_abs(b[0]);
        uint8_t i;
        uint8_t ok = (sum <= IIR_COEF_ABSMAX) ? 1U : 0U;

        for (i = 1U; i <= order; i++)
        {
            if ((iir_abs(b[i]) > IIR_COEF_ABSMAX) || (iir_abs(a[i]) > IIR_COEF_ABSMAX))
            {
                ok = 0U;
            }
        }

        if (ok != 0U)
        {
            /* Worst case: alle Terme mit Maximalbetrag und passendem Vorzeichen */
            for (i = 1U; i <= order; i++)
            {
                sum += iir_abs(b[i]) + iir_abs(a[i]);
            }

            f->order = order;
            f->b     = b;
            f->a     = a;
            f->limit = (sum > 0) ? ((INT32_MAX - IIR_ROUND) / sum) : 0;

            if (f->limit >= 1)
            {
                iir_reset(f, 0);
                status = IIR_OK;
            }
            else
            {
                status = IIR_ERR_RANGE;
            }
        }
    }

    return status;
}

void iir_reset(iir_filter_t *f, int32_t value)
{
    const int32_t v = iir_clamp(value, f->limit);
    uint8_t i;

    /* Eingeschwungener Zustand bei konstantem x = y = v:
     * s[i] = sum_{j>i}(b[j] - a[j]) * v    (0-basiert, s[order-1] = (b[order]-a[order])*v) */
    f->s[f->order - 1U] = (f->b[f->order] - f->a[f->order]) * v;

    for (i = (uint8_t)(f->order - 1U); i > 0U; i--)
    {
        f->s[i - 1U] = f->s[i] + ((f->b[i] - f->a[i]) * v);
    }
}

int32_t iir_update(iir_filter_t *f, int32_t in)
{
    const int32_t xin = iir_clamp(in, f->limit);
    int32_t acc = (f->b[0] * xin) + f->s[0];
    int32_t out;
    uint8_t i;

    acc += IIR_ROUND;
    acc >>= IIR_COEF_FRAC;              /* arithmetischer Shift (GCC/ARM: ok) */
    out = iir_clamp(acc, f->limit);

    for (i = 0U; i < (uint8_t)(f->order - 1U); i++)
    {
        f->s[i] = f->s[i + 1U] + (f->b[i + 1U] * xin) - (f->a[i + 1U] * out);
    }
    f->s[f->order - 1U] = (f->b[f->order] * xin) - (f->a[f->order] * out);

    return out;
}

int32_t iir_get_limit(const iir_filter_t *f)
{
    return f->limit;
}
