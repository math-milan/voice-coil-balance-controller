/**
 * iir.h - IIR-Filter variabler Ordnung (1 oder 2), rein 32-Bit-Integer
 *
 * Direktform II transponiert:
 *   y[n]   = b[0]*x[n] + s[0]
 *   s[0]   = s[1] + b[1]*x[n] - a[1]*y[n]          (nur Ordnung 2)
 *   s[N-1] = b[N]*x[n] - a[N]*y[N]
 *
 * - Koeffizienten in Q14 (IIR_COEF_FRAC), a[0] wird ignoriert (= 1.0)
 * - Akkumulator int32_t, kein int64_t
 * - Zustand liegt im Struct (IIR_MAX_ORDER Worte), kein Buffer vom Aufrufer noetig
 * - b, a: const int32_t[order+1] vom Aufrufer (kann im Flash liegen, muss gueltig bleiben)
 * - Ueberlaufschutz per Konstruktion: iir_init() berechnet aus den Koeffizienten
 *   den maximal zulaessigen Betrag fuer Ein-/Ausgang (limit). Eingang und Ausgang
 *   werden auf +-limit begrenzt, der Akku kann nie ueberlaufen.
 *   Abfrage mit iir_get_limit().
 *
 * Aendern der Koeffizienten zur Laufzeit: Array aendern und iir_init() erneut aufrufen.
 */
#ifndef IIR_H
#define IIR_H

#include <stdint.h>
#include <stddef.h>

#define IIR_MAX_ORDER   (2U)
#define IIR_COEF_FRAC   (14U)           /* muss zu iir_coeffs.py (FRAC) passen */

typedef enum
{
    IIR_OK        = 0,
    IIR_ERR_PARAM = 1,                  /* NULL, Ordnung ausserhalb 1..MAX, Koeffizient zu gross */
    IIR_ERR_RANGE = 2                   /* Koeffizienten lassen keinen nutzbaren Wertebereich */
} iir_status_t;

typedef struct
{
    uint8_t         order;
    int32_t         limit;              /* max. |Ein-/Ausgang| */
    const int32_t  *b;                  /* Q14, order+1 Werte */
    const int32_t  *a;                  /* Q14, order+1 Werte, a[0] ungenutzt */
    int32_t         s[IIR_MAX_ORDER];   /* Zustand */
} iir_filter_t;

/* b und a: je order+1 Werte in Q14 (a[0] = 1.0 wie von scipy/Matlab geliefert).
 * Zustand wird auf 0 gesetzt. */
iir_status_t iir_init(iir_filter_t *f, uint8_t order, const int32_t *b, const int32_t *a);

/* Zustand auf eingeschwungenen Wert setzen (setzt DC-Verstaerkung 1 voraus). */
void iir_reset(iir_filter_t *f, int32_t value);

/* Ein Sample filtern. Eingang wird auf +-limit begrenzt. */
int32_t iir_update(iir_filter_t *f, int32_t in);

/* Maximal zulaessiger Betrag fuer Ein-/Ausgang dieses Filters. */
int32_t iir_get_limit(const iir_filter_t *f);

#endif /* IIR_H */
