/*
 * adc_accumulator.h
 *
 * Lueckenlose Erfassung der regulaeren ADC-Samples (10 kHz) per
 * ISR-Akkumulator mit Double-Buffer (siehe docs/sensor-filter-chain.md).
 *
 * - ADC_ACC_PUSH() laeuft im ISR-Kontext (HAL_ADC_ConvCpltCallback): pro
 *   Kanal eine Addition, keine Division, kein Sperren.
 * - ADC_ACC_TAKE() laeuft im Vordergrund: schaltet den aktiven Puffer per
 *   Index-Swap um und liefert den abgeschlossenen Block (Summe + Anzahl).
 *   Da die ISR den Vordergrund unterbricht, aber nicht umgekehrt, gehoert
 *   der alte Puffer nach dem Swap exklusiv dem Vordergrund.
 *
 * Das Modul ist HAL-frei und wird auf dem Host getestet
 * (software/tests/sensor_filter_test.c).
 */
#ifndef ADC_ACCUMULATOR_H_
#define ADC_ACCUMULATOR_H_

#include <stdint.h>
#include <stdbool.h>

#define ADC_ACC_CHANNELS  4U

/* Nachkommabits des Blockmittels: mean_x8 = Mittelwert * 8. */
#define ADC_ACC_MEAN_FRAC 3U

/// @brief Abgeschlossener Block: Summen und Anzahl der Samples seit dem letzten Abholen.
typedef struct
{
    uint32_t sum[ADC_ACC_CHANNELS];
    uint32_t count;          /* Anzahl Samples im Block */
    uint32_t last_sequence;  /* Sequenznummer des letzten Samples im Block */
    uint32_t last_timestamp; /* DWT-Zeitstempel des letzten Samples im Block */
} adc_acc_block_t;

typedef struct
{
    volatile adc_acc_block_t buf[2];
    volatile uint8_t active;     /* Puffer, in den die ISR schreibt */
    volatile uint32_t sequence;  /* zaehlt jedes Sample (laeuft ueber) */
} adc_accumulator_t;

/// @brief Setzt beide Puffer zurueck. Sequenz beginnt bei start_sequence.
void ADC_ACC_INIT(adc_accumulator_t *acc, uint32_t start_sequence);

/// @brief ISR: ein Sample (ADC_ACC_CHANNELS Werte) aufaddieren.
static inline void ADC_ACC_PUSH(adc_accumulator_t *acc,
                                const volatile uint16_t *samples,
                                uint32_t timestamp)
{
    volatile adc_acc_block_t *b = &acc->buf[acc->active];
    const uint32_t seq = acc->sequence + 1U;

    b->sum[0] += samples[0];
    b->sum[1] += samples[1];
    b->sum[2] += samples[2];
    b->sum[3] += samples[3];
    b->count++;
    b->last_sequence = seq;
    b->last_timestamp = timestamp;
    acc->sequence = seq;
}

/// @brief Vordergrund: Block abholen. false, wenn seit dem letzten Abholen kein Sample kam
///        (dann bleibt der aktive Puffer unveraendert).
bool ADC_ACC_TAKE(adc_accumulator_t *acc, adc_acc_block_t *out);

/// @brief Blockmittel eines Kanals mit ADC_ACC_MEAN_FRAC Nachkommabits (gerundet).
int32_t ADC_ACC_MEAN_X8(const adc_acc_block_t *block, uint32_t channel);

/// @brief Anzahl verlorener Samples eines Blocks aus der Zeitstempeldifferenz zum
///        Vorgaengerblock (unabhaengig vom Sequenzzaehler): round(dt / period) - count,
///        nach unten auf 0 begrenzt.
uint32_t ADC_ACC_MISSED(uint32_t prev_timestamp, const adc_acc_block_t *block,
                        uint32_t cycles_per_sample);

#endif /* ADC_ACCUMULATOR_H_ */
