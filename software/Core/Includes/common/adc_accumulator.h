/*
 * adc_accumulator.h
 *
 * Lueckenlose Erfassung der regulaeren ADC-Samples (10 kHz) per
 * ISR-Akkumulator mit Double-Buffer (siehe docs/sensor-filter-chain.md).
 *
 * Zwei Betriebsarten:
 *
 * 1. Zaehlerbasiert (block_size > 0, Betrieb):
 *    ADC_ACC_PUSH() zaehlt die Samples des aktiven Puffers. Nach genau
 *    block_size Samples schaltet die ISR selbst auf den anderen Puffer um,
 *    loescht ihn, erhoeht blocks_completed und liefert true ("Block fertig").
 *    Jeder Block hat damit genau block_size Samples im Raster der PWM;
 *    die Blockgrenzen haengen nicht mehr vom Vordergrund-Jitter ab.
 *    ADC_ACC_TAKE_COMPLETED() holt den zuletzt fertigen Block ab
 *    (Sequenzzaehler-Pruefung, kein Sperren). Der Leser darf von der ISR
 *    unterbrochen werden: Wurde waehrend des Kopierens ein weiterer Block
 *    fertig, wird erneut kopiert.
 *
 * 2. Zeitbasiert (block_size = 0, Diagnose/Tests):
 *    ADC_ACC_TAKE() schaltet im Vordergrund per Index-Swap um und liefert
 *    alle Samples seit dem letzten Abholen (Verhalten vor C1).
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

/// @brief Abgeschlossener Block: Summen und Anzahl der Samples.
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
    volatile uint8_t active;            /* Puffer, in den die ISR schreibt */
    volatile uint32_t sequence;         /* zaehlt jedes Sample (laeuft ueber) */
    uint32_t block_size;                /* 0 = keine Umschaltung in der ISR */
    volatile uint32_t blocks_completed; /* zaehlt fertige Bloecke (laeuft ueber) */
} adc_accumulator_t;

/// @brief Setzt beide Puffer zurueck. Sequenz beginnt bei start_sequence.
/// @param block_size Samples je Block (Umschaltung in der ISR); 0 = ADC_ACC_TAKE-Betrieb.
void ADC_ACC_INIT(adc_accumulator_t *acc, uint32_t start_sequence, uint32_t block_size);

/* Verhindert, dass der Compiler Zugriffe ueber den Puffer-Swap hinweg verschiebt. */
#define ADC_ACC_BARRIER() __asm__ volatile ("" ::: "memory")

/// @brief ISR: ein Sample (ADC_ACC_CHANNELS Werte) aufaddieren.
/// @return true, wenn damit ein Block von block_size Samples fertig ist
///         (der Puffer ist dann schon umgeschaltet).
static inline bool ADC_ACC_PUSH(adc_accumulator_t *acc,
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

    if ((acc->block_size == 0U) || (b->count < acc->block_size))
    {
        return false;
    }

    {
        /* Umschalten: der neue aktive Puffer enthaelt den Block von vor zwei
         * Perioden und wird hier (in der ISR) geloescht. */
        const uint8_t next = (uint8_t)(acc->active ^ 1U);
        volatile adc_acc_block_t *n = &acc->buf[next];

        n->sum[0] = 0U;
        n->sum[1] = 0U;
        n->sum[2] = 0U;
        n->sum[3] = 0U;
        n->count = 0U;
        acc->active = next;
        ADC_ACC_BARRIER();
        acc->blocks_completed++;
    }
    return true;
}

/// @brief Vordergrund (nur block_size = 0): Block abholen. false, wenn seit dem
///        letzten Abholen kein Sample kam (dann bleibt der aktive Puffer unveraendert).
bool ADC_ACC_TAKE(adc_accumulator_t *acc, adc_acc_block_t *out);

/// @brief Zaehlerbetrieb: zuletzt fertigen Block abholen.
/// @param last_taken Zaehlerstand blocks_completed des zuletzt abgeholten Blocks
///                   (wird aktualisiert).
/// @param skipped    Anzahl uebersprungener Bloecke (Leser zu langsam), darf NULL sein.
/// @return false, wenn seit dem letzten Abholen kein Block fertig wurde.
bool ADC_ACC_TAKE_COMPLETED(adc_accumulator_t *acc, adc_acc_block_t *out,
                            uint32_t *last_taken, uint32_t *skipped);

/// @brief Summiert Block src auf dst (Dezimierung fuer den Monitorpfad).
void ADC_ACC_ADD_BLOCK(adc_acc_block_t *dst, const adc_acc_block_t *src);

/// @brief Setzt einen Block auf leer zurueck.
void ADC_ACC_CLEAR_BLOCK(adc_acc_block_t *block);

/// @brief Blockmittel eines Kanals mit ADC_ACC_MEAN_FRAC Nachkommabits (gerundet).
int32_t ADC_ACC_MEAN_X8(const adc_acc_block_t *block, uint32_t channel);

/// @brief Anzahl verlorener Samples eines Blocks aus der Zeitstempeldifferenz zum
///        Vorgaengerblock (unabhaengig vom Sequenzzaehler): round(dt / period) - count,
///        nach unten auf 0 begrenzt.
uint32_t ADC_ACC_MISSED(uint32_t prev_timestamp, const adc_acc_block_t *block,
                        uint32_t cycles_per_sample);

#endif /* ADC_ACCUMULATOR_H_ */
