/*
 * adc_accumulator.c
 *
 * Double-Buffer-Akkumulator fuer die regulaeren ADC-Samples, siehe Header.
 */

#include "common/adc_accumulator.h"
#include <stddef.h>

/* Verhindert, dass der Compiler Zugriffe ueber den Puffer-Swap hinweg verschiebt. */
#define ADC_ACC_BARRIER() __asm__ volatile ("" ::: "memory")

static void clear_block(volatile adc_acc_block_t *b)
{
    uint32_t i;

    for (i = 0U; i < ADC_ACC_CHANNELS; i++)
    {
        b->sum[i] = 0U;
    }
    b->count = 0U;
    b->last_sequence = 0U;
    b->last_timestamp = 0U;
}

void ADC_ACC_INIT(adc_accumulator_t *acc, uint32_t start_sequence)
{
    if (acc == NULL)
    {
        return;
    }

    clear_block(&acc->buf[0]);
    clear_block(&acc->buf[1]);
    acc->active = 0U;
    acc->sequence = start_sequence;
}

bool ADC_ACC_TAKE(adc_accumulator_t *acc, adc_acc_block_t *out)
{
    uint8_t old;
    uint32_t i;
    volatile adc_acc_block_t *b;

    if ((acc == NULL) || (out == NULL))
    {
        return false;
    }

    old = acc->active;
    b = &acc->buf[old];

    if (b->count == 0U)
    {
        return false;
    }

    /* Der inaktive Puffer ist leer (beim letzten Abholen geloescht). Nach
     * diesem Byte-Schreibzugriff schreibt jede weitere ISR dort hinein. */
    acc->active = (uint8_t)(old ^ 1U);
    ADC_ACC_BARRIER();

    for (i = 0U; i < ADC_ACC_CHANNELS; i++)
    {
        out->sum[i] = b->sum[i];
    }
    out->count = b->count;
    out->last_sequence = b->last_sequence;
    out->last_timestamp = b->last_timestamp;

    clear_block(b);
    ADC_ACC_BARRIER();

    return true;
}

int32_t ADC_ACC_MEAN_X8(const adc_acc_block_t *block, uint32_t channel)
{
    if ((block == NULL) || (channel >= ADC_ACC_CHANNELS) || (block->count == 0U))
    {
        return 0;
    }

    /* 64 Bit: sum * 8 bleibt auch bei sehr langen Bloecken ohne Ueberlauf. */
    return (int32_t)((((uint64_t)block->sum[channel] << ADC_ACC_MEAN_FRAC) +
                      (block->count / 2U)) / block->count);
}

uint32_t ADC_ACC_MISSED(uint32_t prev_timestamp, const adc_acc_block_t *block,
                        uint32_t cycles_per_sample)
{
    uint32_t expected;

    if ((block == NULL) || (cycles_per_sample == 0U))
    {
        return 0U;
    }

    /* Vorzeichenlose Differenz: korrekt ueber den 32-Bit-Ueberlauf des DWT. */
    expected = ((block->last_timestamp - prev_timestamp) + (cycles_per_sample / 2U)) /
               cycles_per_sample;

    return (expected > block->count) ? (expected - block->count) : 0U;
}
