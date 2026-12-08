/*
 * adc_accumulator.c
 *
 * Double-Buffer-Akkumulator fuer die regulaeren ADC-Samples, siehe Header.
 */

#include "common/adc_accumulator.h"
#include <stddef.h>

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

static void copy_block(adc_acc_block_t *out, const volatile adc_acc_block_t *b)
{
    uint32_t i;

    for (i = 0U; i < ADC_ACC_CHANNELS; i++)
    {
        out->sum[i] = b->sum[i];
    }
    out->count = b->count;
    out->last_sequence = b->last_sequence;
    out->last_timestamp = b->last_timestamp;
}

void ADC_ACC_INIT(adc_accumulator_t *acc, uint32_t start_sequence, uint32_t block_size)
{
    if (acc == NULL)
    {
        return;
    }

    clear_block(&acc->buf[0]);
    clear_block(&acc->buf[1]);
    acc->active = 0U;
    acc->sequence = start_sequence;
    acc->block_size = block_size;
    acc->blocks_completed = 0U;
}

bool ADC_ACC_TAKE(adc_accumulator_t *acc, adc_acc_block_t *out)
{
    uint8_t old;
    volatile adc_acc_block_t *b;

    if ((acc == NULL) || (out == NULL) || (acc->block_size != 0U))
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

    copy_block(out, b);
    clear_block(b);
    ADC_ACC_BARRIER();

    return true;
}

bool ADC_ACC_TAKE_COMPLETED(adc_accumulator_t *acc, adc_acc_block_t *out,
                            uint32_t *last_taken, uint32_t *skipped)
{
    uint32_t seq;

    if ((acc == NULL) || (out == NULL) || (last_taken == NULL) || (acc->block_size == 0U))
    {
        return false;
    }

    /* Seqlock: der fertige Puffer ist der nicht aktive. Er wird erst beim
     * naechsten "Block fertig" wieder beschrieben (geloescht), und das erhoeht
     * blocks_completed. Hat sich der Zaehler waehrend des Kopierens
     * geaendert, wird der dann neueste Block kopiert. */
    do
    {
        seq = acc->blocks_completed;
        if (seq == *last_taken)
        {
            return false;
        }
        ADC_ACC_BARRIER();
        copy_block(out, &acc->buf[acc->active ^ 1U]);
        ADC_ACC_BARRIER();
    } while (seq != acc->blocks_completed);

    if (skipped != NULL)
    {
        *skipped = seq - *last_taken - 1U;
    }
    *last_taken = seq;
    return true;
}

void ADC_ACC_ADD_BLOCK(adc_acc_block_t *dst, const adc_acc_block_t *src)
{
    uint32_t i;

    if ((dst == NULL) || (src == NULL))
    {
        return;
    }

    for (i = 0U; i < ADC_ACC_CHANNELS; i++)
    {
        dst->sum[i] += src->sum[i];
    }
    dst->count += src->count;
    dst->last_sequence = src->last_sequence;
    dst->last_timestamp = src->last_timestamp;
}

void ADC_ACC_CLEAR_BLOCK(adc_acc_block_t *block)
{
    uint32_t i;

    if (block == NULL)
    {
        return;
    }

    for (i = 0U; i < ADC_ACC_CHANNELS; i++)
    {
        block->sum[i] = 0U;
    }
    block->count = 0U;
    block->last_sequence = 0U;
    block->last_timestamp = 0U;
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
