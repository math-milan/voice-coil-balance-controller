/*
 * sensor_filter_test.c
 *
 * Host-Tests fuer die Sensor-Filterkette:
 *   - ADC-Akkumulator (adc_accumulator.c): keine verlorenen/doppelten Samples,
 *     auch ueber den Ueberlauf von Sequenzzaehler und DWT-Zeitstempel.
 *   - Zaehlerbetrieb (C1): Bloecke genau block_size Samples, "Block fertig"
 *     aus der ISR, uebersprungene Bloecke, Dezimierung 10:1 fuer den Monitorpfad.
 *   - Dezimierung: 2-kHz-Stoerung wird am Winkel stark gedaempft.
 *   - Geschwindigkeit: Rampe -> konstante Geschwindigkeit, LSB-Rauschen klein.
 *   - Vorladen: kein Sprung beim ersten Sample.
 */
#include "common/adc_accumulator.h"
#include "sensors/motor_sensors.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#define FS_ADC_HZ        10000U
#define BLOCK_SAMPLES    100U      /* 10 ms bei 10 kHz */
#define CYCLES_PER_SAMP  7200U
#define PI_D             3.14159265358979323846

/* Einfacher deterministischer Zufallsgenerator (LCG). */
static uint32_t rng_state = 12345U;
static uint32_t rng(void)
{
    rng_state = (rng_state * 1664525U) + 1013904223U;
    return rng_state >> 8;
}

static int32_t iabs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

/* Winkel [mdeg] eines konstanten Rohwerts (x8) ueber die Kalibrierung. */
static int32_t angle_of_raw_x8(int32_t raw_x8)
{
    calibration_t cal;
    int64_t v;

    CALIBRATION_INIT(&cal, CAL_TYPE_ANGLE);
    v = (((int64_t)raw_x8 * cal.slope) + ((int64_t)1 << (CAL_FRAC + 2U))) >> (CAL_FRAC + 3U);
    return (int32_t)v + cal.offset;
}

static void push_one(adc_accumulator_t *acc, uint16_t a, uint32_t ts)
{
    uint16_t s[ADC_ACC_CHANNELS];

    s[0] = (uint16_t)(a ^ 0x0FFFU);  /* VBUS */
    s[1] = 1000U;                    /* PT1000 */
    s[2] = a;                        /* ANALOG_A */
    s[3] = (uint16_t)(4095U - a);    /* ANALOG_B */
    (void)ADC_ACC_PUSH(acc, s, ts);
}

/* ------------------------------------------------------------------ */

static void test_accumulator_no_loss_over_wrap(void)
{
    adc_accumulator_t acc;
    adc_acc_block_t block;
    uint64_t pushed_sum = 0U;
    uint64_t taken_sum = 0U;
    uint32_t pushed = 0U;
    uint32_t taken = 0U;
    uint32_t prev_seq = UINT32_MAX - 1000U;
    uint32_t ts = UINT32_MAX - (500U * CYCLES_PER_SAMP); /* DWT laeuft mitten im Test ueber */
    uint32_t prev_ts = ts;
    uint32_t i;

    ADC_ACC_INIT(&acc, prev_seq, 0U);
    assert(!ADC_ACC_TAKE(&acc, &block));   /* leer -> nichts abzuholen */

    for (i = 0U; i < 5000U; i++)
    {
        const uint16_t a = (uint16_t)(rng() & 0x0FFFU);

        ts += CYCLES_PER_SAMP;
        push_one(&acc, a, ts);
        pushed++;
        pushed_sum += a;

        /* Abholen in unregelmaessigen Abstaenden (1..150 Samples). */
        if ((rng() % 97U) == 0U)
        {
            assert(ADC_ACC_TAKE(&acc, &block));
            /* Sequenz luecken- und doppelfrei, auch ueber 0xFFFFFFFF -> 0. */
            assert((uint32_t)(block.last_sequence - prev_seq) == block.count);
            assert(ADC_ACC_MISSED(prev_ts, &block, CYCLES_PER_SAMP) == 0U);
            prev_seq = block.last_sequence;
            prev_ts = block.last_timestamp;
            taken += block.count;
            taken_sum += block.sum[2];
            assert(block.sum[2] + block.sum[3] == 4095U * block.count);
            assert(block.sum[1] == 1000U * block.count);
        }
    }

    if (ADC_ACC_TAKE(&acc, &block))
    {
        assert((uint32_t)(block.last_sequence - prev_seq) == block.count);
        taken += block.count;
        taken_sum += block.sum[2];
    }

    assert(acc.sequence < 5000U);   /* Sequenzzaehler ist uebergelaufen */
    assert(taken == pushed);
    assert(taken_sum == pushed_sum);
    assert(acc.sequence == (uint32_t)(UINT32_MAX - 1000U + pushed));
    printf("accumulator: %lu samples, no loss/duplicate across wrap\n", (unsigned long)pushed);
}

/* Zaehlerbetrieb: ADC_ACC_PUSH meldet "Block fertig" nach genau block_size
 * Samples; TAKE_COMPLETED liefert den letzten fertigen Block und zaehlt
 * uebersprungene Bloecke. Dezimierung 10:1 (Monitorpfad) ohne Verlust. */
static void test_accumulator_block_mode(void)
{
    adc_accumulator_t acc;
    adc_acc_block_t block;
    adc_acc_block_t monitor;
    uint32_t last_taken = 0U;
    uint32_t skipped = 0U;
    uint32_t ts = 0xFFFFF000U;
    uint32_t i;
    uint32_t done = 0U;
    uint32_t total = 0U;
    uint32_t blocks = 0U;

    ADC_ACC_INIT(&acc, 0xFFFFFFF0U, 10U);
    assert(!ADC_ACC_TAKE_COMPLETED(&acc, &block, &last_taken, &skipped));
    assert(!ADC_ACC_TAKE(&acc, &block));          /* nur im Zeitbetrieb */
    ADC_ACC_CLEAR_BLOCK(&monitor);

    for (i = 1U; i <= 1000U; i++)
    {
        uint16_t s[ADC_ACC_CHANNELS] = { 1U, 2U, (uint16_t)(i & 0x0FFFU), 4U };
        const bool fertig = ADC_ACC_PUSH(&acc, s, ts);

        ts += CYCLES_PER_SAMP;
        assert(fertig == ((i % 10U) == 0U));
        if (fertig)
        {
            done++;
            assert(ADC_ACC_TAKE_COMPLETED(&acc, &block, &last_taken, &skipped));
            assert(skipped == 0U);
            assert(block.count == 10U);
            assert(block.sum[0] == 10U);
            assert(block.last_sequence == 0xFFFFFFF0U + i);
            total += block.count;
            ADC_ACC_ADD_BLOCK(&monitor, &block);
            if (++blocks == 10U)
            {
                assert(monitor.count == 100U);
                assert(monitor.sum[1] == 200U);
                ADC_ACC_CLEAR_BLOCK(&monitor);
                blocks = 0U;
            }
        }
    }
    assert(done == 100U);
    assert(total == 1000U);
    assert(acc.blocks_completed == 100U);

    /* Leser zu langsam: 3 Bloecke fertig, nur der letzte wird geliefert. */
    for (i = 0U; i < 30U; i++)
    {
        uint16_t s[ADC_ACC_CHANNELS] = { 7U, 7U, 7U, 7U };
        (void)ADC_ACC_PUSH(&acc, s, ts);
        ts += CYCLES_PER_SAMP;
    }
    assert(ADC_ACC_TAKE_COMPLETED(&acc, &block, &last_taken, &skipped));
    assert(skipped == 2U);
    assert(block.count == 10U);
    assert(block.sum[2] == 70U);
    assert(!ADC_ACC_TAKE_COMPLETED(&acc, &block, &last_taken, &skipped));
    puts("accumulator block mode: 100 blocks, skip detection ok");
}

static void test_missed_detection(void)
{
    adc_accumulator_t acc;
    adc_acc_block_t block;
    uint32_t ts = UINT32_MAX - (30U * CYCLES_PER_SAMP);
    const uint32_t prev_ts = ts;
    uint32_t i;

    ADC_ACC_INIT(&acc, 0U, 0U);
    for (i = 0U; i < BLOCK_SAMPLES; i++)
    {
        ts += (uint32_t)((int32_t)CYCLES_PER_SAMP + ((int32_t)(rng() % 2001U) - 1000) / 10); /* Jitter */
        if ((i == 10U) || (i == 50U) || (i == 51U))
        {
            continue;   /* 3 Samples "verloren": Zeit laeuft, nichts gepusht */
        }
        push_one(&acc, 2048U, ts);
    }
    assert(ADC_ACC_TAKE(&acc, &block));
    assert(block.count == BLOCK_SAMPLES - 3U);
    assert(ADC_ACC_MISSED(prev_ts, &block, CYCLES_PER_SAMP) == 3U);
    printf("missed detection: 3 of 3 lost samples found\n");
}

static void test_mean_rounding(void)
{
    adc_acc_block_t b = {0};

    b.count = 3U;
    b.sum[2] = 1U + 2U + 2U;      /* Mittel 1.667 -> x8 = 13.33 -> 13 */
    assert(ADC_ACC_MEAN_X8(&b, 2U) == 13);
    b.count = 100U;
    b.sum[2] = 4095U * 100U;
    assert(ADC_ACC_MEAN_X8(&b, 2U) == 4095 * 8);
    b.count = 0U;
    assert(ADC_ACC_MEAN_X8(&b, 2U) == 0);
}

/* ------------------------------------------------------------------ */

static void test_angle_filter_coefficients(void)
{
    motor_sensors_t ms;

    MOTOR_SENSORS_INIT(&ms, ANGLE_SENSOR_ANALOG, 2000);
    assert(ms.angle.input_filter[0].order == 2U);
    assert(ms.angle.input_filter[0].b[0] == SENSOR_FILTER_ANGLE_B0);
    assert(ms.angle.input_filter[0].b[1] == SENSOR_FILTER_ANGLE_B1);
    assert(ms.angle.input_filter[0].b[2] == SENSOR_FILTER_ANGLE_B2);
    assert(ms.angle.input_filter[0].a[0] == (1 << IIR_COEF_FRAC));
    assert(ms.angle.input_filter[0].a[1] == SENSOR_FILTER_ANGLE_A1);
    assert(ms.angle.input_filter[0].a[2] == SENSOR_FILTER_ANGLE_A2);
}

/* Laesst eine 10-kHz-Signalfunktion durch Akkumulator + Motor-Sensor laufen
 * und liefert min/max von Winkel und Geschwindigkeit nach dem Einschwingen. */
typedef double (*signal_fn_t)(double t);

typedef struct
{
    int32_t angle_min, angle_max;
    int32_t vel_min, vel_max;
    int32_t angle_last, vel_last;
    int32_t first_angle, first_vel;
} run_result_t;

static run_result_t run_chain(signal_fn_t sig, uint32_t blocks, uint32_t settle_blocks)
{
    adc_accumulator_t acc;
    adc_acc_block_t block;
    motor_sensors_t ms;
    run_result_t r;
    uint32_t n = 0U;
    uint32_t k;

    r.angle_min = INT32_MAX;
    r.angle_max = INT32_MIN;
    r.vel_min = INT32_MAX;
    r.vel_max = INT32_MIN;
    r.first_angle = 0;
    r.first_vel = 0;

    ADC_ACC_INIT(&acc, 0U, 0U);
    MOTOR_SENSORS_INIT(&ms, ANGLE_SENSOR_ANALOG, 2000);

    for (k = 0U; k < blocks; k++)
    {
        uint32_t i;

        for (i = 0U; i < BLOCK_SAMPLES; i++)
        {
            double v = sig((double)n / (double)FS_ADC_HZ);
            long q = lround(v);

            if (q < 0) { q = 0; }
            if (q > 4095) { q = 4095; }
            push_one(&acc, (uint16_t)q, n * CYCLES_PER_SAMP);
            n++;
        }

        assert(ADC_ACC_TAKE(&acc, &block));
        assert(block.count == BLOCK_SAMPLES);
        MOTOR_SENSORS_UPDATE_ANGLE_X8(&ms, ADC_ACC_MEAN_X8(&block, 2U),
                                      ADC_ACC_MEAN_X8(&block, 3U), 10000U);

        if (k == 0U)
        {
            r.first_angle = MOTOR_SENSORS_GET_ANGLE(&ms);
            r.first_vel = MOTOR_SENSORS_GET_ANGLE_VELOCITY(&ms);
        }
        if (k >= settle_blocks)
        {
            const int32_t a = MOTOR_SENSORS_GET_ANGLE(&ms);
            const int32_t v = MOTOR_SENSORS_GET_ANGLE_VELOCITY(&ms);

            if (a < r.angle_min) { r.angle_min = a; }
            if (a > r.angle_max) { r.angle_max = a; }
            if (v < r.vel_min) { r.vel_min = v; }
            if (v > r.vel_max) { r.vel_max = v; }
        }
    }

    r.angle_last = MOTOR_SENSORS_GET_ANGLE(&ms);
    r.vel_last = MOTOR_SENSORS_GET_ANGLE_VELOCITY(&ms);
    return r;
}

static double g_phase;
static double sig_2khz(double t)  { return 2000.0 + 200.0 * sin(2.0 * PI_D * 2000.0 * t + g_phase); }
static double sig_1230hz(double t){ return 2000.0 + 200.0 * sin(2.0 * PI_D * 1230.0 * t + g_phase); }

static void test_decimation_rejects_2khz(void)
{
    /* Amplitude der Stoerung am Winkel: 200 LSB. */
    const int32_t amp_mdeg = angle_of_raw_x8(200 * 8) - angle_of_raw_x8(0);
    const int32_t dc_mdeg = angle_of_raw_x8(2000 * 8);
    int p;

    for (p = 0; p < 4; p++)
    {
        run_result_t r;

        g_phase = 0.7 * p;
        r = run_chain(sig_2khz, 100U, 5U);
        /* 2 kHz liegt auf einer Nullstelle des 100er-Blockmittels. */
        assert(iabs32(r.angle_max - dc_mdeg) <= 30);
        assert(iabs32(r.angle_min - dc_mdeg) <= 30);
        assert(iabs32(r.vel_max) <= 1000 && iabs32(r.vel_min) <= 1000);

        /* 1230 Hz (keine Nullstelle): Alias bei 30 Hz, Sinc -33 dB, IIR (Butterworth 12 Hz) weitere ~-22 dB. */
        r = run_chain(sig_1230hz, 200U, 5U);
        printf("1230 Hz, phase %d: angle ripple %ld of %ld mdeg\n", p,
               (long)(r.angle_max - r.angle_min) / 2, (long)amp_mdeg);
        assert((r.angle_max - r.angle_min) / 2 < amp_mdeg / 50);   /* < 2 % (-34 dB) */
    }
    printf("decimation: 2 kHz disturbance (%ld mdeg) suppressed\n", (long)amp_mdeg);
}

static double g_ramp_lsb_per_s;
static double sig_ramp(double t) { return 1000.0 + g_ramp_lsb_per_s * t; }

static void test_velocity_ramp(void)
{
    const double rates[] = { 50.0, -120.0, 400.0 };
    unsigned i;

    for (i = 0U; i < sizeof(rates) / sizeof(rates[0]); i++)
    {
        run_result_t r;
        int32_t expected;

        g_ramp_lsb_per_s = rates[i];
        expected = (int32_t)lround((double)(angle_of_raw_x8(8 * 100000) - angle_of_raw_x8(0)) *
                                   rates[i] / 100000.0);
        r = run_chain(sig_ramp, 300U, 20U);   /* 3 s; nach 200 ms eingeschwungen */
        printf("ramp %.0f LSB/s: expected %ld mdps, got %ld..%ld\n", rates[i], (long)expected,
               (long)r.vel_min, (long)r.vel_max);
        assert(iabs32(r.vel_last - expected) <= iabs32(expected) / 50 + 50);
        assert(iabs32(r.vel_min - expected) <= iabs32(expected) / 20 + 200);
        assert(iabs32(r.vel_max - expected) <= iabs32(expected) / 20 + 200);
    }
}

/* Ruhende Wippe: Rohwert pendelt zufaellig um +-1 LSB (pro ADC-Sample). */
static double sig_noise(double t)
{
    (void)t;
    return 2000.0 + (double)((int32_t)(rng() % 3U) - 1);
}

/* Worst Case: das Blockmittel selbst springt um +-1 LSB (korreliertes Rauschen). */
static uint32_t g_block_noise_n;
static int32_t g_block_noise_val;
static double sig_block_noise(double t)
{
    (void)t;
    if ((g_block_noise_n++ % BLOCK_SAMPLES) == 0U)
    {
        g_block_noise_val = (int32_t)(rng() % 3U) - 1;
    }
    return 2000.0 + (double)g_block_noise_val;
}

static void test_velocity_noise(void)
{
    const int32_t lsb_mdeg = angle_of_raw_x8(8) - angle_of_raw_x8(0);
    /* Alt: reine 10-ms-Differenz eines Einzelsamples -> bis 2 LSB / 10 ms. */
    const int32_t old_peak = 2 * lsb_mdeg * 100;
    run_result_t r;
    int32_t peak;

    r = run_chain(sig_noise, 500U, 5U);
    peak = (iabs32(r.vel_max) > iabs32(r.vel_min)) ? iabs32(r.vel_max) : iabs32(r.vel_min);
    printf("noise +-1 LSB/sample: |v| <= %ld mdps (old method up to %ld)\n", (long)peak,
           (long)old_peak);
    assert(peak < old_peak / 20);

    r = run_chain(sig_block_noise, 500U, 5U);
    peak = (iabs32(r.vel_max) > iabs32(r.vel_min)) ? iabs32(r.vel_max) : iabs32(r.vel_min);
    printf("noise +-1 LSB/block:  |v| <= %ld mdps (old method up to %ld)\n", (long)peak,
           (long)old_peak);
    assert(peak < old_peak / 4);
}

static double sig_const(double t) { (void)t; return 3500.0; }

static void test_preload_no_start_jump(void)
{
    const int32_t expected = angle_of_raw_x8(3500 * 8);
    run_result_t r = run_chain(sig_const, 10U, 0U);

    /* Erstes Sample liefert sofort den Endwert, keine Rampe von 0 her. */
    assert(iabs32(r.first_angle - expected) <= 2);
    assert(r.first_vel == 0);
    assert(iabs32(r.angle_min - expected) <= 2 && iabs32(r.angle_max - expected) <= 2);
    assert(r.vel_min == 0 && r.vel_max == 0);
    printf("preload: first angle %ld mdeg (expected %ld), velocity 0\n", (long)r.first_angle,
           (long)expected);
}

static void test_zero_set_no_velocity_spike(void)
{
    motor_sensors_t ms;
    int k;

    MOTOR_SENSORS_INIT(&ms, ANGLE_SENSOR_ANALOG, 2000);
    for (k = 0; k < 20; k++)
    {
        MOTOR_SENSORS_UPDATE_ANGLE(&ms, 3000U, 0U, 10000U);
    }
    MOTOR_SENSORS_SET_ANGLE_ZERO(&ms);
    assert(MOTOR_SENSORS_GET_ANGLE(&ms) == 0);
    for (k = 0; k < 5; k++)
    {
        MOTOR_SENSORS_UPDATE_ANGLE(&ms, 3000U, 0U, 10000U);
        assert(iabs32(MOTOR_SENSORS_GET_ANGLE(&ms)) <= 1);
        assert(MOTOR_SENSORS_GET_ANGLE_VELOCITY(&ms) == 0);
    }
}

int main(void)
{
    test_angle_filter_coefficients();
    test_accumulator_no_loss_over_wrap();
    test_accumulator_block_mode();
    test_missed_detection();
    test_mean_rounding();
    test_decimation_rejects_2khz();
    test_velocity_ramp();
    test_velocity_noise();
    test_preload_no_start_jump();
    test_zero_set_no_velocity_spike();
    puts("sensor_filter_test passed");
    return 0;
}
