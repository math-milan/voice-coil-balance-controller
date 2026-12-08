/*
 * motion_controller_test.c
 *
 * Host-Tests fuer den Motion-Controller (docs/arbeitspaket-bandbreite-5x-code.md C11):
 *   - Beobachter + Regelgesetz gegen die Python-Referenz
 *     (tools/observer_design.py --vector -> observer_vector.h).
 *   - Sollwert-Rampe in Q16: Schritt je Takt, Vorsteuerung, kein Rundungsdrift.
 *   - Diagnose-Schnappschuss (Seqlock).
 *
 * sensor_controller.h zieht die HAL-Header nach; der Test laeuft daher nur mit
 * dem ARM-Compiler unter Renode (tests/renode/run_tests.ps1).
 */
#include "controllers/motion_controller.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "observer_vector.h"

/* Toleranz gegen die Fliesskomma-Referenz: die Firmware rundet Strom und
 * Laststrom auf ganze mA (Beobachtereingang), die Referenz rechnet exakt. */
#define VECTOR_TOLERANCE_X16  (3 * 16)

static int32_t iabs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

static void test_observer_vector(void)
{
    static motion_controller_t mc;
    uint32_t k;
    int32_t max_err = 0;

    assert(OBSERVER_VECTOR_FS_HZ == MOTION_OBS_FS_HZ);
    assert(MOTION_CONTROLLER_INIT(&mc));
    MOTION_CONTROLLER_OBSERVER_RESET(&mc, 0, 0);

    for (k = 0U; k < OBSERVER_VECTOR_N; k++)
    {
        const int32_t u = MOTION_CONTROLLER_LAW_STEP(&mc, observer_vector_y_mdeg[k], 0, 0);
        const int32_t err = iabs32((u * 16) - observer_vector_u_x16[k]);

        if (err > max_err)
        {
            max_err = err;
        }
        if (err > VECTOR_TOLERANCE_X16)
        {
            printf("observer vector k=%lu: u=%ld mA, expected %ld/16 mA\n",
                   (unsigned long)k, (long)u, (long)observer_vector_u_x16[k]);
        }
        assert(err <= VECTOR_TOLERANCE_X16);
        MOTION_CONTROLLER_OBSERVER_INPUT(&mc, u);
    }
    printf("observer vector: %lu samples, max error %ld/16 mA\n",
           (unsigned long)OBSERVER_VECTOR_N, (long)max_err);
}

static void test_setpoint_ramp_q16(void)
{
    static motion_controller_t mc;
    static sensor_data_t sensors;
    const int32_t target = 1001;                 /* kein Vielfaches des Schritts */
    const int64_t step_q16 = ((int64_t)2000 << 16) / (int64_t)MOTION_FS_HZ;
    motion_diag_t diag;
    uint32_t n;

    memset(&sensors, 0, sizeof(sensors));
    sensors.angle_raw_valid = true;
    sensors.angle_raw_mdeg = 0;

    assert(MOTION_CONTROLLER_INIT(&mc));
    MOTION_CONTROLLER_SET_POSITION_SETPOINT(&mc, target);

    /* Erster Takt: Rampe startet an theta^ = 0, keine Vorsteuerung. */
    assert(MOTION_CONTROLLER_UPDATE(&mc, &sensors));
    assert(mc.position_setpoint_q16 == 0);
    assert(mc.velocity_feedforward_mdps == 0);

    for (n = 1U; n < 10000U; n++)
    {
        const int64_t expected = ((int64_t)n * step_q16 < ((int64_t)target << 16))
                                     ? (int64_t)n * step_q16
                                     : ((int64_t)target << 16);

        /* Wippe "folgt" exakt: Vorsprung-Begrenzung greift nicht. */
        sensors.angle_raw_mdeg = (int32_t)(mc.position_setpoint_q16 >> 16);
        assert(MOTION_CONTROLLER_UPDATE(&mc, &sensors));
        /* Kein Rundungsdrift: Q16 summiert exakt. */
        if (mc.position_setpoint_q16 != expected)
        {
            /* Begrenzung durch theta^ (Beobachter folgt mit Verzug) erlaubt
             * nur Zurueckbleiben, nie Ueberschiessen. */
            assert(mc.position_setpoint_q16 < expected);
        }
        if (mc.position_setpoint_q16 == ((int64_t)target << 16))
        {
            break;
        }
        assert(mc.velocity_feedforward_mdps <= 2000);
    }
    assert(mc.position_setpoint_q16 == ((int64_t)target << 16));

    /* Ziel erreicht: Vorsteuerung 0. */
    assert(MOTION_CONTROLLER_UPDATE(&mc, &sensors));
    assert(mc.velocity_feedforward_mdps == 0);

    MOTION_CONTROLLER_GET_DIAG(&mc, &diag);
    assert(diag.position_setpoint_mdeg == target);
    assert(diag.position_target_mdeg == target);
    assert(diag.update_count == mc.update_count);
    assert(diag.current_setpoint_mA >= MOTION_CURRENT_MIN_MA);
    assert(diag.current_setpoint_mA <= MOTION_CURRENT_MAX_MA);
    printf("ramp q16: %lu steps to %ld mdeg\n", (unsigned long)n, (long)target);
}

static void test_ramp_velocity_feedforward(void)
{
    static motion_controller_t mc;
    static sensor_data_t sensors;
    uint32_t n;

    memset(&sensors, 0, sizeof(sensors));
    sensors.angle_raw_valid = true;

    assert(MOTION_CONTROLLER_INIT(&mc));
    MOTION_CONTROLLER_SET_POSITION_SETPOINT(&mc, 100000);
    assert(MOTION_CONTROLLER_UPDATE(&mc, &sensors));
    for (n = 0U; n < 20U; n++)
    {
        sensors.angle_raw_mdeg = (int32_t)(mc.position_setpoint_q16 >> 16);
        assert(MOTION_CONTROLLER_UPDATE(&mc, &sensors));
    }
    /* Voller Rampenschritt: v_ff = Rate (2000 mdps), unabhaengig vom Takt. */
    assert(mc.velocity_feedforward_mdps == 2000);
    puts("ramp feedforward: 2000 mdps");
}

static void test_current_limits(void)
{
    static motion_controller_t mc;
    static sensor_data_t sensors;
    uint32_t n;

    memset(&sensors, 0, sizeof(sensors));
    sensors.angle_raw_valid = true;
    sensors.angle_raw_mdeg = 40000;

    assert(MOTION_CONTROLLER_INIT(&mc));
    MOTION_CONTROLLER_SET_POSITION_SETPOINT(&mc, 40000);
    assert(MOTION_CONTROLLER_UPDATE(&mc, &sensors));
    /* Wippe bleibt weit unter dem Sollwert: Strom laeuft in die Grenze, der
     * Beobachter bekommt den begrenzten Strom (d^ bleibt beschraenkt). */
    for (n = 0U; n < 3000U; n++)
    {
        sensors.angle_raw_mdeg = 40000 - 5000;
        assert(MOTION_CONTROLLER_UPDATE(&mc, &sensors));
        assert(mc.current_setpoint_mA <= MOTION_CURRENT_MAX_MA);
        assert(mc.current_setpoint_mA >= MOTION_CURRENT_MIN_MA);
    }
    assert(mc.current_setpoint_mA == MOTION_CURRENT_MAX_MA);
    printf("current limit: %ld mA, d^ %ld mA\n", (long)mc.current_setpoint_mA, (long)mc.obs_load_mA);
}

int main(void)
{
    test_observer_vector();
    test_setpoint_ramp_q16();
    test_ramp_velocity_feedforward();
    test_current_limits();
    puts("motion_controller_test passed");
    return 0;
}
