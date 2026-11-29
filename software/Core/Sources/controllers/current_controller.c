/*
 * current_controller.c
 *
 *  Created on: Nov 13, 2026
 *      Author: gustj
 */

#include "controllers/current_controller.h"

#include <stddef.h>

/*
 * ---------------------------------------------------------------------
 * PLATZHALTER-REGLERVERSTAERKUNGEN  --  HIER ANPASSEN
 * ---------------------------------------------------------------------
 * Erfundene Werte, Format Q16 (1.0 == (1 << PI_GAIN_FRAC) == 65536).
 *   kp = Kp            (P-Anteil)
 *   ki = Ki * Ts       (I-Anteil, Ts = Abtastzeit in s)
 * Gewaehlt:  Kp = 0.5      -> kp = 32768
 *            Ki*Ts = 0.01  -> ki = 655
 * Reale Werte muessen am Antrieb eingestellt werden.
 * Ein Wert von 0 bedeutet: Regler liefert immer den Ausgang 0.
 */
#define PI_KP 32768   /* Q16: Kp    = 0.5   -- HIER ANPASSEN */
#define PI_KI 655     /* Q16: Ki*Ts = 0.01  -- HIER ANPASSEN */

#define FILTER_ORDER 1

/*
 * ---------------------------------------------------------------------
 * PLATZHALTER-FILTERKOEFFIZIENTEN  --  HIER ANPASSEN
 * ---------------------------------------------------------------------
 * Erfundener Wert: 1. Ordnung Tiefpass mit Glättungsfaktor K = 0.25.
 * Direktform II transponiert (siehe common/filter.h), Q14 (1.0 == 16384):
 *   y[n] = b0*x[n] + s[0]
 *   s[0] = b1*x[n] - a1*y[n]
 * Fuer einen Tiefpass gilt:  b0 = K,  b1 = 0,  a1 = K - 1
 * (a[0] wird ignoriert, ist 1.0.)  DC-Verstaerkung = 1.
 * Reale Koeffizienten mit iir_coeffs.py berechnen und unten eintragen.
 */
#define IIR_ONE       (1 << IIR_COEF_FRAC)   /* 1.0 in Q14 */
#define FILTER_K_Q14  4096                   /* K = 0.25  -- HIER ANPASSEN */
static const int32_t current_filter_b[FILTER_ORDER + 1] = {FILTER_K_Q14, 0};
static const int32_t current_filter_a[FILTER_ORDER + 1] = {IIR_ONE, FILTER_K_Q14 - IIR_ONE};



static void current_update_cb(uint16_t current, void *context){
	current_controller_t *inst = (current_controller_t *)context;

	int32_t filtered = iir_update(&inst->current_filter, current);


	int32_t measured = CALIBRATION_RAW_TO_PHYSICAL(&inst->cal, filtered);

	/* Messwert und Regler-Innengroessen fuer die Telemetrie mitschreiben. */
	inst->last_error  = inst->current_setpoint - measured;

	if (inst->sensor != NULL)
	{
		SENSOR_CONTROLLER_SET_CURRENT(inst->sensor, measured);
	}

	if (inst->supervisor != NULL)
	{
		sensor_data_t data;
		const sensor_data_t *data_ptr = NULL;

		if (inst->sensor != NULL)
		{
			data = SENSOR_CONTROLLER_GET_DATA(inst->sensor);
			data_ptr = &data;
		}

		if (SUPERVISOR_CONTROLLER_UPDATE_CURRENT(inst->supervisor, data_ptr))
		{
			inst->enable = false;
			pi_reset(&inst->pi, 0);
		}
	}

	int32_t output = (inst->enable) ? pi_update(&inst->pi, inst->current_setpoint, measured) : 0;
	inst->last_output = output;

    // 4. H-Brücke ansteuern
    if (inst->enable && output > 0)
    {
        Set_HalfBridge1_Duty(output);
        Set_HalfBridge2_Duty(0);
    }
    else if (inst->enable && output < 0)
    {
        Set_HalfBridge1_Duty(0);
        Set_HalfBridge2_Duty(-output);
    }
    else
    {
        Set_HalfBridge1_Duty(0);
        Set_HalfBridge2_Duty(0);
    }
}

void CURRENT_CONTROLLER_PROCESS_SAMPLE(current_controller_t *inst, uint16_t raw_current)
{
	if (inst != NULL)
	{
		current_update_cb(raw_current, inst);
	}
}

/// @brief Initializes the current controller
/// @param inst 
void CURRENT_CONTROLLER_INIT(current_controller_t *inst){

	iir_init(&inst->current_filter, FILTER_ORDER, current_filter_b, current_filter_a);
	pi_init(&inst->pi, PI_KP, PI_KI, -OUTPUT_LIMIT, OUTPUT_LIMIT);
	CALIBRATION_INIT(&inst->cal, CAL_TYPE_CURRENT);

	inst->enable      = false;
	inst->sensor      = NULL;
	inst->supervisor  = NULL;
	inst->current_setpoint = 0;
	inst->last_output = 0;
	inst->last_error  = 0;

	ADC_RegisterCurrentCallback(current_update_cb, inst);

}

void CURRENT_CONTROLLER_BIND_SENSOR(current_controller_t *inst, sensor_controller_t *sensor)
{
	if (inst != NULL)
	{
		inst->sensor = sensor;
	}
}

void CURRENT_CONTROLLER_BIND_SUPERVISOR(current_controller_t *inst,
                                        supervisor_controller_t *supervisor)
{
	if (inst != NULL)
	{
		inst->supervisor = supervisor;
	}
}

bool CURRENT_CONTROLLER_RESET_SUPERVISOR(current_controller_t *inst)
{
	sensor_data_t data;

	if ((inst == NULL) || (inst->supervisor == NULL) || (inst->sensor == NULL))
	{
		return false;
	}

	data = SENSOR_CONTROLLER_GET_DATA(inst->sensor);
	if (!SUPERVISOR_CONTROLLER_RESET(inst->supervisor, &data))
	{
		return false;
	}

	pi_reset(&inst->pi, 0);
	return true;
}

void CURRENT_CONTROLLER_ENABLE(current_controller_t *inst, bool enable)
{
	if (inst == NULL)
	{
		return;
	}

	inst->enable = enable &&
		((inst->supervisor == NULL) ||
		 !SUPERVISOR_CONTROLLER_IS_TRIPPED(inst->supervisor));
}

void CURRENT_CONTROLLER_SET_CURRENT_INT_32(current_controller_t *inst, int32_t current)
{
	if (inst != NULL)
	{
		inst->current_setpoint = current;
	}
}
