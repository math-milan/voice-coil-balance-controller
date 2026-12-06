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
 * Sehr konservativ gewaehlt: Kp = 0.6       -> kp = 39322
 *                            Ki*Ts = 0.03125 -> ki = 2048
 * Reale Werte muessen am Antrieb eingestellt werden.
 * Ein Wert von 0 bedeutet: Regler liefert immer den Ausgang 0.
 */
#define PI_KP 39322  /* Q16: Kp = 0.6 */
#define PI_KI 2048   /* Q16: Ki*Ts = 0.03125 */

#define FILTER_ORDER 1
#define CURRENT_ZERO_CALIBRATION_SAMPLES 256U

/*
 * ---------------------------------------------------------------------
 * FILTERKOEFFIZIENTEN
 * ---------------------------------------------------------------------
 * FIR-Tiefpass (gleitender Mittelwert ueber 2 Abtastwerte).
 *
 * Simulink:
 * Numerator:   [0.5 0.5]
 * Denominator: [1 0]
 *
 * Uebertragungsfunktion:
 * H(z) = 0.5 + 0.5*z^-1
 *
 * Differenzengleichung:
 * y[n] = 0.5*x[n] + 0.5*x[n-1]
 *
 * Q14: 1.0 = 16384
 */
#define IIR_ONE       (1 << IIR_COEF_FRAC)   /* 1.0 in Q14 */

static const int32_t current_filter_b[FILTER_ORDER + 1] = {IIR_ONE * 0.5, IIR_ONE * 0.5};
static const int32_t current_filter_a[FILTER_ORDER + 1] = {IIR_ONE, 0};

static void current_update_cb(uint16_t current, void *context){
	current_controller_t *inst = (current_controller_t *)context;

	int32_t filtered = iir_update(&inst->current_filter, current);

	if (inst->zero_calibration_active)
	{
		inst->zero_calibration_sum += current;
		inst->zero_calibration_count++;

		if (inst->zero_calibration_count >= CURRENT_ZERO_CALIBRATION_SAMPLES)
		{
			const int32_t raw_zero =
				(inst->zero_calibration_sum + (int32_t)(CURRENT_ZERO_CALIBRATION_SAMPLES / 2U)) /
				(int32_t)CURRENT_ZERO_CALIBRATION_SAMPLES;
			CALIBRATION_SET_ZERO(&inst->cal, raw_zero);
			inst->zero_calibration_active = false;
			inst->zero_calibration_complete = true;
		}
	}

	int32_t measured = CALIBRATION_RAW_TO_PHYSICAL(&inst->cal, filtered);
	const int32_t setpoint = inst->current_setpoint;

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

	int32_t output = 0;

	if (inst->enable && inst->open_loop)
	{
		output = inst->open_loop_duty;
		if (output > OUTPUT_LIMIT)
		{
			output = OUTPUT_LIMIT;
		}
		else if (output < -OUTPUT_LIMIT)
		{
			output = -OUTPUT_LIMIT;
		}
	}
	else if (inst->enable)
	{
		output = pi_update(&inst->pi, setpoint, measured);
	}
	inst->last_output = output;

    // 4. H-Brücke ansteuern
    if (inst->enable && output > 0)
    {
        Set_HalfBridge1_Duty(0);
        Set_HalfBridge2_Duty(output);
    }
    else if (inst->enable && output < 0)
    {
        Set_HalfBridge1_Duty(-output);
        Set_HalfBridge2_Duty(0);
    }
    else
    {
        Set_HalfBridge1_Duty(0);
        Set_HalfBridge2_Duty(0);
    }

	if (inst->sample_hook != NULL)
	{
		const current_controller_sample_t sample = {
			.setpoint_mA = setpoint,
			.measured_mA = measured,
			.raw_mA      = CALIBRATION_RAW_TO_PHYSICAL(&inst->cal, current),
			.output      = output,
			.enabled     = inst->enable,
		};
		inst->sample_hook(inst->sample_hook_context, &sample);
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
	inst->open_loop   = false;
	inst->open_loop_duty = 0;
	inst->sample_hook = NULL;
	inst->sample_hook_context = NULL;
	inst->zero_calibration_active = false;
	inst->zero_calibration_count = 0U;
	inst->zero_calibration_sum = 0;
	inst->zero_calibration_complete = false;

	ADC_RegisterCurrentCallback(current_update_cb, inst);

}

void CURRENT_CONTROLLER_BIND_SENSOR(current_controller_t *inst, sensor_controller_t *sensor)
{
	if (inst != NULL)
	{
		inst->sensor = sensor;
	}
}

void CURRENT_CONTROLLER_BIND_SUPERVISOR(current_controller_t *inst, supervisor_controller_t *supervisor)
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

	const bool next_enable = enable &&
		inst->zero_calibration_complete &&
		((inst->supervisor == NULL) ||
		 !SUPERVISOR_CONTROLLER_IS_TRIPPED(inst->supervisor));

	if (inst->enable && !next_enable)
	{
		pi_reset(&inst->pi, 0);
	}
	inst->enable = next_enable;
}

void CURRENT_CONTROLLER_CALIBRATE_ZERO(current_controller_t *inst)
{
	if (inst == NULL)
	{
		return;
	}

	CURRENT_CONTROLLER_ENABLE(inst, false);
	Set_HalfBridge1_Duty(0U);
	Set_HalfBridge2_Duty(0U);

	inst->zero_calibration_active = false;
	inst->zero_calibration_count = 0U;
	inst->zero_calibration_sum = 0;
	inst->zero_calibration_complete = false;
	inst->zero_calibration_active = true;
}

bool CURRENT_CONTROLLER_IS_ZERO_CALIBRATION_COMPLETE(const current_controller_t *inst)
{
	return (inst != NULL) && inst->zero_calibration_complete;
}

void CURRENT_CONTROLLER_SET_CURRENT_INT_32(current_controller_t *inst, int32_t current)
{
	if (inst != NULL)
	{
		inst->current_setpoint = current;
	}
}

void CURRENT_CONTROLLER_SET_OPEN_LOOP(current_controller_t *inst, bool enable, int32_t duty)
{
	if (inst == NULL)
	{
		return;
	}

	inst->open_loop_duty = duty;
	if (inst->open_loop && !enable)
	{
		pi_reset(&inst->pi, 0);
	}
	inst->open_loop = enable;
}

void CURRENT_CONTROLLER_SET_SAMPLE_HOOK(current_controller_t *inst,
                                        current_controller_sample_hook_t hook,
                                        void *context)
{
	if (inst == NULL)
	{
		return;
	}

	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	inst->sample_hook = NULL;
	inst->sample_hook_context = context;
	inst->sample_hook = hook;
	__set_PRIMASK(primask);
}
