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
// #define PI_KP 39322  /* Q16: Kp = 0.6 */
// #define PI_KI 2048   /* Q16: Ki*Ts = 0.03125 */
#include "controllers/controller_gains_config.h"
#define PI_KP CURRENT_PI_KP_Q16
#define PI_KI CURRENT_PI_KI_Q16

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

static current_controller_t *update_instance;

static uint32_t current_controller_lock(void)
{
	const uint32_t primask = __get_PRIMASK();
	__disable_irq();
	return primask;
}

static void current_controller_unlock(uint32_t primask)
{
	__set_PRIMASK(primask);
}

static void current_update_cb(uint16_t current, void *context)
{
	current_controller_t *inst = (current_controller_t *)context;
	const int32_t filtered = iir_update(&inst->current_filter, current);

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

	inst->measured_current_mA = CALIBRATION_RAW_TO_PHYSICAL(&inst->cal, filtered);
	inst->raw_current_mA = CALIBRATION_RAW_TO_PHYSICAL(&inst->cal, current);
	inst->measurement_sequence++;
}

void CURRENT_CONTROLLER_UPDATE(current_controller_t *inst)
{
	int32_t measured;
	int32_t raw;
	int32_t setpoint;
	int32_t open_loop_duty;
	uint32_t sequence;
	uint32_t primask;
	bool enabled;
	bool open_loop;
	current_controller_sample_hook_t sample_hook;
	void *sample_hook_context;
	int32_t output = 0;

	if (inst == NULL)
	{
		return;
	}

	primask = current_controller_lock();
	sequence = inst->measurement_sequence;
	if (sequence == inst->processed_measurement_sequence)
	{
		current_controller_unlock(primask);
		return;
	}
	inst->missed_measurement_samples +=
		sequence - inst->processed_measurement_sequence - 1U;
	inst->processed_measurement_sequence = sequence;
	measured = inst->measured_current_mA;
	raw = inst->raw_current_mA;
	setpoint = inst->current_setpoint;
	enabled = inst->enable;
	open_loop = inst->open_loop;
	open_loop_duty = inst->open_loop_duty;
	sample_hook = inst->sample_hook;
	sample_hook_context = inst->sample_hook_context;
	current_controller_unlock(primask);

	inst->last_error = setpoint - measured;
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
			primask = current_controller_lock();
			inst->enable = false;
			SUPERVISOR_CONTROLLER_SET_DRIVE_ACTIVE(inst->supervisor, false);
			current_controller_unlock(primask);
			pi_reset(&inst->pi, 0);
			enabled = false;
		}
	}

	if (enabled && open_loop)
	{
		output = open_loop_duty;
		if (output > OUTPUT_LIMIT)
		{
			output = OUTPUT_LIMIT;
		}
		else if (output < -OUTPUT_LIMIT)
		{
			output = -OUTPUT_LIMIT;
		}
	}
	else if (enabled)
	{
		output = pi_update(&inst->pi, setpoint, measured);
	}
	inst->last_output = output;

	if (enabled && output > 0)
	{
		Set_HalfBridge1_Duty(0U);
		Set_HalfBridge2_Duty((uint32_t)output);
	}
	else if (enabled && output < 0)
	{
		Set_HalfBridge1_Duty((uint32_t)(-output));
		Set_HalfBridge2_Duty(0U);
	}
	else
	{
		Set_HalfBridge1_Duty(0U);
		Set_HalfBridge2_Duty(0U);
	}

	if (sample_hook != NULL)
	{
		const current_controller_sample_t sample = {
			.setpoint_mA = setpoint,
			.measured_mA = measured,
			.raw_mA      = raw,
			.output      = output,
			.enabled     = enabled,
		};
		sample_hook(sample_hook_context, &sample);
	}
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if ((htim->Instance == TIM4) && (update_instance != NULL))
	{
		CURRENT_CONTROLLER_UPDATE(update_instance);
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
	inst->measured_current_mA = 0;
	inst->raw_current_mA = 0;
	inst->measurement_sequence = 0U;
	inst->processed_measurement_sequence = 0U;
	inst->missed_measurement_samples = 0U;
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

	update_instance = inst;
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
	uint32_t primask;
	bool next_enable;

	if (inst == NULL)
	{
		return;
	}

	primask = current_controller_lock();
	next_enable = enable &&
		inst->zero_calibration_complete &&
		((inst->supervisor == NULL) ||
		 !SUPERVISOR_CONTROLLER_IS_TRIPPED(inst->supervisor));

	if (inst->enable && !next_enable)
	{
		pi_reset(&inst->pi, 0);
	}
	inst->enable = next_enable;
	SUPERVISOR_CONTROLLER_SET_DRIVE_ACTIVE(inst->supervisor, next_enable);
	current_controller_unlock(primask);
}

void CURRENT_CONTROLLER_CALIBRATE_ZERO(current_controller_t *inst)
{
	if (inst == NULL)
	{
		return;
	}

	const uint32_t primask = current_controller_lock();
	inst->enable = false;
	SUPERVISOR_CONTROLLER_SET_DRIVE_ACTIVE(inst->supervisor, false);
	pi_reset(&inst->pi, 0);
	Set_HalfBridge1_Duty(0U);
	Set_HalfBridge2_Duty(0U);
	inst->zero_calibration_active = false;
	inst->zero_calibration_count = 0U;
	inst->zero_calibration_sum = 0;
	inst->zero_calibration_complete = false;
	inst->zero_calibration_active = true;
	current_controller_unlock(primask);
}

bool CURRENT_CONTROLLER_IS_ZERO_CALIBRATION_COMPLETE(const current_controller_t *inst)
{
	return (inst != NULL) && inst->zero_calibration_complete;
}

void CURRENT_CONTROLLER_SET_CURRENT_INT_32(current_controller_t *inst, int32_t current)
{
	if (inst != NULL)
	{
		const uint32_t primask = current_controller_lock();
		inst->current_setpoint = current;
		current_controller_unlock(primask);
	}
}

void CURRENT_CONTROLLER_SET_OPEN_LOOP(current_controller_t *inst, bool enable, int32_t duty)
{
	if (inst == NULL)
	{
		return;
	}

	const uint32_t primask = current_controller_lock();
	inst->open_loop_duty = duty;
	if (inst->open_loop && !enable)
	{
		pi_reset(&inst->pi, 0);
	}
	inst->open_loop = enable;
	current_controller_unlock(primask);
}

void CURRENT_CONTROLLER_SET_SAMPLE_HOOK(current_controller_t *inst,
                                        current_controller_sample_hook_t hook,
                                        void *context)
{
	if (inst == NULL)
	{
		return;
	}

	uint32_t primask = current_controller_lock();
	inst->sample_hook = NULL;
	inst->sample_hook_context = context;
	inst->sample_hook = hook;
	current_controller_unlock(primask);
}
