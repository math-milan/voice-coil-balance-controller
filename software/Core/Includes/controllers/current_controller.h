/*
 * current_controller.h
 *
 *  Created on: Nov 13, 2026
 *      Author: gustj
 */

#ifndef CORE_INCLUDES_CURRENT_CONTROLLER_H_
#define CORE_INCLUDES_CURRENT_CONTROLLER_H_

#define OUTPUT_LIMIT 2000

#include <stdint.h>
#include <stdbool.h>

#include "hardware/pwm.h"
#include "hardware/adc_acquisition.h"
#include "common/filter.h"
#include "common/pi_controller.h"
#include "common/calibration.h"
#include "controllers/sensor_controller.h"
#include "controllers/supervisor_controller.h"

typedef struct {

	iir_filter_t current_filter;
	pi_ctrl_t pi;

	calibration_t cal;
	sensor_controller_t *sensor;
	supervisor_controller_t *supervisor;

	volatile bool zero_calibration_active;
	volatile uint32_t zero_calibration_count;
	volatile int32_t zero_calibration_sum;
	volatile bool zero_calibration_complete;

	volatile int32_t current_setpoint;
	volatile bool enable;

	/* Letzte Regler-Innengroessen (in der ISR mitschrieben, fuer Telemetrie). */
	volatile int32_t last_output;   /* PI-Ausgang (= Stellgroesse) */
	volatile int32_t last_error;    /* current_setpoint - gemessener Strom (mA) */

} current_controller_t;

void CURRENT_CONTROLLER_INIT(current_controller_t *inst);

void CURRENT_CONTROLLER_BIND_SENSOR(current_controller_t *inst, sensor_controller_t *sensor);

void CURRENT_CONTROLLER_BIND_SUPERVISOR(current_controller_t *inst, supervisor_controller_t *supervisor);

/* RUNTIME-CONFIGURATION: Gesperrten Regler erst nach Rueckkehr in sichere
 * Sensorbereiche zur Laufzeit wieder freigeben. */
bool CURRENT_CONTROLLER_RESET_SUPERVISOR(current_controller_t *inst);

/* RUNTIME-CONFIGURATION: Reglerfreigabe zur Laufzeit setzen. */
void CURRENT_CONTROLLER_ENABLE(current_controller_t *inst, bool enable);

/* RUNTIME-CONFIGURATION: Strom-Sollwert zur Laufzeit setzen (mA). */
void CURRENT_CONTROLLER_SET_CURRENT_INT_32(current_controller_t *inst, int32_t current);

/* Deaktiviert die Bruecke und startet eine Mittelwertkalibrierung fuer 0 A.
 * Nur im stromlosen Ruhezustand aufrufen. */
void CURRENT_CONTROLLER_CALIBRATE_ZERO(current_controller_t *inst);

/* Liefert true, wenn die laufende 0-A-Kalibrierung abgeschlossen ist. */
bool CURRENT_CONTROLLER_IS_ZERO_CALIBRATION_COMPLETE(const current_controller_t *inst);

void CURRENT_CONTROLLER_PROCESS_SAMPLE(current_controller_t *inst, uint16_t raw_current);

#endif /* CORE_INCLUDES_CURRENT_CONTROLLER_H_ */
