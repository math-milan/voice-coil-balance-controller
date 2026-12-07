/*
 * current_controller.h
 *
 *  Created on: Nov 13, 2026
 *      Author: gustj
 */

#ifndef CORE_INCLUDES_CURRENT_CONTROLLER_H_
#define CORE_INCLUDES_CURRENT_CONTROLLER_H_

#define OUTPUT_LIMIT 2000

/* PWM-, ADC- und TIM4-Stromregler-Update-Rate. */
#define CURRENT_CONTROLLER_SAMPLE_RATE_HZ 10000U

#include <stdint.h>
#include <stdbool.h>

#include "hardware/pwm.h"
#include "hardware/adc_acquisition.h"
#include "common/filter.h"
#include "common/pi_controller.h"
#include "common/calibration.h"
#include "controllers/sensor_controller.h"
#include "controllers/supervisor_controller.h"

/* Werte eines Regeltakts, an den optionalen Sample-Hook uebergeben. */
typedef struct {
	int32_t setpoint_mA;    /* in diesem Takt wirksamer Sollwert */
	int32_t measured_mA;    /* gefilterter Strom (Regler-Istwert) */
	int32_t raw_mA;         /* ungefilterter, kalibrierter Strom */
	int32_t output;         /* Stellgroesse (Duty, +-OUTPUT_LIMIT, Bezug PWM_ARR) */
	bool enabled;           /* Bruecke in diesem Takt aktiv */
} current_controller_sample_t;

/* Wird nach einer neuen Strommessung aus CURRENT_CONTROLLER_UPDATE aufgerufen. */
typedef void (*current_controller_sample_hook_t)(void *context,
                                                 const current_controller_sample_t *sample);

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

	/* Aktuelle Messwerte und Sequenznummer, ausschliesslich im ADC-Callback gesetzt. */
	volatile int32_t measured_current_mA;
	volatile int32_t raw_current_mA;
	volatile uint32_t measurement_sequence;
	uint32_t processed_measurement_sequence;
	uint32_t missed_measurement_samples;

	volatile int32_t current_setpoint;
	volatile bool enable;

	/* Letzte Regler-Innengroessen fuer Telemetrie. */
	volatile int32_t last_output;   /* PI-Ausgang (= Stellgroesse) */
	volatile int32_t last_error;    /* current_setpoint - gemessener Strom (mA) */

	/* Offener Kreis: Stellgroesse direkt vorgeben (PI umgangen), z.B. fuer
	 * Spannungssprung-Messungen. Ueberwachung bleibt aktiv. */
	volatile bool open_loop;
	volatile int32_t open_loop_duty;

	current_controller_sample_hook_t sample_hook;
	void *sample_hook_context;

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

/* RUNTIME-CONFIGURATION: Offenen Kreis ein-/ausschalten. duty wird auf
 * +-OUTPUT_LIMIT begrenzt. Beim Ausschalten startet der PI stossfrei bei 0. */
void CURRENT_CONTROLLER_SET_OPEN_LOOP(current_controller_t *inst, bool enable, int32_t duty);

/* Registriert einen Hook (NULL zum Entfernen), der je Regeltakt laeuft. */
void CURRENT_CONTROLLER_SET_SAMPLE_HOOK(current_controller_t *inst,
                                        current_controller_sample_hook_t hook,
                                        void *context);

/* Verarbeitet den neuesten ADC-Messwert. Aus Vordergrund oder Timerkontext aufrufbar. */
void CURRENT_CONTROLLER_UPDATE(current_controller_t *inst);

#endif /* CORE_INCLUDES_CURRENT_CONTROLLER_H_ */
