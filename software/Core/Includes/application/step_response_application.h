#ifndef STEP_RESPONSE_APPLICATION_H_
#define STEP_RESPONSE_APPLICATION_H_

/*
 * Mess-Applikation fuer die Reglerauslegung (Alternative zu
 * motor_controller_application, Auswahl zur Compile-Zeit in main.c).
 *
 * Nur Sensorik, Supervisor und Stromregler laufen; Positions- und
 * Drehzahlregler sind nicht aktiv. Sprungantworten werden per Kommando
 * ueber USART3 ausgeloest (siehe step_response.h und HELP-Kommando), im
 * RAM gepuffert und nach der Messung ueber USART3 ausgegeben.
 */

#include <stdbool.h>
#include <stdint.h>

#include "application/step_response.h"
#include "controllers/current_controller.h"
#include "controllers/motion_controller.h"
#include "controllers/sensor_controller.h"
#include "controllers/supervisor_controller.h"

typedef enum {
    SR_APP_INITIATED = 0,   /* Sensor-Anlauf und 0-A-Kalibrierung */
    SR_APP_IDLE,            /* Bruecke aus, wartet auf Kommandos */
    SR_APP_MEASURING,       /* Sprungantwort laeuft */
    SR_APP_ERROR            /* Supervisor ausgeloest, RESET noetig */
} step_response_application_state_t;

typedef struct
{
    sensor_controller_t sensor;
    supervisor_controller_t supervisor;
    current_controller_t current;
    step_response_t step;

    /* Nicht aktiv; nur damit die CSV-Telemetrie ihr Format behaelt (Spalten = 0). */
    motion_controller_t motion_unused;

    step_response_application_state_t state;
    bool initialized;
    uint32_t startup_tick;
    bool stream_after_step;     /* Telemetrie-Streaming nach der Messung wiederherstellen */

} step_response_application_t;

/* Call after HAL_Init(), system-clock setup, and I2C1 initialization. */
bool STEP_RESPONSE_APPLICATION_INIT(step_response_application_t *inst,
                                    I2C_HandleTypeDef *hi2c);

/* Call continuously from the foreground loop. */
void STEP_RESPONSE_APPLICATION_UPDATE(step_response_application_t *inst);

#endif /* STEP_RESPONSE_APPLICATION_H_ */
