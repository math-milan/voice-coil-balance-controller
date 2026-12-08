/*
 * app_select.h
 *
 * ---------------------------------------------------------------------
 * Applikation  --  HIER ZUR COMPILE-ZEIT WAEHLEN
 * ---------------------------------------------------------------------
 * APP_VOICE_COIL_CONTROLLER: Positionsregelung der Wippe (Tauchspule, Kaskade).
 * APP_DC_MOTOR_CONTROLLER:   Vorlage fuer gewoehnlichen DC-Motor (gleiche HW).
 * APP_STEP_RESPONSE:    Sprungantwort-Messungen fuer die Reglerauslegung,
 *                       gesteuert ueber USART3 (siehe tools/step_response.py).
 * Kann auch per Compiler-Option gesetzt werden, z.B. -DAPPLICATION=2.
 */
#ifndef APP_SELECT_H_
#define APP_SELECT_H_

#define APP_VOICE_COIL_CONTROLLER 1
#define APP_STEP_RESPONSE    2
#define APP_DC_MOTOR_CONTROLLER 3

#ifndef APPLICATION
#define APPLICATION APP_VOICE_COIL_CONTROLLER
#endif

#endif /* APP_SELECT_H_ */
