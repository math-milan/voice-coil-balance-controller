/*
 * step_response_config.h
 *
 * Sprungantwort-Versuch, zur Compile-Zeit festgelegt.
 *
 * Die Applikation startet den Versuch nach dem Anlauf selbststaendig
 * (kein Kommando ueber USART3 noetig) und gibt die Daten als Block
 * "#STEP_BEGIN" ... "#STEP_END" aus. tools/step_response.py hoert nur zu.
 *
 * Jeder Wert kann auch per Compiler-Option ueberschrieben werden,
 * z. B. -DSTEP_AUTO_TYPE=STEP_TYPE_CURRENT -DSTEP_AUTO_STEP=200.
 *
 * VOR HARDWAREBETRIEB PRUEFEN: Die Bruecke wird ohne weiteres Zutun
 * angesteuert, sobald die Sensoren bereit sind.
 */

#ifndef APPLICATION_STEP_RESPONSE_CONFIG_H_
#define APPLICATION_STEP_RESPONSE_CONFIG_H_

#include "application/step_response.h"

/* Versuch:
 *   STEP_TYPE_VOLTAGE     Duty-Sprung im offenen Kreis (base/step in Duty, von PWM_ARR)
 *   STEP_TYPE_CURRENT     Stromsollwertsprung, Stromregler geschlossen (mA)
 *   STEP_TYPE_MECHANICAL  Stromsollwertsprung, Strom -> Winkel (mA) */
#ifndef STEP_AUTO_TYPE
#define STEP_AUTO_TYPE          STEP_TYPE_MECHANICAL
#endif

/* Grundwert und Sprunghoehe (Duty bzw. mA); nach dem Sprung gilt base + step. */
#ifndef STEP_AUTO_BASE
#define STEP_AUTO_BASE          0
#endif
#ifndef STEP_AUTO_STEP
#define STEP_AUTO_STEP          100
#endif

/* Messreihe: Ist STEP_AUTO_STEP_LIST definiert, nimmt jede Messung die
 * naechste Sprunghoehe aus der Liste (STEP_AUTO_STEP wird dann ignoriert).
 * Nach dem letzten Eintrag ist Schluss, ausser STEP_AUTO_LIST_LOOP = 1.
 * Zum Abschalten die Zeile auskommentieren.
 * Auswertung der MECH-Reihe: tools/mech_fit.py */
#ifndef STEP_AUTO_STEP_LIST
#define STEP_AUTO_STEP_LIST     { 70, 85, 100, 115 }
#endif
#ifndef STEP_AUTO_LIST_LOOP
#define STEP_AUTO_LIST_LOOP     0
#endif

/* Regeltakte je Sample (1 = 10 kHz, 20 = 500 Hz), Samples vor dem Sprung,
 * Samples insgesamt (max. STEP_RESPONSE_MAX_SAMPLES), Einschwingzeit auf base.
 * MECH-Reihe: 2 -> 5 kHz, 1500 Samples = 300 ms (Wippe bleibt unter 60 deg). */
#ifndef STEP_AUTO_DECIMATION
#define STEP_AUTO_DECIMATION    2U
#endif
#ifndef STEP_AUTO_PRETRIGGER
#define STEP_AUTO_PRETRIGGER    100U
#endif
#ifndef STEP_AUTO_SAMPLES
#define STEP_AUTO_SAMPLES       1500U
#endif
#ifndef STEP_AUTO_SETTLE_MS
#define STEP_AUTO_SETTLE_MS     100U
#endif

/* Wartezeit nach dem Anlauf (READY) bis zur ersten Messung. */
#ifndef STEP_AUTO_START_DELAY_MS
#define STEP_AUTO_START_DELAY_MS   1000U
#endif

/* Pause nach dem Ende der Datenausgabe bis zur naechsten Messung.
 * 0 = nur eine Messung je Reset. Mit Wiederholung kann das Tool jederzeit
 * gestartet werden und nimmt den naechsten vollstaendigen Block. */
#ifndef STEP_AUTO_REPEAT_MS
#define STEP_AUTO_REPEAT_MS        10000U
#endif

#endif /* APPLICATION_STEP_RESPONSE_CONFIG_H_ */
