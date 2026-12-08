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

/* ------------------------------------------------------------------ */
/* MECH_OP: Stromsprung am Arbeitspunkt, 10 kHz (Totzeit-Messung)      */
/* (docs/arbeitspaket-bandbreite-5x.md, Aufgabe 1;                     */
/*  Auswertung tools/delay_fit.py)                                     */
/* ------------------------------------------------------------------ */
/* Ablauf: Der Motion-Controller faehrt die Wippe auf MECH_OP_SETPOINT_MDEG
 * und haelt sie dort MECH_OP_HOLD_MS ruhig. Dann wird der Strom auf dem
 * aktuellen Wert eingefroren (Lageregelung aus); nach dem Vorlauf springt er
 * um den Listeneintrag, und Strom und Rohwinkel werden mit 10 kHz
 * aufgezeichnet. Danach Bruecke aus: die Wippe faellt auf den unteren
 * Anschlag (wie nach jeder Messung).
 * Keine Haftreibung (Wippe frei), Stromregler mit den aktuellen Gains. */

/* 1 = automatische Messung ist MECH_OP (hat Vorrang vor SYSID). */
#ifndef STEP_AUTO_MECH_OP
#define STEP_AUTO_MECH_OP          0
#endif
#ifndef MECH_OP_SETPOINT_MDEG
#define MECH_OP_SETPOINT_MDEG      46000
#endif
/* Sprunghoehen in mA, je Messung ein Eintrag. Beide Vorzeichen: ein
 * Unterschied zeigt Reibung bzw. Asymmetrie. Gross genug fuer die Totzeit-
 * Schaetzung (Simulation mit 20 mdeg Rauschen: 30 mA -> Td 1.6 ms zu klein,
 * 60 mA -> 0.4 ms zu klein), klein genug fuer das Supervisor-Band:
 * 60 mA -> ~3.1 deg nach 130 ms (Abbruch bei MECH_OP_MAX_DEVIATION_MDEG). */
#ifndef MECH_OP_STEP_LIST
#define MECH_OP_STEP_LIST          { 50, -50, 60, -60 }
#endif
#ifndef MECH_OP_HOLD_MS
#define MECH_OP_HOLD_MS            3000U
#endif
/* Ruhig = Sollwert-Rampe am Ziel und |Winkel - Sollwert| unter diesem Band. */
#ifndef MECH_OP_SETTLED_BAND_MDEG
#define MECH_OP_SETTLED_BAND_MDEG  200
#endif
/* Aufzeichnung abbrechen (Strom 0), wenn die Wippe weiter auslenkt. Muss
 * unter dem Abstand zur Supervisor-Grenze bleiben (46 - 42 = 4 deg). */
#ifndef MECH_OP_MAX_DEVIATION_MDEG
#define MECH_OP_MAX_DEVIATION_MDEG 3500
#endif
#ifndef MECH_OP_MAX_STEP_MA
#define MECH_OP_MAX_STEP_MA        100
#endif
/* 10 kHz, 20 ms Vorlauf, 150 ms gesamt (1500 Samples = 12-KB-Puffer). */
#ifndef MECH_OP_DECIMATION
#define MECH_OP_DECIMATION         1U
#endif
#ifndef MECH_OP_PRETRIGGER
#define MECH_OP_PRETRIGGER         200U
#endif
#ifndef MECH_OP_SAMPLES
#define MECH_OP_SAMPLES            1500U
#endif

/* ------------------------------------------------------------------ */
/* SYSID: Identifikation im geschlossenen Kreis am Arbeitspunkt        */
/* (sysid.h, Auswertung tools/sysid_fit.py)                            */
/* ------------------------------------------------------------------ */

/* 1 = automatische Messung ist SYSID statt des Sprungversuchs oben. */
#ifndef STEP_AUTO_SYSID
#define STEP_AUTO_SYSID            1
#endif
/* Arbeitspunkte (mdeg); jede Messung nimmt den naechsten Eintrag. Mehrere
 * Punkte zeigen, wie stark sich die Strecke (Schwerkraftsteifigkeit) mit
 * dem Winkel aendert. Nach dem letzten Eintrag ist Schluss, ausser
 * STEP_AUTO_LIST_LOOP = 1. */
#ifndef SYSID_AUTO_SETPOINT_LIST
#define SYSID_AUTO_SETPOINT_LIST   { 46000 }
#endif
/* Spitzenwert der Multisinus-Anregung r auf dem Stromsollwert.
 * Der Stromsollwert i_cmd = Haltestrom + S*r darf NICHT durch 0 mA gehen
 * (Aufgabe 1b: ~40 ms Verzug am Nulldurchgang der Spulenkraft, Lose bzw.
 * Totzone). Der Regelkreis ueberhoeht die Anregung: S = 1/(1+L) hat
 * Ms ~ 1.6, und die Tabelle hat Crestfaktor 1.72, also
 *     max |i_cmd - Haltestrom| ~ 1.76 * Amplitude   (gerechnet, Beobachter-Regler)
 * Haltestrom bei 46 deg: 35..40 mA gemessen (MECH_OP), 25 mA laut Kennlinie.
 * Mit 40 mA lief der Sollwert bis -35 mA; mit 15 mA bleibt er bei 35 mA
 * Haltestrom nominal >= 9 mA. Dazu kommt das Reglerrauschen (~9 mA rms), deshalb
 * zusaetzlich SYSID_MIN_COMMAND_MA (Untergrenze) und die Pruefung der Haltephase
 * (tools/hold_check.py). Folge: Anregung je Linie nur ~2.6 mA (SNR bei 100 Hz < 1 je Lauf, bei 50 Hz
 * ~1.6): mehrere Laeufe mitteln (sysid_fit.py --combine) oder Teilband messen,
 * siehe docs/arbeitspaket-bandbreite-5x.md, Messanleitung Aufgabe 2.
 * Die Ausgabe meldet command_min_mA / zero_crossing; sysid_fit.py warnt. */
#ifndef SYSID_AUTO_AMPLITUDE_MA
#define SYSID_AUTO_AMPLITUDE_MA    15
#endif
/* Untergrenze des Stromsollwerts (Regler + Anregung) waehrend der Anregung in mA.
 * Haelt die Spulenkraft einseitig (Aufgabe 1b: Lose am Nulldurchgang); der
 * Regler-Stromrauschen (~9 mA rms bei 7 mdeg) laesst den Sollwert sonst auch
 * bei kleiner Amplitude gelegentlich unter 0 mA fallen. Eingriffe werden gezaehlt
 * (command_clamped im Kopf, sysid_fit.py warnt ab ~2 %). 0 = aus (Nulldurchgang erlaubt). */
#ifndef SYSID_MIN_COMMAND_MA
#define SYSID_MIN_COMMAND_MA       5
#endif
/* Aufgezeichnete Perioden zu je 0.5 s (1 kHz, N = 500). Max. 3 wegen des
 * 12-KB-Puffers (8 Byte je Sample = 1536 Samples); fuer feinere Aufloesung
 * mehrere Laeufe mitteln (tools/sysid_fit.py mit mehreren Dateien). */
#ifndef SYSID_AUTO_PERIODS
#define SYSID_AUTO_PERIODS         3U
#endif
/* Einschwingzeit am Arbeitspunkt vor der Anregung. */
#ifndef SYSID_AUTO_HOLD_MS
#define SYSID_AUTO_HOLD_MS         3000U
#endif
/* Abbruch, wenn der Winkel waehrend der Anregung weiter abweicht. */
#ifndef SYSID_AUTO_MAX_DEVIATION_MDEG
#define SYSID_AUTO_MAX_DEVIATION_MDEG  10000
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
