#ifndef CONTROLLER_GAINS_CONFIG_H_
#define CONTROLLER_GAINS_CONFIG_H_

/*
 * Default-Verstaerkungen der PI-Regler (Q16, siehe pi_controller.h).
 * Werden beim Start verwendet, solange kein gueltiger EEPROM-Datensatz
 * vorliegt (siehe common/runtime_config.h).
 */

/* Stromregler: mA -> Duty */
#define CURRENT_PI_KP_Q16    238745   /* Kp = 3.643 Duty/mA */
#define CURRENT_PI_KI_Q16    9999     /* Ki*Ts */

/*
 * Positionsregler mit Zustandsbeobachter (motion_controller.c,
 * tools/observer_design.py): v_soll = Kp * (r - Winkel^), i = Kv * (v_soll - omega^).
 * Winkel^ und omega^ kommen aus dem Beobachter (kein Differenzierverzug),
 * der I-Anteil ist der beobachtete Laststrom (MOTION_OBS_L3). Die Ki-Werte
 * werden nicht verwendet. Q16 wie bisher, damit EEPROM-Datensatz und
 * CAN-Tuning (config_manager) unveraendert funktionieren.
 * ACHTUNG: Ein gueltiger EEPROM-Datensatz ueberschreibt diese Defaults. Ein
 * alter Satz (Kv = 42 LSB) ergibt mit dem Beobachter einen stabilen, aber
 * sehr weichen Kreis: neue Werte mit tools/comm_config.py schreiben.
 */

/* Positionsregler: mdeg -> mdps */
#define POSITION_PI_KP_Q16   269497   /* Kp = 4.112 1/s */
#define POSITION_PI_KI_Q16   0

/* Drehzahlregler: mdps -> mA */
#define SPEED_PI_KP_Q16      842      /* Kv = 0.01285 mA/mdps (vorher 0.00064) */
#define SPEED_PI_KI_Q16      0

/*
 * Haltestrom-Kennlinie (mA ueber Winkel, linear interpoliert, aussen konstant).
 * VORLAEUFIG: 41..42 deg und 53.7 deg aus der Telemetrie vom 06.12.
 * (Beschleunigung ~0), 46 deg aus SYSID (17..32 mA), dazwischen interpoliert.
 * Genauer messen: SYSID an mehreren Winkeln (SYSID_AUTO_SETPOINT_LIST), der
 * Mittelwert von i_cmd_mA ist der Haltestrom am jeweiligen Winkel.
 */
#define HOLD_CURRENT_TABLE_ANGLES_MDEG  { 41000, 42000, 43000, 44000, 45000, 46000, 50000, 54000, 60000 }
#define HOLD_CURRENT_TABLE_MA           {    68,    70,    62,    50,    36,    25,    26,    30,    30 }

/*
 * Zustandsbeobachter des Motion-Controllers (motion_controller.c), aus
 * tools/observer_design.py (SYSID 07.12., b=12275, a1=19.67, T=22.5 ms).
 * Modell x = [Winkel mdeg, Geschwindigkeit mdps, Laststrom mA], ZOH bei 10 ms,
 * Koeffizienten Q24 (1.0 = 16777216). Bei neuer SYSID neu erzeugen.
 * Beobachterpole: 8 Hz (Winkel/Geschwindigkeit, zeta 0.7), 1 Hz (Laststrom).
 * Ms 1.48, PM 71 deg bei 2.3 Hz; stabil fuer b x0.7..x1.4, T -5..+8 ms und
 * mit 600 g auf der Wippe (Ms <= 2.2).
 */
#define MOTION_OBS_DELAY_SAMPLES    2           /* Totzeit der Strecke in Takten */
#define MOTION_OBS_PREDICT_SAMPLES  2           /* Smith-Praediktion */
#define MOTION_OBS_A12_Q24           152304LL   /* 0.00907803 s */
#define MOTION_OBS_A13_Q24          9654217LL   /* 0.575436 mdeg/mA */
#define MOTION_OBS_A22_Q24         13781794LL   /* 0.821459 */
#define MOTION_OBS_A23_Q24       1869599453LL   /* 111.437 mdps/mA */
#define MOTION_OBS_B1_Q24           9654217LL   /* 0.575436 mdeg/mA */
#define MOTION_OBS_B2_Q24        1869599453LL   /* 111.437 mdps/mA */
#define MOTION_OBS_L1_Q24           7288090LL   /* 0.434404 */
#define MOTION_OBS_L2_Q24         231520321LL   /* 13.7997 1/s */
#define MOTION_OBS_L3_Q24            162879LL   /* 0.00970834 mA/mdeg */
/* Stromvorsteuerung je mdps Rampengeschwindigkeit: d/Kt = a1/b (Q24). */
#define MOTION_SPEED_FF_Q24           26880LL

/* Grenzen des Motion-Controllers.
 * Strom: 600 g auf L1 brauchen statisch ~750 mA (Kt 15.7 N/A, L1/L2 = 2).
 * Unter SUPERVISOR_MAX_ABS_CURRENT_MA (1000) mit Reserve fuer das
 * Ueberschwingen des Stromreglers. Netzteil-Strombegrenzung > 1 A noetig. */
#define MOTION_CURRENT_LIMIT_MA          900
#define MOTION_SPEED_SETPOINT_LIMIT_MDPS 60000

#endif /* CONTROLLER_GAINS_CONFIG_H_ */
