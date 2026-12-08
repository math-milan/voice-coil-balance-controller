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
 * Positionsregelung Position -> Strom mit Zustandsbeobachter (motion_controller.c,
 * tools/observer_design.py, docs/arbeitspaket-bandbreite-5x-code.md C4):
 *   i = i_halte(theta^) - d^ + Kp_i * (r - theta^p) - Kd * (omega^p - v_ff) + Kff * v_ff
 * Kp_i [mA/mdeg] und Kd [mA/mdps] in Q16; zur Laufzeit ueber EEPROM/CAN
 * einstellbar (runtime_config: stiffness_gains.kp = Kp_i, damping_gains.kp = Kd,
 * Formatversion 2). Die ki-Werte werden nicht verwendet: d^ wirkt als I-Anteil.
 * Auslegung (Polvorgabe 10 Hz, zeta 1.2): Durchtritt 13.3 Hz, PM 55 deg, Ms 1.58,
 * Stromrauschen 9.4 mA rms bei 7 mdeg (1-ms-Mittel); robust fuer b +-30 %,
 * Totzeit +-30 % und 600 g (Ms <= 2.2). VORLAEUFIG bis zur SYSID bei 1 kHz
 * (Aufgabe 2): Resonanzen 8.5/9.5 Hz sind nicht modelliert.
 */
#define MOTION_KP_I_Q16      21077    /* Kp_i = 0.3216 mA/mdeg (vorher Kv*Kp = 0.053) */
#define MOTION_KI_UNUSED_Q16 0
#define MOTION_KD_Q16        700      /* Kd = 0.01068 mA/mdps (vorher Kv = 0.0129) */

/* Obergrenzen fuer Laufzeit-Gains (runtime_config): 5x Auslegungswert, damit
 * ein Tippfehler ueber CAN nicht sofort einen Grenzzyklus ausloest. */
#define MOTION_KP_I_MAX_Q16  (5 * MOTION_KP_I_Q16)
#define MOTION_KD_MAX_Q16    (5 * MOTION_KD_Q16)

/*
 * Haltestrom-Kennlinie (mA ueber Winkel, linear interpoliert, aussen konstant).
 * VORLAEUFIG: 41..42 deg und 53.7 deg aus der Telemetrie vom 06.12.
 * (Beschleunigung ~0), 46 deg aus SYSID (17..32 mA), dazwischen interpoliert.
 * Genauer messen: SYSID an mehreren Winkeln (SYSID_AUTO_SETPOINT_LIST), der
 * Mittelwert von i_cmd_mA ist der Haltestrom am jeweiligen Winkel.
 *
 * Winkel RELATIV zum Nullpunkt (runtime_config_t.zero_angle_mdeg, siehe
 * application/zero_point_setup.h): Stuetzstelle 0 = Nullpunkt. Verschiebt
 * sich das Winkelsignal, wandert die Kennlinie mit dem neu eingestellten
 * Nullpunkt mit. Gemessen bei Nullpunkt 46000 (absolut 41..60 deg); neue
 * Messungen vor dem Eintragen um den damaligen Nullpunkt verschieben.
 */
#define HOLD_CURRENT_TABLE_ANGLES_REL_MDEG { -5000, -4000, -3000, -2000, -1000,     0,  4000,  8000, 14000 }
#define HOLD_CURRENT_TABLE_MA              {    68,    70,    62,    50,    36,    25,    26,    30,    30 }

/*
 * Zustandsbeobachter des Motion-Controllers (motion_controller.c), aus
 * tools/observer_design.py --fs 1000 --b 12275 --a1 19.67 --a0 -7.1 --t-ms 2.7
 * (SYSID 07.12. fuer b/a1, Totzeit aus Aufgabe 1: 1.4 ms Mechanik/Sensor +
 * 0.2 ms Stromregler + 1 ms Blockmittel/Halteglied).
 * Modell x = [Winkel mdeg, Geschwindigkeit mdps, Laststrom mA], ZOH bei
 * MOTION_OBS_FS_HZ, Koeffizienten im Q-Format MOTION_OBS_Q (24: 1.0 = 16777216).
 * Beobachterpole 45 Hz (Winkel/Geschwindigkeit, zeta 0.7), 2 Hz (Laststrom);
 * Quantisierungsfehler der Pole 0.001 %, groesstes Produkt 2^60.9 (< 2^63).
 * Bei neuer SYSID oder anderem MOTION_FS_HZ neu erzeugen.
 */
#define MOTION_OBS_FS_HZ            1000U
#define MOTION_OBS_Q                24
#define MOTION_OBS_DELAY_SAMPLES    3           /* Totzeit der Strecke in Takten */
#define MOTION_OBS_PREDICT_SAMPLES  2           /* Smith-Praediktion */
#define MOTION_OBS_A12                 16613LL   /* 0.000990212 s */
#define MOTION_OBS_A13                102298LL   /* 0.00609744 mdeg/mA */
#define MOTION_OBS_A22              16450433LL   /* 0.980522 */
#define MOTION_OBS_A23             203928118LL   /* 12.1551 mdps/mA */
#define MOTION_OBS_B1                 102298LL   /* 0.00609744 mdeg/mA */
#define MOTION_OBS_B2              203928118LL   /* 12.1551 mdps/mA */
#define MOTION_OBS_L1                5403731LL   /* 0.322087 */
#define MOTION_OBS_L2             1067020364LL   /* 63.5994 1/s */
#define MOTION_OBS_L3                1130368LL   /* 0.0673752 mA/mdeg */
/* Stromvorsteuerung je mdps Rampengeschwindigkeit: d/Kt = a1/b (Q MOTION_OBS_Q). */
#define MOTION_SPEED_FF_Q              26885LL

/* Ein 100-Hz-Beobachter in einem 1-kHz-Build waere instabil. */
#include "controllers/motion_timing_config.h"
#if MOTION_OBS_FS_HZ != MOTION_FS_HZ
#error "MOTION_OBS_* were designed for another motion rate: rerun tools/observer_design.py --fs"
#endif
#if (MOTION_OBS_Q != 24) && (MOTION_OBS_Q != 30)
#error "MOTION_OBS_Q must be 24 or 30"
#endif

/* Grenzen des Motion-Controllers (Stellbereich, nicht Supervisor).
 * Strom: 600 g auf L1 brauchen statisch ~750 mA (Kt 15.7 N/A, L1/L2 = 2).
 * Unter SUPERVISOR_MAX_ABS_CURRENT_MA (1000) mit Reserve fuer das
 * Ueberschwingen des Stromreglers. Netzteil-Strombegrenzung > 1 A noetig.
 * Option einseitiger Strom (Aufgabe 1b, Lose am Nulldurchgang): z. B.
 * MOTION_CURRENT_MIN_MA = 5, dann wechselt die Spulenkraft nie das Vorzeichen
 * (Lasten nach oben werden dann nur noch durch die Schwerkraft abgefangen). */
#ifndef MOTION_CURRENT_MIN_MA
#define MOTION_CURRENT_MIN_MA            (-900)
#endif
#ifndef MOTION_CURRENT_MAX_MA
#define MOTION_CURRENT_MAX_MA            900
#endif
#if MOTION_CURRENT_MIN_MA >= MOTION_CURRENT_MAX_MA
#error "MOTION_CURRENT_MIN_MA must be lower than MOTION_CURRENT_MAX_MA"
#endif

#endif /* CONTROLLER_GAINS_CONFIG_H_ */
