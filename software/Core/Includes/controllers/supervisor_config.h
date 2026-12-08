#ifndef SUPERVISOR_CONFIG_H_
#define SUPERVISOR_CONFIG_H_

/*
 * Set thresholds in the units used by sensor_data_t.
 * A threshold of 0 disables that threshold check. Configure and validate
 * these values for the actual motor and power stage before operation.
 */
#define SUPERVISOR_MAX_ABS_CURRENT_MA       1000
#define SUPERVISOR_MAX_MOSFET_TEMP_MC       0
#define SUPERVISOR_MAX_PT1000_TEMP_CDEG     0
#define SUPERVISOR_MIN_VBUS_MV              15000
#define SUPERVISOR_MAX_VBUS_MV              26000
#define SUPERVISOR_OVERCURRENT_CONFIRM_SAMPLES 3
#define SUPERVISOR_MOTION_CONFIRM_SAMPLES    2

/*
 * Erlaubter Winkelbereich RELATIV zum Nullpunkt (Sollwinkel der Wippe,
 * runtime_config_t.zero_angle_mdeg, im EEPROM, Default CAL_ZERO_ANGLE_MDEG).
 * Absolut gilt [zero + MIN_REL, zero + MAX_REL]; verschiebt sich das
 * Winkelsignal, wird nur der Nullpunkt neu eingestellt und das Band wandert
 * mit (application/zero_point_setup.h). MIN_REL < 0 < MAX_REL.
 */
#define SUPERVISOR_MIN_ANGLE_REL_MDEG       (-4000)
#define SUPERVISOR_MAX_ANGLE_REL_MDEG       14000
/*
 * Fehler 1: Ausserhalb [MIN, MAX] (relativ zum Nullpunkt) und Bewegung NACH AUSSEN schneller als
 * dieser Wert -> sofortige Abschaltung. Rueckbewegung zum Bereich hin wird
 * nicht bewertet, egal wie schnell. Nur bei aktivem Antrieb (drive_active):
 * das Zurueckfallen auf den Anschlag nach dem Abschalten ist kein Fehler.
 */
#define SUPERVISOR_MAX_ABS_VELOCITY_MDPS     5000

/*
 * Fehler 2 (Haengen am Anschlag): Wippe ist ununterbrochen ausserhalb
 * [MIN, MAX], der Antrieb arbeitet (mittlerer |Strom| im Fenster mindestens
 * LIMIT_CURRENT) und die Wippe kommt innerhalb eines Fensters von
 * LIMIT_STALL_TIME_MS nicht mindestens LIMIT_MIN_PROGRESS nach innen voran
 * -> Abschaltung. Ausgewertet wird der Netto-Winkelfortschritt ueber das
 * Fenster statt der Momentangeschwindigkeit, damit ein Schwingen am
 * Anschlag (wechselndes Vorzeichen von Strom und Geschwindigkeit) die
 * Erkennung nicht ruecksetzt.
 */
#define SUPERVISOR_LIMIT_CURRENT_MA          60
#define SUPERVISOR_LIMIT_MIN_PROGRESS_MDEG   500
#define SUPERVISOR_LIMIT_STALL_TIME_MS       500

/* 0: Winkelgeber, 1: Motor-Encoder, 2: beide Quellen */
#define SUPERVISOR_ANGLE_SOURCE              0

/* Invalid required sensors cause a latched trip while supervision is active. */
#define SUPERVISOR_REQUIRE_CURRENT_VALID            1
#define SUPERVISOR_REQUIRE_VBUS_VALID               1
#define SUPERVISOR_REQUIRE_MOSFET_TEMPERATURE_VALID 1
#define SUPERVISOR_REQUIRE_PT1000_VALID             0
#define SUPERVISOR_REQUIRE_ANGLE_VALID              1

#if (SUPERVISOR_MIN_VBUS_MV > 0) && \
    (SUPERVISOR_MAX_VBUS_MV > 0) && \
    (SUPERVISOR_MIN_VBUS_MV >= SUPERVISOR_MAX_VBUS_MV)
#error "SUPERVISOR_MIN_VBUS_MV must be lower than SUPERVISOR_MAX_VBUS_MV"
#endif

#if (SUPERVISOR_MIN_ANGLE_REL_MDEG >= 0) || (SUPERVISOR_MAX_ANGLE_REL_MDEG <= 0)
#error "SUPERVISOR_MIN_ANGLE_REL_MDEG must be < 0 < SUPERVISOR_MAX_ANGLE_REL_MDEG (zero point inside the band)"
#endif

#if (SUPERVISOR_ANGLE_SOURCE < 0) || (SUPERVISOR_ANGLE_SOURCE > 2)
#error "SUPERVISOR_ANGLE_SOURCE must be 0 (angle), 1 (encoder), or 2 (both)"
#endif

#endif /* SUPERVISOR_CONFIG_H_ */
