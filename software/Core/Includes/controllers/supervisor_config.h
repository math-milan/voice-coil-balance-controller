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

#define SUPERVISOR_MIN_ANGLE_MDEG           25000
#define SUPERVISOR_MAX_ANGLE_MDEG           60000
/*
 * Fehler 1: Ausserhalb [MIN, MAX] und Bewegung NACH AUSSEN schneller als
 * dieser Wert -> sofortige Abschaltung. Rueckbewegung zum Bereich hin wird
 * nicht bewertet, egal wie schnell.
 */
#define SUPERVISOR_MAX_ABS_VELOCITY_MDPS     50000

/*
 * Fehler 2: Wippe steht im Grenzbereich (naeher als LIMIT_ZONE an MIN/MAX oder
 * ausserhalb), es fliesst mehr als LIMIT_CURRENT und sie bewegt sich nicht mit
 * mindestens RETURN_VELOCITY nach innen -> nach LIMIT_STALL_TIME_MS Abschaltung.
 * Eine aktive Rueckregelung (Bewegung nach innen) setzt den Timer zurueck.
 */
#define SUPERVISOR_LIMIT_ZONE_MDEG           3000
#define SUPERVISOR_LIMIT_CURRENT_MA          300
#define SUPERVISOR_LIMIT_RETURN_VELOCITY_MDPS 2000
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

#if SUPERVISOR_MIN_ANGLE_MDEG >= SUPERVISOR_MAX_ANGLE_MDEG
#error "SUPERVISOR_MIN_ANGLE_MDEG must be lower than SUPERVISOR_MAX_ANGLE_MDEG"
#endif

#if (SUPERVISOR_ANGLE_SOURCE < 0) || (SUPERVISOR_ANGLE_SOURCE > 2)
#error "SUPERVISOR_ANGLE_SOURCE must be 0 (angle), 1 (encoder), or 2 (both)"
#endif

#endif /* SUPERVISOR_CONFIG_H_ */
