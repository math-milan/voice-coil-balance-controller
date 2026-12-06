/*
 * can_controller.h
 *
 *  Created on: Nov 14, 2026
 *      Author: gustj
 */

/**
 * @file    can_controller.h
 * @brief   Anwendungsschicht ueber dem bxCAN zum Senden von Telemetrie.
 * @details Nutzt die gemeinsame Transport-API (500 kbit/s CAN ueber den
 *          Hardware-Adapter); der Controller kennt kein bxCAN-API.
 *          und verpackt die Projektdaten in das im Projekt vereinbarte Protokoll.
 *
 *          Senderichtung (MCU -> PC), zyklisch entsprechend Rate/Enable-Maske:
 *            0x180  angle_mdeg (i32), velocity_mdps (i32)
 *            0x181  current_mA (i32), vbus_mV (i16), temp_mosfet_mC (i16)
 *            0x182  Stromschleife intern:   setpoint (i32), output (i16), error (i16)
 *            0x183  Status: reserved (u8=0), fault (u8), TEC (u8), REC (u8), bus_error (u8)
 *            0x184  Positionsschleife intern:  setpoint (i32), output (i16), error (i16)
 *            0x185  Geschwindigkeitsschleife intern: setpoint (i32), output (i16), error (i16)
 *
 *          Die drei Schleifen (Position/Geschwindigkeit/Strom) sind als
 *          can_loop_id_t vorgesehen; Sollwerte und die zurueckgemeldeten
 *          Innengroessen (output/error) werden je Schleife gehalten.
 *          Derzeit existiert nur ein current_controller_t; er ist an die
 *          Stromschleife gebunden und wird im Update automatisch eingespiegelt.
 *          Die Positions-/Geschwindigkeitsschleife melden ihre Innengroessen
 *          ueber CAN_CONTROLLER_SET_LOOP_STATE() (spaeter analog gebunden).
 *
 *          Alle Mehrbyte-Felder sind Little-Endian.
 */

#ifndef CORE_INCLUDES_CAN_CONTROLLER_H_
#define CORE_INCLUDES_CAN_CONTROLLER_H_

#include <stdint.h>

#include "transport/transport_protocol.h"
#include "controllers/current_controller.h"
#include "controllers/sensor_controller.h"

/* ------------------------------------------------------------------ */
/* 11-Bit-IDs                                                          */
/* ------------------------------------------------------------------ */
#define CAN_ID_TELEM_ANGLE      0x180u
#define CAN_ID_TELEM_MEASURED   0x181u
#define CAN_ID_TELEM_LOOP       0x182u   /* Stromschleife intern */
    #define CAN_ID_TELEM_STATUS     0x183u
    #define CAN_ID_TELEM_LOOP_POS   0x184u   /* Positionsschleife intern */
#define CAN_ID_TELEM_LOOP_SPEED 0x185u   /* Geschwindigkeitsschleife intern */

/* ------------------------------------------------------------------ */
/* Telemetrie-Enable-Maske (ein Bit je Senderahmen)                    */
/* ------------------------------------------------------------------ */
#define CAN_TELEM_ANGLE          (1u << 0)   /* 0x180 */
#define CAN_TELEM_MEASURED       (1u << 1)   /* 0x181 */
#define CAN_TELEM_LOOP_CURRENT   (1u << 2)   /* 0x182 Stromschleife */
#define CAN_TELEM_STATUS         (1u << 3)   /* 0x183 */
#define CAN_TELEM_LOOP_POSITION  (1u << 4)   /* 0x184 Positionsschleife */
#define CAN_TELEM_LOOP_SPEED     (1u << 5)   /* 0x185 Geschwindigkeitsschleife */
#define CAN_TELEM_ALL            (0x3Fu)

/* Default-Senderate. */
#define CAN_TELEM_RATE_MS_DEFAULT   10u

/* Schleifen-IDs: Position, Geschwindigkeit, Strom. */
typedef enum
{
    CAN_LOOP_POSITION = 0,
    CAN_LOOP_SPEED,
    CAN_LOOP_CURRENT,
    CAN_LOOP_COUNT
} can_loop_id_t;

/* Ein Schleifen-Satz: Sollwert und die zuletzt telemetrierten Innengroessen. */
typedef struct
{
    int32_t setpoint;
    int32_t output;   /* letzte Stellgroesse (fuer 0x182/0x184/0x185) */
    int32_t error;    /* letzter Regelfehler  (fuer 0x182/0x184/0x185) */
} can_loop_t;

/* CAN-internes Format der zuletzt vom Sensor-Controller gelesenen Werte. */
typedef struct
{
    int32_t angle_mdeg;
    int32_t velocity_mdps;
    int32_t current_mA;
    int32_t vbus_mV;
    int32_t temp_mosfet_mC;
} can_telemetry_input_t;

typedef struct
{
    /* Aktuellste Sensorwerte (aus dem letzten CAN_CONTROLLER_UPDATE()). */
    can_telemetry_input_t telem;

    /* Lokale Telemetrie-Konfiguration; rate_ms == 0 schaltet periodisches
     * Senden ab. Einzelne Frames koennen weiterhin direkt angefordert werden. */
    uint32_t telem_rate_ms;
    uint32_t telem_mask;
    can_loop_t loops[CAN_LOOP_COUNT];

    /* Diagnose. */
    uint32_t tx_count;

    /* Laufzeit. */
    uint32_t last_tx_tick;

    /* Gebundener Stromregler; darf NULL sein (dann nur Datenhaltung). */
    current_controller_t *current;
} can_controller_t;

/* ------------------------------------------------------------------ */
/* API                                                                 */
/* ------------------------------------------------------------------ */
/* Initialisiert CAN1 (500 kbit/s) und startet ihn ohne Empfangs-Callback.
 * Bindet optional den Stromregler fuer dessen Telemetrie-Innengroessen.
 * Rueckgabe: true bei Erfolg, false bei Initialisierungsfehler. */
bool CAN_CONTROLLER_INIT(can_controller_t *inst, current_controller_t *current);

/* Zyklisch aus dem Main-Loop aufrufen. Liest die Sensorwerte aus dem
 * Sensor-Controller (darf NULL sein, dann bleiben die letzten Werte gueltig)
 * und sendet die faellige Telemetrie entsprechend telem_rate_ms/telem_mask. */
void CAN_CONTROLLER_UPDATE(can_controller_t *inst, sensor_controller_t *sensor);

/* RUNTIME-CONFIGURATION: Setzt Telemetrie-Rate und Enable-Maske. */
void CAN_CONTROLLER_SET_TELEMETRY(can_controller_t *inst, uint32_t rate_ms, uint32_t mask);

/* Sendet die maskierten Telemetrie-Rahmen sofort. */
void CAN_CONTROLLER_SEND_TELEMETRY(can_controller_t *inst, uint32_t mask);

/* Meldet Regler-Innengroessen (Ausgang/Fehler) einer Schleife fuer die
 * Telemetrie (0x182 Strom, 0x184 Position, 0x185 Geschwindigkeit). Die
 * Sollwerte stammen aus der jeweiligen Regelschleife. Fuer die Stromschleife
 * spiegelt CAN_CONTROLLER_UPDATE() den Sollwert des gebundenen
 * current_controller automatisch ein; diese Funktion dient den Positions-/
 * Geschwindigkeitsschleifen. */
/* RUNTIME-CONFIGURATION: Aktualisiert die fuer Telemetrie angezeigten
 * Regler-Ausgangs- und Fehlerwerte. */
void CAN_CONTROLLER_SET_LOOP_STATE(can_controller_t *inst, can_loop_id_t loop,
                                   int32_t output, int32_t error);

/* Liest die naechste validierte Transport-Nachricht aus CAN. */
bool CAN_CONTROLLER_READ_MESSAGE(can_controller_t *inst,
                                 transport_message_t *message);

#endif /* CORE_INCLUDES_CAN_CONTROLLER_H_ */
