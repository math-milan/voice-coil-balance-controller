#ifndef RUNTIME_CONFIG_H_
#define RUNTIME_CONFIG_H_

/*
 * runtime_config.h
 *
 * Typisierter Datensatz der Laufzeitparameter, die nach einem Neustart
 * erhalten bleiben sollen 
 *
 * Das Modul ist hardwareunabhaengig (kein HAL) und enthaelt:
 *   - dokumentierte Defaults (aus calibration_config.h, controller_gains_config.h,
 *     supervisor_config.h),
 *   - Einzel- und Gruppenvalidierung,
 *   - explizite Little-Endian-Serialisierung (kein struct-Abbild).
 *
 * Nicht enthalten: GPIO, Takt, IRQ-Prioritaeten, PWM-Frequenz, ADC-Trigger,
 * Totzeit und fluechtige Sollwerte.
 */

#include <stdbool.h>
#include <stdint.h>

#include "common/calibration.h"

/* ---- Kalibrierung ----
 * slope in Q12 (CAL_FRAC), offset in der physikalischen Einheit des Sensors
 * (mdeg, mV, cdeg, mA). Index: calibration_type_t. */
typedef struct
{
    int32_t slope_q12;
    int32_t offset;
} runtime_calibration_t;

/* ---- PI-Verstaerkungen in Q16 (siehe pi_controller.h) ----
 * kp_q16 = round(Kp * 65536), ki_q16 = round(Ki * Ts * 65536). */
typedef struct
{
    int32_t kp_q16;
    int32_t ki_q16;
} runtime_pi_gains_t;

/* Bits fuer safety_limits_t.require_valid_flags. */
#define SAFETY_REQUIRE_CURRENT_VALID           (1u << 0)
#define SAFETY_REQUIRE_VBUS_VALID              (1u << 1)
#define SAFETY_REQUIRE_MOSFET_TEMPERATURE_VALID (1u << 2)
#define SAFETY_REQUIRE_PT1000_VALID            (1u << 3)
#define SAFETY_REQUIRE_ANGLE_VALID             (1u << 4)
#define SAFETY_REQUIRE_ALL_MASK                (0x1Fu)

/* Winkelquelle des Supervisors. */
#define SAFETY_ANGLE_SOURCE_ANGLE_SENSOR  0u
#define SAFETY_ANGLE_SOURCE_ENCODER       1u
#define SAFETY_ANGLE_SOURCE_BOTH          2u

/* ---- Supervisor-Grenzen (Einheiten wie sensor_data_t) ----
 * Ein Schwellwert 0 deaktiviert die jeweilige Pruefung (wie bisher). */
typedef struct
{
    int32_t  max_abs_current_mA;
    int32_t  max_mosfet_temp_mC;
    int32_t  max_pt1000_temp_cdeg;
    int32_t  min_vbus_mV;
    int32_t  max_vbus_mV;
    /* Relativ zum Nullpunkt (runtime_config_t.zero_angle_mdeg), ab Format 3.
     * min_angle_mdeg < 0 < max_angle_mdeg. */
    int32_t  min_angle_mdeg;
    int32_t  max_angle_mdeg;
    int32_t  max_abs_velocity_mdps;
    int32_t  limit_current_mA;
    int32_t  limit_min_progress_mdeg;
    uint32_t limit_stall_time_ms;
    uint16_t overcurrent_confirm_samples;
    uint16_t motion_confirm_samples;
    uint8_t  angle_source;            /* SAFETY_ANGLE_SOURCE_* */
    uint8_t  require_valid_flags;     /* SAFETY_REQUIRE_* */
} safety_limits_t;

typedef struct
{
    runtime_calibration_t calibration[CAL_TYPE_COUNT];
    runtime_pi_gains_t    current_gains;
    runtime_pi_gains_t    stiffness_gains;  /* kp = Kp_i [mA/mdeg] Q16, ki unbenutzt (ab Format 2) */
    runtime_pi_gains_t    damping_gains;    /* kp = Kd [mA/mdps] Q16, ki unbenutzt (ab Format 2) */
    safety_limits_t       limits;
    /* Nullpunkt der Wippe (Sollwinkel) im kalibrierten Winkel [mdeg], vom
     * Anwender eingestellt (application/zero_point_setup.h), ab Format 3.
     * Bezug der Winkelgrenzen in limits und Positionssollwert der Regelung. */
    int32_t               zero_angle_mdeg;
} runtime_config_t;

/* ---- Wertebereiche ---- */
/* |slope| so, dass 4095 * slope nicht in int32 ueberlaeuft. */
#define RUNTIME_CONFIG_CAL_SLOPE_ABS_MAX     (524287L)
#define RUNTIME_CONFIG_CAL_OFFSET_ABS_MAX    (1000000L)
#define RUNTIME_CONFIG_GAIN_MAX_Q16          ((int32_t)1 << 24)
#define RUNTIME_CONFIG_MAX_CURRENT_MA        (30000L)
#define RUNTIME_CONFIG_MAX_VBUS_MV           (60000L)
#define RUNTIME_CONFIG_MAX_TEMP_MC           (200000L)
#define RUNTIME_CONFIG_MAX_TEMP_CDEG         (20000L)
#define RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG    (360000L)
#define RUNTIME_CONFIG_MAX_VELOCITY_MDPS     (10000000L)
#define RUNTIME_CONFIG_MAX_STALL_TIME_MS     (60000UL)
#define RUNTIME_CONFIG_MAX_CONFIRM_SAMPLES   (1000U)

/* ---- Serialisierung ----
 * Payload: 5 * 8 (Kal.) + 3 * 8 (Gains) + 10 * 4 + 3 * 2 + 2 (Grenzen)
 * + 4 (Nullpunkt). limit_stall_time_ms wird ab Format 3 als u16 abgelegt
 * (max. RUNTIME_CONFIG_MAX_STALL_TIME_MS), damit der Nullpunkt noch in einen
 * 128-Byte-Slot des AT24C02 passt (config_store.h). */
#define RUNTIME_CONFIG_SERIALIZED_SIZE  (40U + 24U + 40U + 6U + 2U + 4U)

_Static_assert(RUNTIME_CONFIG_MAX_STALL_TIME_MS <= 0xFFFFUL,
               "limit_stall_time_ms wird als u16 serialisiert");

void RUNTIME_CONFIG_GET_DEFAULTS(runtime_config_t *cfg);
void RUNTIME_CONFIG_GET_DEFAULT_LIMITS(safety_limits_t *limits);

/* Nullpunkt: |zero| <= RUNTIME_CONFIG_MAX_ANGLE_ABS_MDEG, und das absolute
 * Band [zero + min, zero + max] bleibt ebenfalls in diesem Bereich. */
bool RUNTIME_CONFIG_VALIDATE_ZERO_ANGLE(int32_t zero_angle_mdeg,
                                        const safety_limits_t *limits);

bool RUNTIME_CONFIG_VALIDATE_CALIBRATION(calibration_type_t id,
                                         const runtime_calibration_t *cal);
bool RUNTIME_CONFIG_VALIDATE_GAINS(const runtime_pi_gains_t *gains);

/* Gains des Motion-Controllers (Kp_i, Kd): 0 < kp <= kp_max_q16 (5x Auslegung,
 * MOTION_KP_I_MAX_Q16 / MOTION_KD_MAX_Q16), ki wird nicht verwendet und muss 0 sein.
 * Ein Tippfehler ueber CAN loest so keinen Grenzzyklus aus. */
bool RUNTIME_CONFIG_VALIDATE_MOTION_GAINS(const runtime_pi_gains_t *gains, int32_t kp_max_q16);
bool RUNTIME_CONFIG_VALIDATE_LIMITS(const safety_limits_t *limits);

/* Einzel- und Gruppenregeln fuer den gesamten Datensatz. */
bool RUNTIME_CONFIG_VALIDATE(const runtime_config_t *cfg);

/* Schreibt genau RUNTIME_CONFIG_SERIALIZED_SIZE Byte. */
void RUNTIME_CONFIG_SERIALIZE(const runtime_config_t *cfg, uint8_t *out);

/* Liest genau RUNTIME_CONFIG_SERIALIZED_SIZE Byte; validiert nicht. */
void RUNTIME_CONFIG_DESERIALIZE(const uint8_t *in, runtime_config_t *cfg);

#endif /* RUNTIME_CONFIG_H_ */
