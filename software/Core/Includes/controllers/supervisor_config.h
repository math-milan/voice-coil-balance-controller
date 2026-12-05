#ifndef SUPERVISOR_CONFIG_H_
#define SUPERVISOR_CONFIG_H_

/*
 * Set thresholds in the units used by sensor_data_t.
 * A threshold of 0 disables that threshold check. Configure and validate
 * these values for the actual motor and power stage before operation.
 */
#define SUPERVISOR_MAX_ABS_CURRENT_MA       15000
#define SUPERVISOR_MAX_MOSFET_TEMP_MC       0
#define SUPERVISOR_MAX_PT1000_TEMP_CDEG     0
#define SUPERVISOR_MIN_VBUS_MV              17000
#define SUPERVISOR_MAX_VBUS_MV              26000
#define SUPERVISOR_OVERCURRENT_CONFIRM_SAMPLES 3

/* Invalid required sensors cause a latched trip while supervision is active. */
#define SUPERVISOR_REQUIRE_CURRENT_VALID            1
#define SUPERVISOR_REQUIRE_VBUS_VALID               0
#define SUPERVISOR_REQUIRE_MOSFET_TEMPERATURE_VALID 0
#define SUPERVISOR_REQUIRE_PT1000_VALID             0

#if (SUPERVISOR_MIN_VBUS_MV > 0) && \
    (SUPERVISOR_MAX_VBUS_MV > 0) && \
    (SUPERVISOR_MIN_VBUS_MV >= SUPERVISOR_MAX_VBUS_MV)
#error "SUPERVISOR_MIN_VBUS_MV must be lower than SUPERVISOR_MAX_VBUS_MV"
#endif

#endif /* SUPERVISOR_CONFIG_H_ */
