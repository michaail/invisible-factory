/* AUTO-GENERATED FROM spec/icd.yaml — DO NOT EDIT MANUALLY.
 * Product: halo_lamp_v01 v0.1.0
 * Canonical SI Units: mm, kg, deg, Nm, N, V, A, Hz
 * Source ICD SHA-256: d2c383fbfb08b5c52fe27c4561e3d551b6c9372905fd3ae2cdd944e9d49fa022
 */
#pragma once

#include <stdint.h>

#define ICD_DEGREES_OF_FREEDOM (0U)
#define ICD_CONTROL_LOOP_HZ (60.0f)
#define ICD_TELEMETRY_PUBLISH_HZ (10.0f)
#define ICD_CAN_HEARTBEAT_TIMEOUT_MS (1000.0f)

/* --- Joint Motion & Effort Limits --- */

/* --- Power Rail Thresholds (V, A) --- */
#define RAIL_VLED_5V_NOMINAL_V (5.000f)
#define RAIL_VLED_5V_MIN_V (4.650f)
#define RAIL_VLED_5V_MAX_V (5.350f)
#define RAIL_VLED_5V_MAX_CURRENT_A (2.500f)
#define RAIL_VLOGIC_3V3_NOMINAL_V (3.300f)
#define RAIL_VLOGIC_3V3_MIN_V (3.150f)
#define RAIL_VLOGIC_3V3_MAX_V (3.450f)
#define RAIL_VLOGIC_3V3_MAX_CURRENT_A (0.800f)

/* --- Actuator Driver Limits (A, Hz) --- */

/* --- Canonical Fault Codes (synced with spec/contracts/telemetry.proto) --- */
typedef enum {
    ICD_FAULT_NONE = 0,
    ICD_FAULT_LED_OVERCURRENT = 1,
    ICD_FAULT_BUS_BROWNOUT = 3,
    ICD_FAULT_THERMAL_LIMIT = 5,
    ICD_FAULT_HARDWARE_ESTOP = 7,
} icd_fault_code_t;
