# Betaflight Failsafe System

## Overview

Betaflight's failsafe system provides multiple layers of protection for when the RC link is lost or compromised. The system operates in two stages with configurable responses.

## Failsafe Configuration

Located in `src/main/flight/failsafe.c` and `src/main/flight/failsafe.h`:

```c
typedef struct failsafeConfig_s {
    uint16_t failsafe_throttle;             // Throttle for landing (1000-2000)
    uint16_t failsafe_throttle_low_delay;   // Time throttle low before "JustDisarm"
    uint8_t failsafe_delay;                 // Stage 1 delay (0.1s units)
    uint8_t failsafe_landing_time;          // Landing time limit (seconds)
    uint8_t failsafe_switch_mode;           // Failsafe switch behavior
    uint8_t failsafe_procedure;             // Selected procedure (Drop/Land/Rescue)
    uint16_t failsafe_recovery_delay;       // Recovery delay (0.1s units)
    uint8_t failsafe_stick_threshold;       // Stick threshold to exit GPS Rescue
} failsafeConfig_t;
```

### Default Values

```c
#define DEFAULT_FAILSAFE_RECOVERY_DELAY 5   // 500ms recovery delay

.failsafe_throttle = 1000,                  // Throttle off
.failsafe_throttle_low_delay = 100,         // 10 seconds
.failsafe_delay = 15,                       // 1.5 second stage 1
.failsafe_landing_time = 60,                // 60 second landing limit
.failsafe_switch_mode = FAILSAFE_SWITCH_MODE_STAGE1,
.failsafe_procedure = FAILSAFE_PROCEDURE_DROP_IT,
.failsafe_recovery_delay = 500ms,
.failsafe_stick_threshold = 30              // 30% stick deflection
```

## Failsafe Phases

```c
typedef enum {
    FAILSAFE_IDLE = 0,              // Normal operation
    FAILSAFE_RX_LOSS_DETECTED,      // Signal loss detected
    FAILSAFE_LANDING,               // Executing landing procedure
    FAILSAFE_LANDED,                // Landing complete
    FAILSAFE_RX_LOSS_MONITORING,    // Monitoring for recovery
    FAILSAFE_RX_LOSS_RECOVERED,     // Signal recovered
    FAILSAFE_GPS_RESCUE             // Executing GPS rescue
} failsafePhase_e;
```

## Failsafe RX Link States

```c
typedef enum {
    FAILSAFE_RXLINK_DOWN = 0,       // No valid RC data
    FAILSAFE_RXLINK_UP              // Valid RC data received
} failsafeRxLinkState_e;
```

## Failsafe Procedures

### 1. FAILSAFE_PROCEDURE_DROP_IT (Default)
Immediately disarms the aircraft when stage 2 is triggered.
```c
pidResetIterm();
ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
failsafeState.phase = FAILSAFE_LANDED;
// Immediate disarm
```

### 2. FAILSAFE_PROCEDURE_AUTO_LANDING
Executes a controlled landing:
1. Sets throttle to `failsafe_throttle` value
2. Limits landing time to `failsafe_landing_time` seconds
3. Disarms when landing complete or timeout

```c
ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
failsafeState.phase = FAILSAFE_LANDING;
failsafeState.landingShouldBeFinishedAt = millis() + failsafeConfig()->failsafe_landing_time * MILLIS_PER_SECOND;
```

### 3. FAILSAFE_PROCEDURE_GPS_RESCUE (if GPS enabled)
Activates GPS Rescue mode to return aircraft to home position:
1. Climbs to configured altitude
2. Returns to home position
3. Descends and lands

## Failsafe Switch Modes

```c
typedef enum {
    FAILSAFE_SWITCH_MODE_STAGE1 = 0,    // Normal failsafe behavior
    FAILSAFE_SWITCH_MODE_KILL,          // Immediate disarm
    FAILSAFE_SWITCH_MODE_STAGE2         // Skip to stage 2 immediately
} failsafeSwitchMode_e;
```

## Failsafe State Machine

### Stage 1: Signal Loss Detection

```c
// Triggered when:
// - RC packets lost for > failsafe_delay (default 1.5s)
// - Any flight channel invalid for > 300ms
// - BOXFAILSAFE switch activated

void failsafeOnValidDataFailed(void) {
    setArmingDisabled(ARMING_DISABLED_RX_FAILSAFE);
    failsafeState.validRxDataFailedAt = millis();
    
    // If stage 1 delay exceeded, set link DOWN
    if ((failsafeState.validRxDataFailedAt - failsafeState.validRxDataReceivedAt) > failsafeState.rxDataFailurePeriod) {
        failsafeState.rxLinkState = FAILSAFE_RXLINK_DOWN;
    }
}
```

### Stage 2: Failsafe Response

```c
void failsafeUpdateState(void) {
    switch(failsafeState.phase) {
        case FAILSAFE_IDLE:
            if (!receivingRxData && armed) {
                if (throttleWasLowForDelayPeriod) {
                    // Just disarm if throttle was low
                    failsafeState.phase = FAILSAFE_LANDED;
                } else {
                    failsafeState.phase = FAILSAFE_RX_LOSS_DETECTED;
                }
            }
            break;
            
        case FAILSAFE_RX_LOSS_DETECTED:
            failsafeState.active = true;
            switch(failsafeConfig()->failsafe_procedure) {
                case FAILSAFE_PROCEDURE_AUTO_LANDING:
                    failsafeState.phase = FAILSAFE_LANDING;
                    break;
                case FAILSAFE_PROCEDURE_DROP_IT:
                    failsafeState.phase = FAILSAFE_LANDED;
                    break;
                case FAILSAFE_PROCEDURE_GPS_RESCUE:
                    ENABLE_FLIGHT_MODE(GPS_RESCUE_MODE);
                    failsafeState.phase = FAILSAFE_GPS_RESCUE;
                    break;
            }
            break;
            
        case FAILSAFE_LANDING:
            // Apply landing throttle
            // Check for timeout or manual disarm
            if (failsafeShouldHaveCausedLandingByNow()) {
                failsafeState.phase = FAILSAFE_LANDED;
            }
            break;
            
        case FAILSAFE_LANDED:
            disarm(DISARM_REASON_FAILSAFE);
            setArmingDisabled(ARMING_DISABLED_FAILSAFE);
            failsafeState.phase = FAILSAFE_RX_LOSS_MONITORING;
            break;
            
        case FAILSAFE_RX_LOSS_MONITORING:
            // Waiting for signal recovery + recovery delay
            if (receivingRxData && millis() > failsafeState.receivingRxDataPeriod) {
                failsafeState.phase = FAILSAFE_RX_LOSS_RECOVERED;
            }
            break;
            
        case FAILSAFE_RX_LOSS_RECOVERED:
            failsafeState.active = false;
            failsafeState.phase = FAILSAFE_IDLE;
            unsetArmingDisabled(ARMING_DISABLED_FAILSAFE);
            break;
    }
}
```

## Signal Recovery

```c
void failsafeOnValidDataReceived(void) {
    failsafeState.validRxDataReceivedAt = millis();
    
    // Check if we've had valid data for recovery period
    if ((failsafeState.validRxDataReceivedAt - failsafeState.validRxDataFailedAt) > failsafeState.rxDataRecoveryPeriod) {
        failsafeState.rxLinkState = FAILSAFE_RXLINK_UP;
        unsetArmingDisabled(ARMING_DISABLED_RX_FAILSAFE);
    }
}
```

Recovery timing:
- **Switch-induced failsafe**: Immediate recovery (receivingRxDataPeriodPreset = 0)
- **True signal loss**: Default 500ms-1s after signal returns

## Timing Constants

```c
#define MILLIS_PER_TENTH_SECOND      100
#define MILLIS_PER_SECOND           1000
#define PERIOD_OF_1_SECONDS            1 * MILLIS_PER_SECOND
#define PERIOD_OF_3_SECONDS            3 * MILLIS_PER_SECOND
#define PERIOD_OF_30_SECONDS          30 * MILLIS_PER_SECOND
#define PERIOD_RXDATA_FAILURE        10     // millis - scheduler period
#define PERIOD_RXDATA_RECOVERY       100    // millis - minimum recovery time
```

## Failsafe State Structure

```c
typedef struct failsafeState_s {
    int16_t events;                         // Count of failsafe events
    bool monitoring;                        // Failsafe monitoring active
    bool active;                            // Failsafe currently active
    uint32_t rxDataFailurePeriod;           // Time before stage 2 (ms)
    uint32_t rxDataRecoveryPeriod;          // Time before recovery allowed (ms)
    uint32_t validRxDataReceivedAt;         // Timestamp of last valid data
    uint32_t validRxDataFailedAt;           // Timestamp of first invalid data
    uint32_t throttleLowPeriod;             // Throttle low duration tracking
    uint32_t landingShouldBeFinishedAt;     // Landing timeout timestamp
    uint32_t receivingRxDataPeriod;         // Recovery period end timestamp
    uint32_t receivingRxDataPeriodPreset;   // Configured recovery period
    failsafePhase_e phase;                  // Current failsafe phase
    failsafeRxLinkState_e rxLinkState;      // RX link state
    bool boxFailsafeSwitchWasOn;            // Failsafe switch state at trigger
} failsafeState_t;
```

## Just Disarm Logic

If throttle was low before failsafe:
```c
if (millis() > failsafeState.throttleLowPeriod) {
    // Throttle was low for failsafe_throttle_low_delay
    // Skip landing, just disarm
    failsafeState.phase = FAILSAFE_LANDED;
}
```

This prevents:
- False arming when TX powered up after quad
- Dangerous takeoff if signal lost during low throttle

## GPS Rescue Integration

```c
#ifdef USE_GPS_RESCUE
case FAILSAFE_PROCEDURE_GPS_RESCUE:
    ENABLE_FLIGHT_MODE(GPS_RESCUE_MODE);
    failsafeState.phase = FAILSAFE_GPS_RESCUE;
    break;
    
case FAILSAFE_GPS_RESCUE:
    if (receivingRxData) {
        if (areSticksActive(failsafeConfig()->failsafe_stick_threshold)) {
            // Exit rescue on stick input
            failsafeState.phase = FAILSAFE_RX_LOSS_RECOVERED;
        }
    } else if (!armed) {
        // Disarmed during rescue
        failsafeState.phase = FAILSAFE_LANDED;
    }
    break;
#endif
```

## Public API Functions

```c
void failsafeInit(void);                                    // Initialize failsafe
void failsafeReset(void);                                   // Reset state
void failsafeStartMonitoring(void);                         // Start monitoring
void failsafeUpdateState(void);                             // Main state machine
void failsafeCheckDataFailurePeriod(void);                  // Check for timeout

failsafePhase_e failsafePhase(void);                        // Get current phase
bool failsafeIsMonitoring(void);                            // Check if monitoring
bool failsafeIsActive(void);                                // Check if active
bool failsafeIsReceivingRxData(void);                       // Check RX link status

void failsafeOnRxSuspend(uint32_t usSuspendPeriod);         // Pause monitoring
void failsafeOnRxResume(void);                              // Resume monitoring
void failsafeOnValidDataReceived(void);                     // Valid data received
void failsafeOnValidDataFailed(void);                       // Data reception failed
```

## CLI Configuration

```
failsafe_delay = 15                    # Stage 1 delay (0.1s units, max 200)
failsafe_off_delay = 10                # Landing timeout (0.1s units)
failsafe_throttle = 1000               # Landing throttle (1000-2000)
failsafe_switch_mode = STAGE1          # Switch behavior
failsafe_procedure = DROP              # Response type
failsafe_recovery_delay = 5            # Recovery delay (0.1s units)
failsafe_throttle_low_delay = 100      # JustDisarm delay (0.1s units)
failsafe_stick_threshold = 30          # Rescue exit threshold (%)
```

## Procedure Names

```c
const char * const failsafeProcedureNames[FAILSAFE_PROCEDURE_COUNT] = {
    "AUTO-LAND",
    "DROP",
#ifdef USE_GPS_RESCUE
    "GPS-RESCUE",
#endif
};
```
