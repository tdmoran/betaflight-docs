# Betaflight Error Codes Reference

## Overview

This document describes all arming disable flags, error codes, and runtime configuration flags used in Betaflight.

## Arming Disable Flags

### Complete Flag List (from runtime_config.h)

| Bit | Flag Name | Hex Value | Description |
|-----|-----------|-----------|-------------|
| 0 | ARMING_DISABLED_NO_GYRO | 0x00000001 | Gyro not detected or failed |
| 1 | ARMING_DISABLED_FAILSAFE | 0x00000002 | Failsafe has occurred |
| 2 | ARMING_DISABLED_RX_FAILSAFE | 0x00000004 | No valid receiver signal |
| 3 | ARMING_DISABLED_NOT_DISARMED | 0x00000008 | Already armed |
| 4 | ARMING_DISABLED_BOXFAILSAFE | 0x00000010 | Failsafe switch is active |
| 5 | ARMING_DISABLED_RUNAWAY_TAKEOFF | 0x00000020 | Runaway takeoff detected |
| 6 | ARMING_DISABLED_CRASH_DETECTED | 0x00000040 | Crash was detected |
| 7 | ARMING_DISABLED_THROTTLE | 0x00000080 | Throttle not at minimum |
| 8 | ARMING_DISABLED_ANGLE | 0x00000100 | Aircraft tilted beyond limit |
| 9 | ARMING_DISABLED_BOOT_GRACE_TIME | 0x00000200 | Within boot grace period |
| 10 | ARMING_DISABLED_NOPREARM | 0x00000400 | Pre-arm switch not active |
| 11 | ARMING_DISABLED_LOAD | 0x00000800 | CPU load too high |
| 12 | ARMING_DISABLED_CALIBRATING | 0x00001000 | Gyro calibration in progress |
| 13 | ARMING_DISABLED_CLI | 0x00002000 | CLI is active |
| 14 | ARMING_DISABLED_CMS_MENU | 0x00004000 | CMS menu is open |
| 15 | ARMING_DISABLED_BST | 0x00008000 | BST (BlueJay) is active |
| 16 | ARMING_DISABLED_MSP | 0x00010000 | MSP control active |
| 17 | ARMING_DISABLED_PARALYZE | 0x00020000 | Paralyze mode active |
| 18 | ARMING_DISABLED_GPS | 0x00040000 | GPS requirements not met |
| 19 | ARMING_DISABLED_RESC | 0x00080000 | GPS Rescue switch active |
| 20 | ARMING_DISABLED_DSHOT_TELEM | 0x00100000 | DShot telemetry not ready |
| 21 | ARMING_DISABLED_REBOOT_REQUIRED | 0x00200000 | Reboot required |
| 22 | ARMING_DISABLED_DSHOT_BITBANG | 0x00400000 | DShot bitbang issue |
| 23 | ARMING_DISABLED_ACC_CALIBRATION | 0x00800000 | ACC not calibrated |
| 24 | ARMING_DISABLED_MOTOR_PROTOCOL | 0x01000000 | Motor protocol not set |
| 25 | ARMING_DISABLED_CRASHFLIP | 0x02000000 | Crashflip switch active |
| 26 | ARMING_DISABLED_ALTHOLD | 0x04000000 | Alt hold switch active |
| 27 | ARMING_DISABLED_POSHOLD | 0x08000000 | Pos hold switch active |
| 28 | ARMING_DISABLED_ARM_SWITCH | 0x10000000 | Arm switch in wrong position |

### Total Count

```c
#define ARMING_DISABLE_FLAGS_COUNT 29
```

## Arming Flag Names (OSD Display)

```c
const char *armingDisableFlagNames[]= {
    "NOGYRO",       // 0 - No gyro detected
    "FAILSAFE",     // 1 - Failsafe occurred
    "RXLOSS",       // 2 - Receiver signal lost
    "NOT_DISARMED", // 3 - Already armed
    "BOXFAILSAFE",  // 4 - Failsafe switch on
    "RUNAWAY",      // 5 - Runaway takeoff
    "CRASH",        // 6 - Crash detected
    "THROTTLE",     // 7 - Throttle not low
    "ANGLE",        // 8 - Tilt angle too high
    "BOOTGRACE",    // 9 - Boot grace period
    "NOPREARM",     // 10 - No pre-arm
    "LOAD",         // 11 - High CPU load
    "CALIB",        // 12 - Calibrating
    "CLI",          // 13 - CLI active
    "CMS",          // 14 - CMS menu
    "BST",          // 15 - BST active
    "MSP",          // 16 - MSP active
    "PARALYZE",     // 17 - Paralyze mode
    "GPS",          // 18 - GPS not ready
    "RESCUE_SW",    // 19 - Rescue switch on
    "DSHOT_TELEM",  // 20 - DShot telem issue
    "REBOOT_REQD",  // 21 - Reboot required
    "DSHOT_BBANG",  // 22 - DShot bitbang
    "NO_ACC_CAL",   // 23 - ACC not calibrated
    "MOTOR_PROTO",  // 24 - No motor protocol
    "FLIP_SWITCH",  // 25 - Crashflip switch
    "ALT_HOLD_SW",  // 26 - Alt hold switch
    "POS_HOLD_SW",  // 27 - Pos hold switch
    "ARM_SWITCH"    // 28 - Arm switch
};
```

## Arming Flags (State)

Separate from disable flags, these indicate current arming state:

```c
typedef enum {
    ARMED                       = (1 << 0),   // 0x01 - Currently armed
    WAS_EVER_ARMED              = (1 << 1),   // 0x02 - Was armed since boot
    WAS_ARMED_WITH_PREARM       = (1 << 2),   // 0x04 - Armed using pre-arm
} armingFlag_e;
```

## Flight Mode Flags

```c
typedef enum {
    ANGLE_MODE      = (1 << 0),    // 0x0001 - Self-leveling on roll/pitch
    HORIZON_MODE    = (1 << 1),    // 0x0002 - Horizon mode
    MAG_MODE        = (1 << 2),    // 0x0004 - Heading hold
    ALT_HOLD_MODE   = (1 << 3),    // 0x0008 - Altitude hold
    POS_HOLD_MODE   = (1 << 5),    // 0x0020 - Position hold
    HEADFREE_MODE   = (1 << 6),    // 0x0040 - Head free
    CHIRP_MODE      = (1 << 7),    // 0x0080 - Chirp/autotune
    PASSTHRU_MODE   = (1 << 8),    // 0x0100 - Pass through (wings)
    FAILSAFE_MODE   = (1 << 10),   // 0x0400 - Failsafe active
    GPS_RESCUE_MODE = (1 << 11),   // 0x0800 - GPS rescue active
} flightModeFlags_e;
```

## State Flags

```c
typedef enum {
    GPS_FIX_HOME   = (1 << 0),     // 0x01 - Home position set
    GPS_FIX        = (1 << 1),     // 0x02 - GPS has valid fix
    GPS_FIX_EVER   = (1 << 2),     // 0x04 - GPS had fix at some point
} stateFlags_t;
```

## Gyro Overflow Check Modes

```c
typedef enum {
    GYRO_OVERFLOW_CHECK_NONE = 0,       // No overflow checking
    GYRO_OVERFLOW_CHECK_YAW = 1,        // Check Yaw only
    GYRO_OVERFLOW_CHECK_ALL_AXES = 2,   // Check all axes
} gyroOverflow_e;
```

## Gyro Overflow Thresholds

```c
#define GYRO_OVERFLOW_TRIGGER_THRESHOLD 31980  // 97.5% full scale
#define GYRO_OVERFLOW_RESET_THRESHOLD 30340    // 92.5% full scale

// For 2000 dps full scale:
// Trigger: 1950 dps (31980 / 32768 * 2000)
// Reset: 1850 dps (30340 / 32768 * 2000)
```

## Disarm Reasons

```c
typedef enum {
    DISARM_REASON_NONE              = 0,
    DISARM_REASON_TIMEOUT           = 1,   // Auto-disarm timeout
    DISARM_REASON_STICKS            = 2,   // Stick command disarm
    DISARM_REASON_SWITCH            = 3,   // Switch disarm
    DISARM_REASON_FAILSAFE          = 4,   // Failsafe disarm
    DISARM_REASON_CRASH_PROTECTION  = 5,   // Crash protection
    DISARM_REASON_RUNAWAY_TAKEOFF   = 6,   // Runaway takeoff
    DISARM_REASON_GPS_RESCUE        = 7,   // GPS rescue
    DISARM_REASON_LANDING           = 8,   // Landing detection
} disarmReason_e;
```

## Sensor Bitmasks

```c
#define SENSOR_GYRO (1 << 0)           // 0x01
#define SENSOR_ACC (1 << 1)            // 0x02
#define SENSOR_BARO (1 << 2)           // 0x04
#define SENSOR_MAG (1 << 3)            // 0x08
#define SENSOR_SONAR (1 << 4)          // 0x10
#define SENSOR_GPS (1 << 5)            // 0x20
#define SENSOR_RANGEFINDER (1 << 6)    // 0x40
```

## RX Signal Loss Patterns

```c
// Receiver signal loss indicators in rx.c
#define RX_LOSS_TRIGGER_INTERVAL 100   // ms without valid packet

// When signal lost:
// 1. rcData channels frozen at last values (or preset failsafe values)
// 2. setArmingDisabled(ARMING_DISABLED_RX_FAILSAFE) called
// 3. OSD shows "RXLOSS"
// 4. After recovery period (default 500ms-1s), arming allowed again
```

## Interpreting Arming Disable Flags

### Example 1: Multiple Flags
```
Arming disable flags: 0x00000184

Breakdown:
- 0x00000184 = 0x00000100 | 0x00000080 | 0x00000004
- Bit 8 (0x100): ANGLE - Aircraft tilted
- Bit 7 (0x80): THROTTLE - Throttle not low
- Bit 2 (0x4): RXLOSS - No receiver signal
```

### Example 2: CLI Status Output
```
# status
Arming disable flags: RXLOSS CLI

Interpretation:
- RXLOSS (0x00000004): No receiver signal
- CLI (0x00002000): CLI is open
```

### Programmatic Interpretation

```c
// Check specific flag
if (getArmingDisableFlags() & ARMING_DISABLED_THROTTLE) {
    // Throttle is not at minimum
}

// Get most critical reason (LSB)
armingDisableFlags_e getMostCriticalDisableReason(void) {
    armingDisableFlags_e flags = getArmingDisableFlags();
    if (!flags) return 0;
    
    // Find first set bit (most critical)
    unsigned idx = ffs(flags & -flags) - 1;
    return (1 << idx);
}

// Get human-readable name
const char *getArmingDisableFlagName(ARMING_DISABLED_THROTTLE);
// Returns: "THROTTLE"
```

## Common Error Scenarios

### Scenario 1: Can't Arm After Boot
```
Arming flags: BOOTGRACE CALIB

- Wait 5 seconds for BOOTGRACE
- Keep aircraft still for CALIB (1-2 seconds)
```

### Scenario 2: No Receiver Signal
```
Arming flags: RXLOSS

- Check receiver wiring
- Ensure transmitter is bound
- Check receiver configuration in ports tab
```

### Scenario 3: Calibration Issues
```
Arming flags: NOGYRO NO_ACC_CAL

- Check gyro wiring (NOGYRO)
- Calibrate accelerometer (NO_ACC_CAL)
```

### Scenario 4: CLI Left Open
```
Arming flags: CLI

- Type 'exit' in CLI
- Or click "Disconnect" in configurator
```

## Debug Values

### Debug Modes Related to Errors

```c
DEBUG_GYRO_CALIBRATION    = 26,  // Gyro calibration status
DEBUG_CRSF_LINK_STATISTICS = 58, // CRSF link quality
DEBUG_RX_SIGNAL_LOSS      = 74,  // RX signal loss events
```

### Reading Debug
```c
// In blackbox or configurator:
// debug[0-3] show internal values

// Example: DEBUG_GYRO_CALIBRATION
debug[0] = roll_stddev;
debug[1] = pitch_stddev;
debug[2] = yaw_stddev;
debug[3] = cycles_remaining;
```
