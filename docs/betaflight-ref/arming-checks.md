# Betaflight Arming Checks

## Overview

Betaflight implements comprehensive safety checks that must pass before the aircraft can be armed. These checks prevent dangerous situations like arming with a stuck motor, faulty sensors, or in an unsafe configuration.

## Arming Disable Flags

Located in `src/main/fc/runtime_config.h` and `src/main/fc/runtime_config.c`:

```c
typedef enum {
    ARMING_DISABLED_NO_GYRO         = (1 << 0),   // 0x0001
    ARMING_DISABLED_FAILSAFE        = (1 << 1),   // 0x0002
    ARMING_DISABLED_RX_FAILSAFE     = (1 << 2),   // 0x0004
    ARMING_DISABLED_NOT_DISARMED    = (1 << 3),   // 0x0008
    ARMING_DISABLED_BOXFAILSAFE     = (1 << 4),   // 0x0010
    ARMING_DISABLED_RUNAWAY_TAKEOFF = (1 << 5),   // 0x0020
    ARMING_DISABLED_CRASH_DETECTED  = (1 << 6),   // 0x0040
    ARMING_DISABLED_THROTTLE        = (1 << 7),   // 0x0080
    ARMING_DISABLED_ANGLE           = (1 << 8),   // 0x0100
    ARMING_DISABLED_BOOT_GRACE_TIME = (1 << 9),   // 0x0200
    ARMING_DISABLED_NOPREARM        = (1 << 10),  // 0x0400
    ARMING_DISABLED_LOAD            = (1 << 11),  // 0x0800
    ARMING_DISABLED_CALIBRATING     = (1 << 12),  // 0x1000
    ARMING_DISABLED_CLI             = (1 << 13),  // 0x2000
    ARMING_DISABLED_CMS_MENU        = (1 << 14),  // 0x4000
    ARMING_DISABLED_BST             = (1 << 15),  // 0x8000
    ARMING_DISABLED_MSP             = (1 << 16),  // 0x10000
    ARMING_DISABLED_PARALYZE        = (1 << 17),  // 0x20000
    ARMING_DISABLED_GPS             = (1 << 18),  // 0x40000
    ARMING_DISABLED_RESC            = (1 << 19),  // 0x80000
    ARMING_DISABLED_DSHOT_TELEM     = (1 << 20),  // 0x100000
    ARMING_DISABLED_REBOOT_REQUIRED = (1 << 21),  // 0x200000
    ARMING_DISABLED_DSHOT_BITBANG   = (1 << 22),  // 0x400000
    ARMING_DISABLED_ACC_CALIBRATION = (1 << 23),  // 0x800000
    ARMING_DISABLED_MOTOR_PROTOCOL  = (1 << 24),  // 0x1000000
    ARMING_DISABLED_CRASHFLIP       = (1 << 25),  // 0x2000000
    ARMING_DISABLED_ALTHOLD         = (1 << 26),  // 0x4000000
    ARMING_DISABLED_POSHOLD         = (1 << 27),  // 0x8000000
    ARMING_DISABLED_ARM_SWITCH      = (1 << 28),  // 0x10000000
} armingDisableFlags_e;
```

## Arming Disable Flag Names

```c
const char *armingDisableFlagNames[]= {
    "NOGYRO",
    "FAILSAFE",
    "RXLOSS",
    "NOT_DISARMED",
    "BOXFAILSAFE",
    "RUNAWAY",
    "CRASH",
    "THROTTLE",
    "ANGLE",
    "BOOTGRACE",
    "NOPREARM",
    "LOAD",
    "CALIB",
    "CLI",
    "CMS",
    "BST",
    "MSP",
    "PARALYZE",
    "GPS",
    "RESCUE_SW",
    "DSHOT_TELEM",
    "REBOOT_REQD",
    "DSHOT_BBANG",
    "NO_ACC_CAL",
    "MOTOR_PROTO",
    "FLIP_SWITCH",
    "ALT_HOLD_SW",
    "POS_HOLD_SW",
    "ARM_SWITCH",
};
```

## Detailed Check Descriptions

### ARMING_DISABLED_NO_GYRO (0x0001)
**Name**: NOGYRO
**Trigger**: Gyro sensor not detected or failed initialization
**Resolution**: Check gyro wiring, ensure correct gyro alignment in config

### ARMING_DISABLED_FAILSAFE (0x0002)
**Name**: FAILSAFE
**Trigger**: Failsafe has occurred and aircraft was disarmed
**Resolution**: Wait for RX link recovery period (default 500ms-1s), then re-arm

### ARMING_DISABLED_RX_FAILSAFE (0x0004)
**Name**: RXLOSS
**Trigger**: No valid receiver signal detected
**Resolution**: Check receiver connection, bind transmitter, ensure proper RX configuration

### ARMING_DISABLED_NOT_DISARMED (0x0008)
**Name**: NOT_DISARMED
**Trigger**: Already armed
**Resolution**: Disarm first before attempting to arm again

### ARMING_DISABLED_BOXFAILSAFE (0x0010)
**Name**: BOXFAILSAFE
**Trigger**: Failsafe mode switch is active
**Resolution**: Turn off failsafe mode switch

### ARMING_DISABLED_RUNAWAY_TAKEOFF (0x0020)
**Name**: RUNAWAY
**Trigger**: Runaway takeoff detected (motors spinning too fast without stick input)
**Resolution**: Disarm and re-arm. Indicates potential configuration issue

### ARMING_DISABLED_CRASH_DETECTED (0x0040)
**Name**: CRASH
**Trigger**: Crash was detected during flight
**Resolution**: Disarm, check aircraft for damage, then re-arm

### ARMING_DISABLED_THROTTLE (0x0080)
**Name**: THROTTLE
**Trigger**: Throttle channel is not at minimum
**Resolution**: Lower throttle stick to minimum position

### ARMING_DISABLED_ANGLE (0x0100)
**Name**: ANGLE
**Trigger**: Aircraft is tilted beyond small angle limit (default 25 degrees)
**Resolution**: Level the aircraft before arming

### ARMING_DISABLED_BOOT_GRACE_TIME (0x0200)
**Name**: BOOTGRACE
**Trigger**: Within boot grace period (5 seconds after boot by default)
**Resolution**: Wait for boot grace period to expire

### ARMING_DISABLED_NOPREARM (0x0400)
**Name**: NOPREARM
**Trigger**: Pre-arm switch not activated (when configured)
**Resolution**: Activate pre-arm switch before arming switch

### ARMING_DISABLED_LOAD (0x0800)
**Name**: LOAD
**Trigger**: System is under heavy load (task overruns)
**Resolution**: Reduce loop rates, disable features, or check for hardware issues

### ARMING_DISABLED_CALIBRATING (0x1000)
**Name**: CALIB
**Trigger**: Gyro calibration in progress
**Resolution**: Wait for calibration to complete (1-2 seconds), keep aircraft still

### ARMING_DISABLED_CLI (0x2000)
**Name**: CLI
**Trigger**: CLI (Command Line Interface) is active
**Resolution**: Exit CLI by typing 'exit' or reboot

### ARMING_DISABLED_CMS_MENU (0x4000)
**Name**: CMS
**Trigger**: CMS (Configuration Menu System) is open
**Resolution**: Exit CMS menu

### ARMING_DISABLED_MSP (0x10000)
**Name**: MSP
**Trigger**: MSP (Multiwii Serial Protocol) is controlling the aircraft
**Resolution**: Disconnect configurator or MSP control source

### ARMING_DISABLED_GPS (0x40000)
**Name**: GPS
**Trigger**: GPS requirements not met (when GPS rescue mode requires it)
**Resolution**: Wait for GPS fix, check GPS wiring

### ARMING_DISABLED_ACC_CALIBRATION (0x800000)
**Name**: NO_ACC_CAL
**Trigger**: Accelerometer not calibrated
**Resolution**: Calibrate accelerometer via configurator or stick commands

### ARMING_DISABLED_MOTOR_PROTOCOL (0x1000000)
**Name**: MOTOR_PROTO
**Trigger**: Motor protocol not configured or invalid
**Resolution**: Configure motor protocol (DShot, PWM, etc.) in configurator

## Arming Logic Flow

```c
// Main arming checks in rc_controls.c
void processRcStickPositions(void) {
    // Check if trying to arm
    if (isUsingSticksToArm) {
        // Check all arming disable flags
        if (isArmingDisabled()) {
            // Cannot arm - check specific flags
            armingDisableFlags_e flags = getArmingDisableFlags();
            // Report most critical reason
        }
    }
}
```

## Throttle Safety Check

Located in `src/main/fc/rc_controls.c`:

```c
throttleStatus_e calculateThrottleStatus(void) {
    if (featureIsEnabled(FEATURE_3D)) {
        // 3D mode throttle checks
        if (rcData[THROTTLE] < rxConfig()->mincheck) {
            return THROTTLE_LOW;
        }
    } else if (rcData[THROTTLE] < rxConfig()->mincheck) {
        // Normal mode: throttle below mincheck
        return THROTTLE_LOW;
    }
    return THROTTLE_HIGH;
}
```

## Arming Methods

### Stick Arming
```c
// Yaw right + throttle low to arm
if (rcSticks == THR_LO + YAW_HI) {
    // Attempt arming
}

// Yaw left + throttle low to disarm  
if (rcSticks == THR_LO + YAW_LO) {
    // Disarm
}
```

### Switch Arming
Uses AUX channel configured as ARM mode.

### Pre-arm Switch
Secondary safety switch that must be active before main arm switch:
```c
if (IS_RC_MODE_ACTIVE(BOXPREARM) || armingConfig()->prearm_allow_rearm) {
    unsetArmingDisabled(ARMING_DISABLED_NOPREARM);
}
```

## Arming Configuration

```c
typedef struct armingConfig_s {
    uint8_t gyro_cal_on_first_arm;      // Calibrate gyro on first arm
    uint8_t auto_disarm_delay;          // Auto-disarm delay in seconds (0 = disabled)
    uint8_t prearm_allow_rearm;         // Allow re-arming without pre-arm switch
} armingConfig_t;
```

## Disarm Reasons

```c
typedef enum {
    DISARM_REASON_NONE            = 0,
    DISARM_REASON_TIMEOUT         = 1,   // Auto-disarm timeout
    DISARM_REASON_STICKS          = 2,   // Stick command
    DISARM_REASON_SWITCH          = 3,   // Switch command
    DISARM_REASON_FAILSAFE        = 4,   // Failsafe triggered
    DISARM_REASON_CRASH_PROTECTION = 5,  // Crash detected
    DISARM_REASON_RUNAWAY_TAKEOFF = 6,   // Runaway takeoff
    DISARM_REASON_GPS_RESCUE      = 7,   // GPS rescue completed/failed
    DISARM_REASON_LANDING         = 8,   // Auto-landing disarm
} disarmReason_e;
```

## Reading Arming Flags

### Via CLI
```
status
```
Shows current arming disable flags.

### Via OSD
Arming disable reasons are displayed when attempting to arm.

### Programmatically
```c
armingDisableFlags_e flags = getArmingDisableFlags();
const char *reason = getArmingDisableFlagName(flags);
```

## Interpreting Arming Flags

To interpret arming disable flags:

1. **Check the flag value** - Each bit represents a different disable reason
2. **Find the most critical** - Flags are ordered by criticality in the enum
3. **Multiple flags** - Can have multiple flags set simultaneously

Example:
```c
// Check if specific flag is set
if (getArmingDisableFlags() & ARMING_DISABLED_THROTTLE) {
    // Throttle is not low
}

// Check if any flag is set
if (isArmingDisabled()) {
    // Cannot arm
}
```
