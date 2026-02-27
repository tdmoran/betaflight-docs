# Betaflight Useful Constants Reference

## Overview

This document contains commonly used constants, default values, and recommended settings extracted from Betaflight source code.

## Default PID Values

### Multirotor Default PIDs

```c
// From src/main/flight/pid.h
#define PID_ROLL_DEFAULT  { 45, 80, 30, 120, 0 }   // P, I, D, F, S
#define PID_PITCH_DEFAULT { 47, 84, 34, 125, 0 }
#define PID_YAW_DEFAULT   { 45, 80,  0, 120, 0 }

// D-Max defaults (per axis)
#define D_MAX_DEFAULT     { 40, 46, 0 }
```

### PID Scaling Factors

```c
#define PTERM_SCALE 0.032029f       // P-term internal scaling
#define ITERM_SCALE 0.244381f       // I-term internal scaling
#define DTERM_SCALE 0.000529f       // D-term internal scaling
#define FEEDFORWARD_SCALE 0.013754f // Feedforward internal scaling
#define S_TERM_SCALE 0.01f          // S-term internal scaling (wings)
```

### PID Output Limits

```c
#define PIDSUM_LIMIT         500     // Roll/Pitch PID sum limit
#define PIDSUM_LIMIT_YAW     400     // Yaw PID sum limit
#define PIDSUM_LIMIT_MIN     100     // Minimum PID sum limit
#define PIDSUM_LIMIT_MAX     1000    // Maximum PID sum limit

#define PID_GAIN_MAX         250     // Maximum PID gain value
#define F_GAIN_MAX           1000    // Maximum feedforward gain
```

## Filter Defaults

### Gyro Filter Defaults

```c
#define GYRO_LPF1_DYN_MIN_HZ_DEFAULT 250   // Dynamic LPF min
#define GYRO_LPF1_DYN_MAX_HZ_DEFAULT 500   // Dynamic LPF max
#define GYRO_LPF2_HZ_DEFAULT 500           // Static LPF 2
```

### D-term Filter Defaults

```c
#define DTERM_LPF1_DYN_MIN_HZ_DEFAULT 75   // Dynamic D-term LPF min
#define DTERM_LPF1_DYN_MAX_HZ_DEFAULT 150  // Dynamic D-term LPF max
#define DTERM_LPF2_HZ_DEFAULT 150          // Static D-term LPF 2
```

### I-term Relax Defaults

```c
#define ITERM_RELAX_SETPOINT_THRESHOLD 40.0f  // HPF threshold (deg/sec)
#define ITERM_RELAX_CUTOFF_DEFAULT 15         // LPF cutoff (Hz)
```

## TPA (Throttle PID Attenuation) Defaults

```c
#define TPA_MAX 100                     // Maximum TPA rate

// Default settings from pid.c reset template
.tpa_mode = TPA_MODE_D,              // Attenuate D only (or PD)
.tpa_rate = 65,                       // 65% reduction at full throttle
.tpa_breakpoint = 1350,               // Start attenuation at 1350 throttle
.tpa_low_rate = 20,                   // 20% reduction at zero throttle
.tpa_low_breakpoint = 1050,           // Low TPA breakpoint
```

## Anti-Gravity Defaults

```c
#define ANTIGRAVITY_KI 0.34f         // I-term boost constant
#define ANTIGRAVITY_KP 0.0034f       // P-term boost constant

// From config
.anti_gravity_gain = 80,             // Anti-gravity gain
.anti_gravity_cutoff_hz = 5,         // LPF cutoff for throttle derivative
.anti_gravity_p_gain = 100,          // P-term anti-gravity gain
```

## RC Command Ranges

```c
#define PWM_RANGE_MIN 1000           // Minimum PWM value
#define PWM_RANGE_MAX 2000           // Maximum PWM value
#define PWM_RANGE (PWM_RANGE_MAX - PWM_RANGE_MIN)  // 1000

#define PWM_RANGE_MIDDLE (PWM_RANGE_MIN + (PWM_RANGE / 2))  // 1500

// RC stick ranges
#define RX_MIN_CHECK 1100            // Minimum check value
#define RX_MAX_CHECK 1900            // Maximum check value
#define RX_MID_CHECK 1500            // Middle check value
```

## Failsafe Defaults

```c
#define DEFAULT_FAILSAFE_RECOVERY_DELAY 5  // 500ms

.failsafe_throttle = 1000,                  // Throttle off
.failsafe_throttle_low_delay = 100,         // 10 seconds
.failsafe_delay = 15,                       // 1.5 seconds (stage 1)
.failsafe_landing_time = 60,                // 60 seconds max landing
.failsafe_recovery_delay = 5,               // 500ms recovery time
.failsafe_stick_threshold = 30,             // 30% stick deflection
```

## Crash Detection Thresholds

```c
// From pid.c defaults
.crash_time = 500,                   // 500ms crash recovery time
.crash_delay = 0,                    // No delay before detection
.crash_recovery_angle = 10,          // 10 degrees for level recovery
.crash_recovery_rate = 100,          // 100 deg/sec for recovery
.crash_dthreshold = 50,              // D-term threshold (deg/sec/sec)
.crash_gthreshold = 400,             // Gyro threshold (deg/sec)
.crash_setpoint_threshold = 350,     // Setpoint threshold (deg/sec)
.crash_limit_yaw = 200,              // Yaw error limit during recovery
```

## Gyro Configuration

```c
#define GYRO_OVERFLOW_TRIGGER_THRESHOLD 31980  // 97.5% full scale
#define GYRO_OVERFLOW_RESET_THRESHOLD 30340    // 92.5% full scale

// Default yaw spin threshold
.yaw_spin_threshold = 1950,          // 1950 deg/sec

// Calibration
.gyroCalibrationDuration = 125,      // 1.25 seconds
.gyroMovementCalibrationThreshold = 48,  // Movement threshold
```

## Feedforward Defaults

```c
.feedforward_averaging = FEEDFORWARD_AVERAGING_2_POINT,
.feedforward_max_rate_limit = 90,    // 90% of max rate
.feedforward_smooth_factor = 65,     // Smoothing factor
.feedforward_jitter_factor = 7,      // Jitter attenuation
.feedforward_boost = 15,             // 15% acceleration boost
.feedforward_transition = 0,          // No transition attenuation
.feedforward_yaw_hold_gain = 15,     // Yaw hold gain
.feedforward_yaw_hold_time = 100,    // 100ms time constant
```

## Dynamic Idle Defaults

```c
.dyn_idle_min_rpm = 0,               // Disabled by default
.dyn_idle_p_gain = 50,
.dyn_idle_i_gain = 50,
.dyn_idle_d_gain = 50,
.dyn_idle_max_increase = 150,        // 150% max increase
```

## Launch Control Defaults

```c
#define LAUNCH_CONTROL_MAX_RATE 100.0f    // Max rate (deg/sec)
#define LAUNCH_CONTROL_MIN_RATE 5.0f      // Min rate near limit
#define LAUNCH_CONTROL_ANGLE_WINDOW 10.0f // Angle window for rate scaling

// Settings
.launchControlMode = LAUNCH_CONTROL_MODE_PITCHONLY,
.launchControlThrottlePercent = 20,
.launchControlAngleLimit = 0,        // Disabled
.launchControlGain = 40,
.launchControlAllowTriggerReset = true,
```

## 3D Mode Defaults

```c
.deadband3d_low = 1406,               // 3D deadband low
.deadband3d_high = 1514,              // 3D deadband high
.neutral3d = 1460,                    // 3D neutral point
.deadband3d_throttle = 50,            // Throttle deadband
.limit3d_low = 1000,                  // 3D low limit
.limit3d_high = 2000,                 // 3D high limit
```

## Angle/Horizon Mode Defaults

```c
.angle_limit = 60,                    // Max angle (degrees)
.horizon_limit_degrees = 135,         // Horizon limit (degrees)
.angle_feedforward_smoothing_ms = 80, // Feedforward smoothing
.angle_earth_ref = 100,               // Earth reference amount
.horizon_delay_ms = 500,              // Horizon strength delay
```

## Crash Flip Defaults

```c
#define CRASHFLIP_MOTOR_DEADBAND 0.02f   // 2% motor deadband
#define CRASHFLIP_STICK_DEADBAND 0.15f   // 15% stick deadband

// Settings
.crashflip_motor_percent = 0,         // 0 = full power
.crashflip_rate = 35,                 // Rate limit (0 = disabled)
```

## Timing Constants

```c
// Scheduler periods
#define PERIOD_RXDATA_FAILURE 10      // 10ms failsafe check
#define PERIOD_RXDATA_RECOVERY 100    // 100ms minimum recovery

// Failsafe timing
#define MILLIS_PER_TENTH_SECOND 100
#define MILLIS_PER_SECOND 1000
#define GPS_TIMEOUT_MS 2500           // GPS lost timeout

// Boot grace period
#define BOOT_GRACE_TIME_MS 5000       // 5 seconds
```

## DShot Constants

```c
#define DSHOT_DISARM_COMMAND 0
#define DSHOT_MIN_THROTTLE 48         // DShot minimum value
#define DSHOT_MAX_THROTTLE 2047       // DShot maximum value
#define DSHOT_RANGE (DSHOT_MAX_THROTTLE - DSHOT_MIN_THROTTLE)

// Special commands (0-47)
#define DSHOT_CMD_MOTOR_STOP 0
#define DSHOT_CMD_BEEP1 1
#define DSHOT_CMD_BEEP2 2
#define DSHOT_CMD_BEEP3 3
#define DSHOT_CMD_BEEP4 4
#define DSHOT_CMD_BEEP5 5
#define DSHOT_CMD_ESC_INFO 6
#define DSHOT_CMD_SPIN_DIRECTION_1 7
#define DSHOT_CMD_SPIN_DIRECTION_2 8
#define DSHOT_CMD_3D_MODE_OFF 9
#define DSHOT_CMD_3D_MODE_ON 10
#define DSHOT_CMD_SETTINGS_REQUEST 11
#define DSHOT_CMD_SAVE_SETTINGS 12
#define DSHOT_CMD_SPIN_DIRECTION_NORMAL 20
#define DSHOT_CMD_SPIN_DIRECTION_REVERSED 21
#define DSHOT_CMD_LED0_ON 22
#define DSHOT_CMD_LED1_ON 23
#define DSHOT_CMD_LED2_ON 24
#define DSHOT_CMD_LED3_ON 25
#define DSHOT_CMD_LED0_OFF 26
#define DSHOT_CMD_LED1_OFF 27
#define DSHOT_CMD_LED2_OFF 28
#define DSHOT_CMD_LED3_OFF 29
#define DSHOT_CMD_AUDIO_STREAM_MODE_ON 30
#define DSHOT_CMD_SILENT_MODE_ON 31
#define DSHOT_CMD_MAX 47
```

## Recommended Filter Settings

### 5-inch Quad (Standard)
```
gyro_lpf1_dyn_min_hz = 250
gyro_lpf1_dyn_max_hz = 500
gyro_lpf2_static_hz = 500
dterm_lpf1_dyn_min_hz = 75
dterm_lpf1_dyn_max_hz = 150
dterm_lpf2_static_hz = 150
```

### 7-inch Quad (Long Range)
```
gyro_lpf1_dyn_min_hz = 200
gyro_lpf1_dyn_max_hz = 400
gyro_lpf2_static_hz = 400
dterm_lpf1_dyn_min_hz = 60
dterm_lpf1_dyn_max_hz = 120
dterm_lpf2_static_hz = 120
```

### Whoop/Micro (3-inch and below)
```
gyro_lpf1_dyn_min_hz = 300
gyro_lpf1_dyn_max_hz = 600
gyro_lpf2_static_hz = 600
dterm_lpf1_dyn_min_hz = 100
dterm_lpf1_dyn_max_hz = 200
dterm_lpf2_static_hz = 200
```

## Physical Constants

```c
#define G_ACCELERATION 9.80665f      // Gravity (m/s^2)

// Conversions
#define RAD (M_PIf / 180.0f)         // Degrees to radians
#define DEGREES_TO_RADIANS(degrees) ((degrees) * RAD)
#define RADIANS_TO_DEGREES(radians) ((radians) / RAD)
#define DECIDEGREES_TO_RADIANS(decidegrees) ((decidegrees) / 10.0f * RAD)
```

## PID Controller Constants

```c
// I-term limits
#define ITERM_LIMIT 400              // I-term accumulation limit
#define ITERM_WINDUP 80              // Windup percentage

// D-term
#define D_LPF_RAW_SCALE 25           // D-term debug scaling
#define D_LPF_PRE_TPA_SCALE 10       // Pre-TPA D debug scaling

// Crash recovery delay
#define CRASH_RECOVERY_DETECTION_DELAY_US 1000000  // 1 second
```

## Loop Time Constants

```c
#define TASK_GYRO_LOOPTIME 125       // 8kHz (125us)
#define TASK_PID_LOOPTIME 125        // 8kHz
#define TASK_ATTITUDE_LOOPTIME 1000  // 1kHz
#define TASK_RX_LOOPTIME 1000        // 1kHz (or faster)
#define TASK_BATTERY_LOOPTIME 1000   // 1kHz
```
