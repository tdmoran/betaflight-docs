# Betaflight Source Code Analysis Summary

## Overview

This documentation provides a comprehensive analysis of Betaflight's key flight control algorithms extracted from the source code at `https://github.com/betaflight/betaflight`. This reference is designed to help developers understand the internal logic for diagnostic tools and flight analysis applications.

## Files in this Reference

| File | Description |
|------|-------------|
| `pid-algorithm.md` | Complete PID controller implementation including P/I/D/F calculations, filtering, and advanced features |
| `arming-checks.md` | All arming disable flags, safety checks, and arming logic flow |
| `failsafe.md` | Failsafe state machine, stages, timing, and recovery procedures |
| `sensors.md` | Gyro/ACC calibration, sensor validation, and IMU fusion |
| `mixer.md` | Motor mixing algorithms, crash flip, dynamic idle, and throttle handling |
| `gps.md` | GPS integration, UBLOX protocol, and navigation state machine |
| `ERROR_CODES.md` | Complete reference of arming disable flags and their bit positions |
| `USEFUL_CONSTANTS.md` | Default values, scaling factors, and recommended settings |

## Key Algorithms Summary

### 1. PID Controller

The Betaflight PID controller uses a 2DOF (2 Degrees of Freedom) design with these components:

```
PID Sum = P*error + I*∫error + D*d(gyro)/dt + F*setpoint_delta + S*setpoint
```

**Key Features:**
- **P-term**: Direct error response with TPA attenuation
- **I-term**: Accumulated error with windup protection and relax during stick movements
- **D-term**: Gyro derivative (not setpoint derivative) with multi-stage filtering
- **F-term**: Feedforward based on setpoint changes for predictive control
- **S-term**: Setpoint feedforward for wings (fixed-wing aircraft)

**D-term Filtering Chain:**
1. Notch filter (optional) - removes specific interference
2. Lowpass 1 (dynamic or static) - primary noise reduction
3. Lowpass 2 (static) - secondary smoothing

**Advanced Features:**
- I-term Relax: Suppresses I-term during fast stick movements
- Anti-Gravity: Boosts I-term during throttle changes
- TPA (Throttle PID Attenuation): Reduces P/D at high throttle
- D-Max: Dynamically boosts D-term based on activity
- Crash Recovery: Detects crashes and attempts recovery

### 2. Arming System

Multi-layered safety system with 29 different disable flags:

**Critical Checks (must pass):**
- Gyro present and calibrated
- Valid receiver signal
- Throttle at minimum
- Aircraft relatively level (<25° default)
- Not already armed

**Secondary Checks:**
- Boot grace period expired
- CLI/CMS not active
- CPU load acceptable
- Required sensors calibrated

**Arming Methods:**
- Stick arming: YAW_RIGHT + THROTTLE_LOW
- Switch arming: Configured AUX channel
- Pre-arm: Secondary safety switch

### 3. Failsafe System

Two-stage failsafe with configurable responses:

**Stage 1 (Signal Loss Detection):**
- Triggers after 1.5s default (configurable)
- Allows immediate recovery if signal returns

**Stage 2 (Failsafe Response):**
- DROP: Immediate disarm (default)
- LAND: Controlled descent at set throttle
- GPS_RESCUE: Return to home and land

**Recovery:**
- Switch-induced failsafe: Immediate recovery
- True signal loss: 500ms-1s after signal returns

### 4. Sensor System

**Gyroscope:**
- Supports MPU6000, ICM42688P, BMI270, and many others
- Hardware LPF + 2 software LPF stages
- Overflow detection for ICM gyros
- Yaw spin recovery (>1950°/sec)
- Auto-calibration on first arm (optional)

**Accelerometer:**
- 6-position calibration for zero offsets
- PT2 lowpass filter (default 25Hz)
- Jerk calculation for impact detection
- Inflight calibration option

### 5. Mixer System

Converts PID outputs to motor commands:

```
motor[i] = throttle*mix[i].throttle + roll*mix[i].roll + pitch*mix[i].pitch + yaw*mix[i].yaw
```

**Features:**
- Multiple mixer configurations (QUADX, HEX6, etc.)
- 3D mode (reversible motors)
- Crash Flip (turtle mode)
- Dynamic Idle (minimum motor RPM)
- RPM Limiter
- Thrust linearization

### 6. GPS System

**UBLOX Protocol Support:**
- Automatic baud rate detection (9600-230400)
- Dynamic model configuration (Airborne <1g recommended)
- NAV-PVT message for position/velocity/time
- SBAS support (WAAS, EGNOS)

**Navigation Features:**
- GPS Rescue (return to home)
- Position hold
- Altitude hold
- Distance/direction to home

## Important Constants

### PID Defaults
```c
Roll:  { P:45, I:80, D:30, F:120 }
Pitch: { P:47, I:84, D:34, F:125 }
Yaw:   { P:45, I:80, D:0,  F:120 }
```

### Filter Defaults
```c
Gyro LPF1: 250-500Hz dynamic
Gyro LPF2: 500Hz static
D-term LPF1: 75-150Hz dynamic
D-term LPF2: 150Hz static
```

### Safety Limits
```c
PID Sum Limit: ±500 (Roll/Pitch), ±400 (Yaw)
Crash Detection: D>50, Gyro>400°/sec
Small Angle: 25° max for arming
Boot Grace: 5 seconds
```

## Error Code Reference

Arming disable flags use a 29-bit bitmask:

```c
// Most common flags:
0x00000001  NOGYRO      - Gyro not detected
0x00000004  RXLOSS      - No receiver signal
0x00000080  THROTTLE    - Throttle not low
0x00000100  ANGLE       - Aircraft tilted
0x00001000  CALIB       - Calibration in progress
0x00002000  CLI         - CLI is active
```

See `ERROR_CODES.md` for complete reference.

## Scaling Factors

Internal PID scaling (configurator values are pre-scaled):

```c
P-term: × 0.032029
I-term: × 0.244381
D-term: × 0.000529
F-term: × 0.013754
```

Example: Configurator P=45 → Internal = 45 × 0.032029 = 1.441

## Common Issues & Solutions

### High Oscillations
- **Cause**: P/D too high or filters too high
- **Solution**: Lower D-term, increase filtering, check for mechanical vibrations

### Drift in Angle Mode
- **Cause**: I-term too low or accelerometer not calibrated
- **Solution**: Increase I-term, calibrate ACC, check for vibration

### Yaw Twitch
- **Cause**: Yaw D-term on quads without prop wash
- **Solution**: Set Yaw D=0 (default)

### Hot Motors
- **Cause**: P/D too high or filters too low
- **Solution**: Reduce D-term, increase D-term filtering

### Unresponsive in Angle Mode
- **Cause**: Angle P too low or ACC filtering too high
- **Solution**: Increase Angle P, check ACC LPF

## Development Notes

### Key Source Files
```
src/main/flight/pid.c              - PID controller
src/main/flight/mixer.c            - Motor mixer
src/main/flight/failsafe.c         - Failsafe logic
src/main/fc/rc_controls.c          - Arming logic
src/main/fc/runtime_config.c       - Arming flags
src/main/sensors/gyro.c            - Gyro handling
src/main/sensors/acceleration.c    - ACC handling
src/main/io/gps.c                  - GPS integration
```

### Debugging
- Use `DEBUG_MODE` to capture internal values
- Blackbox logging for flight analysis
- CLI `status` command for arming flags

### Build Configuration
Key defines for feature selection:
```c
USE_GPS              - GPS support
USE_GPS_RESCUE       - GPS rescue mode
USE_MAG              - Magnetometer support
USE_BARO             - Barometer support
USE_DSHOT            - DShot protocol
USE_RPM_FILTER       - RPM-based notch filter
USE_DYN_NOTCH        - Dynamic notch filter
```

## References

- **Betaflight GitHub**: https://github.com/betaflight/betaflight
- **Betaflight Wiki**: https://github.com/betaflight/betaflight/wiki
- **Configurator**: https://github.com/betaflight/betaflight-configurator
- **Blackbox Tools**: https://github.com/betaflight/blackbox-tools

## License

Betaflight is released under the GNU General Public License v3. This documentation is derived from the open source codebase and follows the same license terms.

## Version Info

This analysis is based on Betaflight firmware source code as of the clone date. For the most up-to-date information, always refer to the official repository.

---

*Generated for DroneDiagnostics application development*
