# Betaflight PID Controller Algorithm

## Overview

Betaflight uses a 2DOF (2 Degrees of Freedom) PID controller based on a reference design. The controller runs at the PID loop frequency (typically 8kHz on modern F4/F7/H7 flight controllers).

## PID Structure

Each axis (Roll, Pitch, Yaw) has independent PID values:
- **P** (Proportional): Responds to immediate error
- **I** (Integral): Accumulates error over time to eliminate steady-state drift
- **D** (Derivative): Responds to rate of change to dampen oscillations
- **F** (Feedforward): Predictive control based on setpoint changes
- **S** (S-term, Wings only): Setpoint-based feedforward for wings

## Scaling Factors

The PID values in the configurator are scaled internally:
```c
#define PTERM_SCALE 0.032029f    // P-term scaling
#define ITERM_SCALE 0.244381f    // I-term scaling  
#define DTERM_SCALE 0.000529f    // D-term scaling
#define FEEDFORWARD_SCALE 0.013754f  // Feedforward scaling
```

## Default PID Values (Multirotor)

```c
#define PID_ROLL_DEFAULT  { 45, 80, 30, 120, 0 }   // P, I, D, F, S
#define PID_PITCH_DEFAULT { 47, 84, 34, 125, 0 }
#define PID_YAW_DEFAULT   { 45, 80,  0, 120, 0 }
```

## PID Controller Flow

### 1. Setpoint Processing
```c
float currentPidSetpoint = getSetpointRate(axis);

// Apply acceleration limiting if configured
if (pidRuntime.maxVelocity[axis]) {
    currentPidSetpoint = accelerationLimit(axis, currentPidSetpoint);
}
```

### 2. Level Mode Processing (when enabled)
For Angle/Horizon modes, the setpoint is modified based on aircraft attitude:
```c
// Angle mode: target angle based on stick position
float angleTarget = angleLimit * currentPidSetpoint * maxSetpointRateInv;
float errorAngle = angleTarget - currentAngle;
float angleRate = errorAngle * pidRuntime.angleGain;
currentPidSetpoint = angleRate;
```

### 3. Error Calculation
```c
float gyroRate = gyro.gyroADCf[axis];        // Current gyro reading (deg/sec)
float errorRate = currentPidSetpoint - gyroRate;  // r - y (error)
```

### 4. P-term Calculation
```c
pidData[axis].P = pidRuntime.pidCoefficient[axis].Kp * errorRate * getTpaFactor(pidProfile, axis, TERM_P);

// Yaw P-term has optional lowpass filtering
if (axis == FD_YAW) {
    pidData[axis].P = pidRuntime.ptermYawLowpassApplyFn((filter_t *) &pidRuntime.ptermYawLowpass, pidData[axis].P);
}
```

### 5. I-term Calculation
```c
float Ki = pidRuntime.pidCoefficient[axis].Ki;
float itermErrorRate = errorRate;

// Apply I-term relax to prevent windup during stick movements
applyItermRelax(axis, previousIterm, gyroRate, &itermErrorRate, &currentPidSetpoint);

// Calculate I-term change
float iTermChange = (Ki + pidRuntime.itermAccelerator) * pidRuntime.dT * itermErrorRate;

// Apply I-term windup limits
pidData[axis].I = constrainf(previousIterm + iTermChange, -itermLimit, itermLimit);
```

### 6. D-term Calculation

The D-term uses the gyro rate derivative (not setpoint derivative by default):
```c
// Get filtered gyro rate for D-term
float gyroRateDterm = gyro.gyroADCf[axis];
gyroRateDterm = pidRuntime.dtermNotchApplyFn(...);     // Notch filter
gyroRateDterm = pidRuntime.dtermLowpassApplyFn(...);   // Lowpass 1
gyroRateDterm = pidRuntime.dtermLowpass2ApplyFn(...);  // Lowpass 2

// Calculate D-term as rate of change of gyro
const float delta = - (gyroRateDterm - previousGyroRateDterm[axis]) * pidRuntime.pidFrequency;
float preTpaD = pidRuntime.pidCoefficient[axis].Kd * delta;

// Apply D-max if enabled (boosts D based on activity)
preTpaD *= dMaxMultiplier;

// Apply TPA (Throttle PID Attenuation)
pidData[axis].D = preTpaD * getTpaFactor(pidProfile, axis, TERM_D);
```

## D-term Filtering

D-term has three stages of filtering to reduce noise:

1. **Notch Filter** (optional): Removes specific frequency interference
2. **Lowpass Filter 1** (dynamic or static): Primary noise reduction
3. **Lowpass Filter 2** (static): Secondary noise reduction

### Default Filter Settings
```c
#define DTERM_LPF1_DYN_MIN_HZ_DEFAULT 75   // Dynamic LPF min
#define DTERM_LPF1_DYN_MAX_HZ_DEFAULT 150  // Dynamic LPF max  
#define DTERM_LPF2_HZ_DEFAULT 150          // Static LPF 2
```

## I-term Relax

Prevents I-term windup during fast stick movements:
```c
const float setpointLpf = pt1FilterApply(&pidRuntime.windupLpf[axis], *currentPidSetpoint);
const float setpointHpf = fabsf(*currentPidSetpoint - setpointLpf);
const float itermRelaxFactor = MAX(0, 1 - setpointHpf / ITERM_RELAX_SETPOINT_THRESHOLD);

// Apply to error rate
*itermErrorRate *= itermRelaxFactor;
```

## Feedforward (F-term)

Feedforward predicts the required response based on setpoint changes:
```c
// Get feedforward from RC smoothing
pidSetpointDelta = getFeedforward(axis);

// Apply feedforward gain
pidData[axis].F = feedforwardGain * pidSetpointDelta;
```

Feedforward options:
- **Averaging**: 2-point, 3-point, or 4-point averaging
- **Smoothing**: Lowpass filter on feedforward steps
- **Boost**: Adds setpoint acceleration to feedforward
- **Jitter attenuation**: Reduces feedforward on small RC steps

## TPA (Throttle PID Attenuation)

TPA reduces PID gains at high throttle to prevent oscillations:
```c
float tpaFactor = getTpaFactorClassic(tpaArgument);
// Returns 1.0 at low throttle, decreasing to (1 - tpa_rate/100) at full throttle

// Applied to P and D terms (configurable)
pidData[axis].P *= tpaFactor;  // If TPA_MODE_PD
pidData[axis].D *= tpaFactor;  // Always applied to D
```

Default TPA settings:
- TPA Rate: 65% reduction at full throttle
- TPA Breakpoint: 1350 (throttle value where reduction starts)
- TPA Low Rate: 20% reduction at zero throttle (optional)

## Anti-Gravity

Boosts I-term (and optionally P-term) during throttle changes to maintain attitude:
```c
// Calculate throttle derivative
float throttleDerivative = fabsf(throttle - previousThrottle) * pidRuntime.pidFrequency;
throttleDerivative = pt2FilterApply(&pidRuntime.antiGravityLpf, throttleDerivative);

// Apply to I-term accelerator
pidRuntime.itermAccelerator = throttleDerivative * ANTIGRAVITY_KI;

// Add to I-term calculation
float iTermChange = (Ki + pidRuntime.itermAccelerator) * pidRuntime.dT * itermErrorRate;
```

## PID Sum Calculation

Final PID sum for each axis:
```c
const float pidSum = pidData[axis].P + pidData[axis].I + pidData[axis].D + pidData[axis].F + pidData[axis].S;

// Apply limits
pidData[axis].Sum = constrainf(pidSum, -pidSumLimit, pidSumLimit);
```

Default limits:
- Roll/Pitch: ±500
- Yaw: ±400

## Special Features

### Crash Recovery
When enabled, detects crashes via D-term spikes and gyro rate anomalies, then:
1. Resets I-term
2. Attempts to level the aircraft using angle mode logic
3. Can optionally disarm on crash detection

### Yaw Spin Recovery
Detects excessive yaw spin (above 1950 deg/sec default) and zeros PID outputs on roll/pitch to aid recovery.

### Launch Control
Limits PIDs during launch to prevent destabilization:
- Pitch-only mode: Only pitch P/I active
- Full mode: All axes active with yaw I-term limits

## Key Constants

```c
#define PIDSUM_LIMIT                500     // Roll/Pitch output limit
#define PIDSUM_LIMIT_YAW            400     // Yaw output limit
#define ITERM_RELAX_SETPOINT_THRESHOLD 40.0f  // I-term relax threshold
#define ITERM_RELAX_CUTOFF_DEFAULT  15      // Default I-term relax cutoff
```
