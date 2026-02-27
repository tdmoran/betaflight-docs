# Betaflight Mixer System

## Overview

The mixer in Betaflight converts PID outputs into motor commands. It handles various configurations including different motor layouts, 3D mode, crash flip, and dynamic idle.

## Motor Layouts

Betaflight supports multiple motor mixer configurations defined in `src/main/flight/mixer_init.c`:

### Multirotor Mixers

```c
// Quad X (most common)
static const motorMixer_t mixerQuadX[] = {
    { 1.0f, -1.0f,  1.0f, -1.0f },  // REAR_R (motor 4)
    { 1.0f, -1.0f, -1.0f,  1.0f },  // FRONT_R (motor 2)
    { 1.0f,  1.0f,  1.0f,  1.0f },  // REAR_L (motor 3)
    { 1.0f,  1.0f, -1.0f, -1.0f },  // FRONT_L (motor 1)
};
// Format: { Throttle, Roll, Pitch, Yaw }
```

Standard layouts:
- **QUADX**: Standard X configuration
- **QUADP**: + configuration  
- **TRI**: Tricopter
- **HEX6/HEX6X**: Hexacopter
- **OCTOX8/OCTOFLATP/OCTOFLATX**: Octocopter
- **Y4/Y6**: Y configurations
- **Vtail4**: V-tail quad

### Motor Mixer Structure

```c
typedef struct motorMixer_s {
    float throttle;     // Throttle mixing weight
    float roll;         // Roll mixing weight
    float pitch;        // Pitch mixing weight
    float yaw;          // Yaw mixing weight
} motorMixer_t;
```

## Main Mixer Function

Located in `src/main/flight/mixer.c`:

### Throttle Calculation

```c
static void calculateThrottleAndCurrentMotorEndpoints(timeUs_t currentTimeUs) {
    if (mixerRuntime.feature3dEnabled) {
        // 3D mode throttle handling
        // Center stick = zero throttle, below = reverse, above = forward
    } else {
        // Normal mode
        throttle = rcCommand[THROTTLE] - PWM_RANGE_MIN + throttleAngleCorrection;
        currentThrottleInputRange = PWM_RANGE;
        
        // Apply dynamic idle if enabled
        #ifdef USE_DYN_IDLE
        if (mixerRuntime.dynIdleMinRps > 0.0f) {
            // Calculate minimum motor speed
            float minRps = getMinMotorFrequencyHz();
            float rpsError = mixerRuntime.dynIdleMinRps - minRps;
            
            // PID controller for idle speed
            float dynIdleP = rpsError * mixerRuntime.dynIdlePGain;
            mixerRuntime.dynIdleI += rpsError * mixerRuntime.dynIdleIGain;
            float dynIdleD = (mixerRuntime.prevMinRps - minRps) * mixerRuntime.dynIdleDGain;
            
            motorRangeMinIncrease = constrainf(dynIdleP + mixerRuntime.dynIdleI + dynIdleD, 0.0f, maxIncrease);
        }
        #endif
        
        // Normalize throttle 0-1
        throttle = constrainf(throttle / currentThrottleInputRange, 0.0f, 1.0f);
    }
}
```

### Motor Mixing

```c
static void applyMixToMotors(const float motorMix[MAX_SUPPORTED_MOTORS], motorMixer_t *activeMixer) {
    for (int i = 0; i < mixerRuntime.motorCount; i++) {
        // Mix throttle + PID outputs
        float motorOutput = motorOutputMixSign * motorMix[i] + throttle * activeMixer[i].throttle;
        
        // Apply thrust linearization if enabled
        #ifdef USE_THRUST_LINEARIZATION
        motorOutput = pidApplyThrustLinearization(motorOutput);
        #endif
        
        // Convert to motor range
        motorOutput = motorOutputMin + motorOutputRange * motorOutput;
        
        // Constrain to safe limits
        if (failsafeIsActive()) {
            motorOutput = constrainf(motorOutput, mixerRuntime.disarmMotorOutput, motorRangeMax);
        } else {
            motorOutput = constrainf(motorOutput, motorRangeMin, motorRangeMax);
        }
        
        motor[i] = motorOutput;
    }
    
    // When disarmed, use disarmed motor values
    if (!ARMING_FLAG(ARMED)) {
        for (int i = 0; i < mixerRuntime.motorCount; i++) {
            motor[i] = motor_disarmed[i];
        }
    }
}
```

## PID to Motor Mixing

```c
void mixTable(timeUs_t currentTimeUs) {
    // Calculate motor mix from PID outputs
    float motorMix[MAX_SUPPORTED_MOTORS];
    
    for (int i = 0; i < mixerRuntime.motorCount; i++) {
        float mix = activeMixer[i].throttle * throttle;
        
        // Add PID contributions
        mix += activeMixer[i].roll * pidData[FD_ROLL].Sum;
        mix += activeMixer[i].pitch * pidData[FD_PITCH].Sum;
        mix += activeMixer[i].yaw * pidData[FD_YAW].Sum;
        
        motorMix[i] = mix;
    }
    
    // Normalize motor mix range
    motorMixRange = 0.0f;
    for (int i = 0; i < mixerRuntime.motorCount; i++) {
        motorMixRange = fmaxf(motorMixRange, fabsf(motorMix[i]));
    }
    
    // Apply motor mix normalization if needed
    if (motorMixRange > 1.0f) {
        for (int i = 0; i < mixerRuntime.motorCount; i++) {
            motorMix[i] /= motorMixRange;
        }
    }
    
    // Apply to motors
    applyMixToMotors(motorMix, activeMixer);
}
```

## Throttle Angle Correction

Compensates for throttle loss when tilted:

```c
// Calculate throttle angle correction
cosTiltAngle = getCosTiltAngle();  // cos(tilt angle), 1.0 when level

if (cosTiltAngle < 1.0f) {
    // Increase throttle to maintain altitude when tilted
    throttleAngleCorrection = (1.0f / cosTiltAngle - 1.0f) * throttleAngleCorrectionScale;
}
```

## 3D Mode

Allows motors to spin in reverse:

```c
if (mixerRuntime.feature3dEnabled) {
    if (rcCommand[THROTTLE] <= rcCommand3dDeadBandLow) {
        // INVERTED - motors spinning reverse
        motorOutputMixSign = -1;
        motorRangeMin = mixerRuntime.motorOutputLow;
        motorRangeMax = mixerRuntime.deadbandMotor3dLow;
    } else if (rcCommand[THROTTLE] >= rcCommand3dDeadBandHigh) {
        // NORMAL - motors spinning forward
        motorOutputMixSign = 1;
        motorRangeMin = mixerRuntime.deadbandMotor3dHigh;
        motorRangeMax = mixerRuntime.motorOutputHigh;
    } else {
        // DEADBAND - motors stopped
        throttle = 0;
    }
}
```

## Crash Flip (Turtle Mode)

Inverts motors to flip crashed aircraft:

```c
static bool applyCrashFlipModeToMotors(void) {
    // Get stick deflection
    const float stickDeflectionPitchAbs = getRcDeflectionAbs(FD_PITCH);
    const float stickDeflectionRollAbs = getRcDeflectionAbs(FD_ROLL);
    const float stickDeflectionYawAbs = getRcDeflectionAbs(FD_YAW);
    
    // Determine direction
    float signPitch = getRcDeflection(FD_PITCH) < 0 ? 1 : -1;
    float signRoll = getRcDeflection(FD_ROLL) < 0 ? 1 : -1;
    float signYaw = (getRcDeflection(FD_YAW) < 0 ? 1 : -1) * (mixerConfig()->yaw_motors_reversed ? 1 : -1);
    
    // Calculate stick deflection length
    float stickDeflectionLength = sqrtf(sq(stickDeflectionPitchAbs) + sq(stickDeflectionRollAbs));
    
    // Determine dominant axis
    if (stickDeflectionYawAbs > MAX(stickDeflectionPitchAbs, stickDeflectionRollAbs)) {
        // Yaw is dominant
        stickDeflectionLength = stickDeflectionYawAbs;
        signRoll = 0;
        signPitch = 0;
    } else {
        // Pitch/Roll dominant
        signYaw = 0;
    }
    
    // Calculate crashflip power with deadband
    float crashflipPower = stickDeflectionLength > CRASHFLIP_STICK_DEADBAND ? stickDeflectionLength : 0.0f;
    
    // Apply rate and attitude attenuation
    crashflipPower *= crashflipRateAttenuator * crashflipAttitudeAttenuator;
    
    // Apply to motors
    for (int i = 0; i < mixerRuntime.motorCount; ++i) {
        float motorOutputNormalised =
            signPitch * mixerRuntime.currentMixer[i].pitch +
            signRoll * mixerRuntime.currentMixer[i].roll +
            signYaw * mixerRuntime.currentMixer[i].yaw;
        
        if (motorOutputNormalised < 0) {
            motorOutputNormalised = 0;  // Only spin motors in one direction
        }
        
        motorOutputNormalised = MIN(1.0f, crashflipPower * motorOutputNormalised);
        float motorOutput = motorOutputMin + motorOutputNormalised * motorOutputRange;
        
        // Apply deadband - disarm motors below threshold
        motorOutput = (motorOutputNormalised < CRASHFLIP_MOTOR_DEADBAND) ? mixerRuntime.disarmMotorOutput : motorOutput;
        
        motor[i] = motorOutput;
    }
    return true;
}
```

### Crash Flip Attenuation

```c
// Rate attenuation - reduce power as rotation rate increases
const float gyroRate = fmaxf(fabsf(gyro.gyroADCf[FD_ROLL]), fabsf(gyro.gyroADCf[FD_PITCH]));
const float gyroRateChange = fminf(gyroRate / crashflipRateLimit, 1.0f);
crashflipRateAttenuator = gyroRateChange < halfComplete ? 1.0f : (1.0f - gyroRateChange) / halfComplete;

// Attitude attenuation - reduce power as aircraft rotates (requires ACC)
const float tiltAngle = getCosTiltAngle();  // 1 when upright, -1 inverted
const float attitudeChangeNeeded = fmaxf(1.0f - fabsf(tiltAngle - tiltAngleAtStart), 0.0f);
crashflipAttitudeAttenuator = attitudeChangeNeeded > halfComplete ? 1.0f : attitudeChangeNeeded / halfComplete;
```

## Dynamic Idle

Maintains minimum motor RPM to reduce desync risk:

```c
#ifdef USE_DYN_IDLE
if (mixerRuntime.dynIdleMinRps > 0.0f) {
    const float maxIncrease = wasThrottleRaised() ? mixerRuntime.dynIdleMaxIncrease : mixerRuntime.dynIdleStartIncrease;
    
    // Get minimum motor frequency
    float minRps = getMinMotorFrequencyHz();
    
    // Calculate error
    float rpsError = mixerRuntime.dynIdleMinRps - minRps;
    
    // PT1 smoothing for D term
    minRps = mixerRuntime.prevMinRps + mixerRuntime.minRpsDelayK * (minRps - mixerRuntime.prevMinRps);
    
    // PID calculation
    float dynIdleD = (mixerRuntime.prevMinRps - minRps) * mixerRuntime.dynIdleDGain;
    mixerRuntime.prevMinRps = minRps;
    float dynIdleP = rpsError * mixerRuntime.dynIdlePGain;
    rpsError = MAX(-0.1f, rpsError);
    mixerRuntime.dynIdleI += rpsError * mixerRuntime.dynIdleIGain;
    mixerRuntime.dynIdleI = constrainf(mixerRuntime.dynIdleI, 0.0f, maxIncrease);
    
    // Calculate motor range increase
    motorRangeMinIncrease = constrainf((dynIdleP + mixerRuntime.dynIdleI + dynIdleD), 0.0f, maxIncrease);
}
#endif
```

## RPM Limiter

Limits motor RPM for efficiency/noise:

```c
#ifdef USE_RPM_LIMIT
static void applyRpmLimiter(mixerRuntime_t *mixer) {
    const float unsmoothedAverageRpm = getDshotRpmAverage();
    const float averageRpm = pt1FilterApply(&mixer->rpmLimiterAverageRpmFilter, unsmoothedAverageRpm);
    const float error = averageRpm - mixer->rpmLimiterRpmLimit;
    
    // PID control
    const float p = error * mixer->rpmLimiterPGain;
    const float d = (error - prevError) * mixer->rpmLimiterDGain;
    mixer->rpmLimiterI += error * mixer->rpmLimiterIGain;
    mixer->rpmLimiterI = MAX(0.0f, mixer->rpmLimiterI);
    float pidOutput = p + mixer->rpmLimiterI + d;
    
    // Throttle limit learning
    if (error > 0.0f && rcCommand[THROTTLE] < rxConfig()->maxcheck) {
        mixer->rpmLimiterThrottleScale *= 1.0f - 4.8f * pidGetDT();
    } else if (pidOutput < -400.0f * pidGetDT() && throttleAtMax && !motorsSaturated) {
        mixer->rpmLimiterThrottleScale *= 1.0f + 3.2f * pidGetDT();
    }
    
    // Apply limit
    pidOutput = MAX(0.0f, pidOutput);
    throttle = constrainf(throttle - pidOutput, 0.0f, 1.0f);
}
#endif
```

## Motor Output Limits

```c
typedef struct mixerConfig_s {
    uint8_t mixerMode;              // Mixer type (QUADX, etc.)
    bool yaw_motors_reversed;       // Reverse yaw motor direction
    uint8_t crashflip_motor_percent; // Crash flip motor power percentage
    uint8_t crashflip_rate;         // Crash flip rate limit
} mixerConfig_t;
```

### Output Range Constants

```c
#define PWM_RANGE_MIN 1000
#define PWM_RANGE_MAX 2000
#define PWM_RANGE (PWM_RANGE_MAX - PWM_RANGE_MIN)  // 1000

// DShot specific
#define DSHOT_DISARM_COMMAND 0
#define DSHOT_MIN_THROTTLE 48
#define DSHOT_MAX_THROTTLE 2047
```

## Motor Protocols

### DShot

Digital protocol with telemetry support:
```c
#ifdef USE_DSHOT
if (isMotorProtocolDshot()) {
    // DShot 150/300/600/1200/2400/4800
    // Frame: 16 bits (11-bit throttle + telemetry bit + 4-bit CRC)
    motorValue = constrain(motorValue, DSHOT_MIN_THROTTLE, DSHOT_MAX_THROTTLE);
}
#endif
```

### PWM/OneShot

Analog protocols:
```c
// Standard PWM: 1000-2000us pulse width
// OneShot125: 125-250us pulse width
// OneShot42: 42-84us pulse width
// Multishot: 5-25us pulse width
```

### ProShot

4-bit parallel digital protocol.

## Mixer Initialization

```c
void mixerInit(void) {
    // Load mixer configuration
    // Initialize motor outputs
    // Set up protocol-specific settings
    
    // Calculate motor output ranges
    mixerRuntime.motorOutputLow = PWM_RANGE_MIN;
    mixerRuntime.motorOutputHigh = PWM_RANGE_MAX;
    mixerRuntime.disarmMotorOutput = PWM_RANGE_MIN;
    
    // Initialize 3D mode ranges if enabled
    if (mixerRuntime.feature3dEnabled) {
        mixerRuntime.deadbandMotor3dLow = flight3DConfig()->deadband3d_low;
        mixerRuntime.deadbandMotor3dHigh = flight3DConfig()->deadband3d_high;
    }
}
```

## CLI Configuration

```
# Mixer type
mixer = QUADX

# 3D mode settings
3d_deadband_low = 1406
3d_deadband_high = 1514
3d_neutral = 1460

# Crash flip
crashflip_motor_percent = 0    # 0 = full power, >0 = reduced
crashflip_rate = 35           # Rate limit (0 = disabled)

# Dynamic idle
dyn_idle_min_rpm = 0          # Minimum RPM (0 = disabled)
dyn_idle_p_gain = 50
dyn_idle_i_gain = 50
dyn_idle_d_gain = 50
dyn_idle_max_increase = 150   # Max % increase

# Motor protocol
dshot_bidir = OFF             # Bidirectional DShot (RPM telemetry)
motor_pwm_protocol = DSHOT600
```
