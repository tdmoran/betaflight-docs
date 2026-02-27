# Betaflight Sensor System

## Overview

Betaflight supports multiple sensor types for flight control. The primary sensors are the gyroscope (required) and accelerometer (optional but recommended for self-leveling modes).

## Gyroscope (Gyro)

Located in `src/main/sensors/gyro.c` and `src/main/sensors/gyro_init.c`

### Gyro Hardware Support

Supported gyro sensors:
- **MPU6050** (I2C)
- **MPU6000** (SPI) - Industry standard, very common
- **MPU6500/MPU9250** (SPI/I2C)
- **ICM20601, ICM20602, ICM20608, ICM20689** (SPI)
- **ICM42605, ICM42688P** (SPI) - Modern high-performance gyros
- **ICM45686** (SPI) - Latest generation
- **BMI160, BMI270** (SPI/I2C)
- **LSM6DSO, LSM6DSV16X** (SPI)

### Gyro Configuration

```c
typedef struct gyroConfig_s {
    uint8_t gyroCalibrationDuration;        // Calibration time (0.01s units, default 125 = 1.25s)
    uint8_t gyroMovementCalibrationThreshold;  // Movement threshold during cal (default 48)
    uint8_t gyro_hardware_lpf;              // Hardware LPF setting
    uint8_t gyro_lpf1_type;                 // LPF1 filter type (PT1/BIQUAD/PT2/PT3)
    uint16_t gyro_lpf1_static_hz;           // LPF1 cutoff frequency
    uint8_t gyro_lpf2_type;                 // LPF2 filter type
    uint16_t gyro_lpf2_static_hz;           // LPF2 cutoff frequency
    uint16_t gyro_soft_notch_hz_1;          // Notch 1 center frequency
    uint16_t gyro_soft_notch_cutoff_1;      // Notch 1 cutoff width
    uint16_t gyro_soft_notch_hz_2;          // Notch 2 center frequency
    uint16_t gyro_soft_notch_cutoff_2;      // Notch 2 cutoff width
    uint8_t checkOverflow;                  // Overflow checking mode
    int16_t gyro_offset_yaw;                // Yaw offset trim
    uint8_t yaw_spin_recovery;              // Yaw spin recovery mode
    uint16_t yaw_spin_threshold;            // Yaw spin threshold (dps)
    uint16_t gyro_lpf1_dyn_min_hz;          // Dynamic LPF min
    uint16_t gyro_lpf1_dyn_max_hz;          // Dynamic LPF max
    uint8_t gyro_lpf1_dyn_expo;             // Dynamic LPF curve
    uint8_t gyro_filter_debug_axis;         // Debug axis
    bool simplified_gyro_filter;            // Simplified tuning enabled
    uint8_t simplified_gyro_filter_multiplier;  // Simplified filter multiplier
    uint8_t gyro_enabled_bitmask;           // Enabled gyro bitmask
} gyroConfig_t;
```

### Default Gyro Settings

```c
.gyroCalibrationDuration = 125;        // 1.25 seconds
.gyroMovementCalibrationThreshold = 48;
.gyro_hardware_lpf = GYRO_HARDWARE_LPF_NORMAL;
.gyro_lpf1_type = FILTER_PT1;
.gyro_lpf1_static_hz = GYRO_LPF1_DYN_MIN_HZ_DEFAULT;  // 250Hz
.gyro_lpf2_type = FILTER_PT1;
.gyro_lpf2_static_hz = GYRO_LPF2_HZ_DEFAULT;          // 500Hz
.gyro_high_fsr = false;
.gyro_soft_notch_hz_1 = 0;             // Disabled
.gyro_soft_notch_cutoff_1 = 0;
.gyro_soft_notch_hz_2 = 0;             // Disabled
.gyro_soft_notch_cutoff_2 = 0;
.checkOverflow = GYRO_OVERFLOW_CHECK_ALL_AXES;
.gyro_offset_yaw = 0;
.yaw_spin_recovery = YAW_SPIN_RECOVERY_AUTO;
.yaw_spin_threshold = 1950;            // 1950 deg/sec
.gyro_lpf1_dyn_min_hz = GYRO_LPF1_DYN_MIN_HZ_DEFAULT;  // 250Hz
.gyro_lpf1_dyn_max_hz = GYRO_LPF1_DYN_MAX_HZ_DEFAULT;  // 500Hz
.gyro_lpf1_dyn_expo = 5;
```

### Gyro Calibration

Gyro calibration calculates the zero offset for each axis:

```c
void performGyroCalibration(gyroSensor_t *gyroSensor, uint8_t gyroMovementCalibrationThreshold) {
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        // Reset sum at start
        if (isOnFirstGyroCalibrationCycle(&gyroSensor->calibration)) {
            gyroSensor->calibration.sum[axis] = 0.0f;
            devClear(&gyroSensor->calibration.var[axis]);
            gyroSensor->gyroDev.gyroZero[axis] = 0.0f;
        }
        
        // Accumulate readings
        gyroSensor->calibration.sum[axis] += gyroSensor->gyroDev.gyroADCRaw[axis];
        devPush(&gyroSensor->calibration.var[axis], gyroSensor->gyroDev.gyroADCRaw[axis]);
        
        // Calculate zero on final cycle
        if (isOnFinalGyroCalibrationCycle(&gyroSensor->calibration)) {
            const float stddev = devStandardDeviation(&gyroSensor->calibration.var[axis]);
            
            // Check if model was moved during calibration
            if (gyroMovementCalibrationThreshold && stddev > gyroMovementCalibrationThreshold) {
                // Restart calibration
                gyroSetCalibrationCycles(gyroSensor);
            } else {
                // Store calculated zero
                gyroSensor->gyroDev.gyroZero[axis] = gyroSensor->calibration.sum[axis] / gyroCalculateCalibratingCycles();
                if (axis == Z) {
                    gyroSensor->gyroDev.gyroZero[axis] -= ((float)gyroConfig()->gyro_offset_yaw / 100);
                }
            }
        }
    }
}
```

Calibration process:
1. Collect gyro readings for 1.25 seconds (default)
2. Calculate mean (zero offset) for each axis
3. Check standard deviation - if too high, restart (quad moved)
4. Store zero offsets in `gyroZero`

### Gyro Overflow Detection

Prevents Yaw Spin To The Moon (YSTTM) on ICM gyros:

```c
#define GYRO_OVERFLOW_TRIGGER_THRESHOLD 31980  // 97.5% full scale
#define GYRO_OVERFLOW_RESET_THRESHOLD 30340    // 92.5% full scale

void checkForOverflow(timeUs_t currentTimeUs) {
    const float gyroOverflowTriggerRate = GYRO_OVERFLOW_TRIGGER_THRESHOLD * gyro.scale;
    
    if (fabsf(gyro.gyroADCf[X]) > gyroOverflowTriggerRate ||
        fabsf(gyro.gyroADCf[Y]) > gyroOverflowTriggerRate ||
        fabsf(gyro.gyroADCf[Z]) > gyroOverflowTriggerRate) {
        overflowDetected = true;
    }
}
```

When overflow detected:
- PIDs are zeroed
- Aircraft effectively has no gyro control
- Recovers when gyro values return to normal for 50ms

### Yaw Spin Recovery

Detects and handles excessive yaw rotation:

```c
void checkForYawSpin(timeUs_t currentTimeUs) {
    // Yaw spin threshold default: 1950 dps
    if (abs((int)gyro.gyroADCf[Z]) > yawSpinRecoveryThreshold) {
        yawSpinDetected = true;
        yawSpinTimeUs = currentTimeUs;
    }
}
```

When yaw spin detected:
- Zeros PID outputs on roll and pitch axes
- Keeps yaw P active to correct spin
- Disables I-term accumulation

## Accelerometer (ACC)

Located in `src/main/sensors/acceleration.c` and `src/main/sensors/acceleration_init.c`

### ACC Hardware Support

- **MPU6050**
- **MPU6000**
- **MPU6500/MPU9250**
- **ICM20601, ICM20602, ICM20608**
- **ICM42605, ICM42688P**
- **ICM45686**
- **BMI160, BMI270**
- **LSM6DSO, LSM6DSV16X**

### ACC Configuration

```c
typedef struct accelerometerConfig_s {
    uint16_t acc_lpf_hz;                    // Accelerometer LPF (default 25Hz)
    uint8_t acc_hardware;                   // Hardware type
    bool acc_high_fsr;                      // High full-scale range
    flightDynamicsTrims_t accZero;          // Calibration zero offsets
    rollAndPitchTrims_t accelerometerTrims; // Roll/pitch trims
} accelerometerConfig_t;
```

### ACC Calibration

Two types of calibration:

#### 1. Normal Calibration (6-point)
Collects readings in 6 orientations to determine zero offsets and scale factors.

```c
#define CALIBRATING_ACC_CYCLES 400

void performAccelerometerCalibration(flightDynamicsTrims_t *accelerometerTrims) {
    // Accumulate readings at each orientation
    // Calculate zero offsets
    // Store in accelerometerConfig()->accZero
}
```

Calibration positions:
1. Level (Z down)
2. Inverted (Z up)
3. Nose down (X down)
4. Nose up (X up)
5. Left side down (Y down)
6. Right side down (Y up)

#### 2. Inflight Calibration
Continuously adjusts trims during flight:
```c
void performInflightAccelerationCalibration(flightDynamicsTrims_t *accelerometerTrims) {
    // Uses GPS velocity and attitude to estimate level
    // Slowly adjusts accZero
}
```

### ACC Processing

```c
void accUpdate(timeUs_t currentTimeUs) {
    // Read raw ADC values
    if (!acc.dev.readFn(&acc.dev)) {
        return;
    }
    
    // Copy to working buffer
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        acc.accADC.v[axis] = acc.dev.ADCRaw[axis];
    }
    
    // Apply board alignment
    alignAccelerometer();
    
    // Apply calibration
    calibrateAccelerometer();
    
    // Apply trims
    applyAccelerationTrims(accelerationRuntime.accelerationTrims);
    
    // Post-processing (LPF, jerk calculation)
    postProcessAccelerometer();
}
```

### ACC Filtering

```c
void postProcessAccelerometer(void) {
    for (unsigned axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        // Apply anti-alias filter
        if (accelerationRuntime.accLpfCutHz) {
            acc.accADC.v[axis] = pt2FilterApply(&accelerationRuntime.accFilter[axis], acc.accADC.v[axis]);
        }
        
        // Calculate jerk (derivative of acceleration)
        acc.jerk.v[axis] = (acc.accADC.v[axis] - accAdcPrev.v[axis]) * acc.sampleRateHz;
        accAdcPrev.v[axis] = acc.accADC.v[axis];
    }
    
    // Calculate magnitudes
    acc.accMagnitude = vector3Norm(&acc.accADC) * acc.dev.acc_1G_rec;
    acc.jerkMagnitude = vector3Norm(&acc.jerk) * acc.dev.acc_1G_rec;
}
```

### Sensor Health Checks

#### Gyro Health
```c
bool gyroIsCalibrationComplete(void) {
    for (int i = 0; i < GYRO_COUNT; i++) {
        if (gyro.gyroEnabledBitmask & GYRO_MASK(i)) {
            if (!isGyroSensorCalibrationComplete(&gyro.gyroSensor[i])) {
                return false;  // Calibration still in progress
            }
        }
    }
    return true;
}
```

#### ACC Health
```c
bool accIsCalibrationComplete(void) {
    return accelerometerConfig()->accZero.values.calibrationCompleted;
}
```

## Barometer (BARO)

Optional sensor for altitude hold (when compiled with `USE_BARO`).

### Supported Hardware
- BMP280
- MS5611
- DPS310
- LPS25H
- QMP6988
- BME280

### Usage
- Altitude hold mode (`ALT_HOLD_MODE`)
- Variometer (telemetry)

## Magnetometer (MAG)

Optional sensor for heading hold (when compiled with `USE_MAG`).

### Supported Hardware
- HMC5883
- QMC5883
- AK8975
- AK8963
- IST8310
- LIS3MDL
- MMC5883

### Usage
- Heading hold (`MAG_MODE`)
- GPS rescue orientation

## Rangefinder

Optional for altitude above ground (when compiled with `USE_RANGEFINDER`).

### Usage
- Altitude hold with ground reference
- Landing detection

## Sensor Fusion (IMU)

Located in `src/main/flight/imu.c`

The IMU combines gyro and accelerometer data to estimate attitude:

```c
void imuUpdateAttitude(timeUs_t currentTimeUs) {
    // Get gyro rates (deg/sec)
    float gyroRateX = gyro.gyroADCf[X];
    float gyroRateY = gyro.gyroADCf[Y];
    float gyroRateZ = gyro.gyroADCf[Z];
    
    // Apply complementary filter
    // Gyro for fast response, ACC for long-term stability
    const float gyroWeight = 0.98f;
    const float accWeight = 0.02f;
    
    // Calculate attitude from gyro
    attitude.values.roll += gyroRateX * dt;
    attitude.values.pitch += gyroRateY * dt;
    attitude.values.yaw += gyroRateZ * dt;
    
    // Apply ACC correction (if ACC available)
    if (sensors(SENSOR_ACC)) {
        float accRoll = atan2f(acc.accADC.y, acc.accADC.z) * RAD;
        float accPitch = atan2f(-acc.accADC.x, sqrtf(acc.accADC.y * acc.accADC.y + acc.accADC.z * acc.accADC.z)) * RAD;
        
        attitude.values.roll = attitude.values.roll * gyroWeight + accRoll * accWeight;
        attitude.values.pitch = attitude.values.pitch * gyroWeight + accPitch * accWeight;
    }
}
```

## Sensor Status Flags

```c
// Enabled sensors bitmask
extern uint32_t enabledSensors;

#define SENSOR_GYRO (1 << 0)
#define SENSOR_ACC (1 << 1)
#define SENSOR_BARO (1 << 2)
#define SENSOR_MAG (1 << 3)
#define SENSOR_SONAR (1 << 4)
#define SENSOR_GPS (1 << 5)
#define SENSOR_RANGEFINDER (1 << 6)

bool sensors(uint32_t mask) {
    return enabledSensors & mask;
}

void sensorsSet(uint32_t mask);
void sensorsClear(uint32_t mask);
```

## CLI Commands

```
# Gyro calibration
gyro_cal_on_first_arm = OFF    # Calibrate gyro on first arm

# ACC calibration (6-position)
acc_calibration = 0,0,0,0      # X,Y,Z,scale

# Align sensors
align_gyro = DEFAULT           # Gyro alignment
align_acc = DEFAULT            # ACC alignment

# Gyro filters
gyro_lpf1_static_hz = 250      # Static LPF1
gyro_lpf2_static_hz = 500      # Static LPF2
gyro_lpf1_dyn_min_hz = 250     # Dynamic min
gyro_lpf1_dyn_max_hz = 500     # Dynamic max

# ACC filter
acc_lpf_hz = 25                # ACC lowpass

# Small angle limit
small_angle = 25               # Max angle for arming (degrees)
```
