# Betaflight GPS Integration

## Overview

Betaflight supports various GPS modules for position hold, return to home (GPS Rescue), and telemetry. The GPS module is primarily used for aircraft positioning and navigation features.

## GPS Hardware Support

### Supported GPS Protocols

Located in `src/main/io/gps.c`:

1. **UBLOX** (Recommended) - Primary protocol for modern GPS modules
2. **NMEA** - Standard text protocol
3. **MSP** - Multiwii Serial Protocol (GPS via MSP)
4. **VIRTUAL** - Simulated GPS for testing

### Supported GPS Modules

- UBLOX NEO-M8N, M9N, M10
- UBLOX NEO-6M, NEO-7M (legacy)
- Generic NMEA modules

## GPS Configuration

```c
typedef struct gpsConfig_s {
    uint8_t provider;           // GPS protocol (GPS_UBLOX, GPS_NMEA, etc.)
    uint8_t sbasMode;           // SBAS mode (EGNOS, WAAS, etc.)
    uint8_t autoConfig;         // Auto-configure GPS module
    uint8_t autoBaud;           // Auto-detect baud rate
    uint8_t gps_ublox_utc_standard;  // UTC standard for UBLOX
} gpsConfig_t;
```

## GPS Data Structure

```c
typedef struct gpsSolutionData_s {
    gpsSolutionFlags_e fixType;     // Fix type (None, 2D, 3D)
    uint8_t numSat;                 // Number of satellites
    float dop;                      // Dilution of precision
    float hdop;                     // Horizontal DOP
    float speed3d;                  // 3D speed (cm/s)
    uint16_t groundSpeed;           // Ground speed (cm/s)
    uint16_t groundCourse;          // Ground course (degrees * 10)
    float velNED[3];                // Velocity North/East/Down (cm/s)
    int32_t ewgs84;                 // Altitude WGS84 (cm)
    int32_t amsl;                   // Altitude above mean sea level (cm)
    uint32_t time;                  // GPS time of week
    uint16_t year;                  // UTC year
    uint8_t month, day, hour, min, sec;  // UTC date/time
} gpsSolutionData_t;
```

## GPS States

```c
typedef enum {
    GPS_STATE_UNKNOWN = 0,      // Initial state
    GPS_STATE_DETECT_BAUD,      // Detecting baud rate
    GPS_STATE_DETECT_BAUD_MAYBE_SWITCHED,  // Intermediate state
    GPS_STATE_CONFIGURATION,    // Configuring GPS module
    GPS_STATE_RECEIVING_DATA,   // Normal operation
    GPS_STATE_LOST_COMMUNICATION // Lost GPS signal
} gpsState_e;
```

## UBLOX Configuration States

```c
typedef enum {
    UBLOX_DETECT_UNIT = 0,      // Detect GPS module version
    UBLOX_SLOW_NAV_RATE,        // Set slow nav rate during config
    UBLOX_MSG_DISABLE_NMEA,     // Disable NMEA messages
    UBLOX_MSG_VGS,              // Configure VGS message
    UBLOX_MSG_GSV,              // Configure GSV message
    UBLOX_MSG_GLL,              // Configure GLL message
    UBLOX_MSG_GGA,              // Configure GGA message
    UBLOX_MSG_GSA,              // Configure GSA message
    UBLOX_MSG_RMC,              // Configure RMC message
    UBLOX_ACQUIRE_MODEL,        // Set dynamic model
    UBLOX_SET_SBAS,             // Configure SBAS
    UBLOX_SET_PMS,              // Set power mode
    UBLOX_MSG_NAV_PVT,          // Enable NAV-PVT message
    UBLOX_MSG_SOL,              // Enable NAV-SOL message
    UBLOX_MSG_POSLLH,           // Enable NAV-POSLLH message
    UBLOX_MSG_STATUS,           // Enable NAV-STATUS message
    UBLOX_MSG_VELNED,           // Enable NAV-VELNED message
    UBLOX_MSG_DOP,              // Enable NAV-DOP message
    UBLOX_SAT_INFO,             // Enable NAV-SAT message
    UBLOX_SET_NAV_RATE,         // Set navigation rate
    UBLOX_MSG_CFG_GNSS,         // Configure GNSS systems
    UBLOX_CONFIG_COMPLETE       // Configuration finished
} ubloxStatePosition_e;
```

## GPS Initialization

```c
void gpsInit(void) {
    // Initialize GPS data structure
    gpsDataIntervalSeconds = 0.1f;
    gpsData.timeouts = 0;
    gpsData.updateRateHz = 10;
    
    // Set initial state
    gpsSetState(GPS_STATE_UNKNOWN);
    
    // For MSP or VIRTUAL providers, skip serial init
    if (gpsConfig()->provider == GPS_MSP || gpsConfig()->provider == GPS_VIRTUAL) {
        gpsSetState(GPS_STATE_INITIALIZED);
        return;
    }
    
    // Find GPS serial port configuration
    const serialPortConfig_t *gpsPortConfig = findSerialPortConfig(FUNCTION_GPS);
    if (!gpsPortConfig) {
        return;
    }
    
    // Open serial port
    gpsPort = openSerialPort(
        gpsPortConfig->identifier,
        FUNCTION_GPS,
        NULL, NULL,
        baudRates[gpsInitData[gpsData.userBaudRateIndex].baudrateIndex],
        MODE_RXTX,
        SERIAL_NOT_INVERTED
    );
    
    if (gpsPort) {
        gpsSetState(GPS_STATE_DETECT_BAUD);
    }
}
```

## Baud Rate Detection

UBLOX GPS tries multiple baud rates:

```c
static const gpsInitData_t gpsInitData[] = {
    { BAUD_230400, "$PUBX,41,1,0003,0001,230400,0*1C\r\n" },
    { BAUD_115200, "$PUBX,41,1,0003,0001,115200,0*1E\r\n" },
    { BAUD_57600,  "$PUBX,41,1,0003,0001,57600,0*2D\r\n" },
    { BAUD_38400,  "$PUBX,41,1,0003,0001,38400,0*26\r\n" },
    { BAUD_19200,  "$PUBX,41,1,0003,0001,19200,0*23\r\n" },
    { BAUD_9600,   "$PUBX,41,1,0003,0001,9600,0*16\r\n" }
};
```

## UBLOX Protocol

### UBX Message Structure

```c
typedef struct ubxHeader_s {
    uint8_t preamble1;      // 0xB5
    uint8_t preamble2;      // 0x62
    uint8_t msg_class;      // Message class (NAV, CFG, ACK, etc.)
    uint8_t msg_id;         // Message ID
    uint16_t length;        // Payload length
} ubxHeader_t;

// Message Classes
#define CLASS_NAV 0x01      // Navigation results
#define CLASS_ACK 0x05      // Acknowledgements
#define CLASS_CFG 0x06      // Configuration
#define CLASS_MON 0x0a      // Monitoring
```

### Key UBLOX Messages

```c
// Navigation Messages (Class 0x01)
#define MSG_NAV_POSLLH 0x02     // Position (Lat/Long/Height)
#define MSG_NAV_STATUS 0x03     // Receiver status
#define MSG_NAV_DOP 0x04        // Dilution of precision
#define MSG_NAV_SOL 0x06        // Navigation solution
#define MSG_NAV_PVT 0x07        // Position, velocity, time
#define MSG_NAV_VELNED 0x12     // Velocity in NED frame
#define MSG_NAV_SAT 0x35        // Satellite information

// Configuration Messages (Class 0x06)
#define MSG_CFG_MSG 0x01        // Message rate configuration
#define MSG_CFG_RATE 0x08       // Navigation rate
#define MSG_CFG_NAV_SETTINGS 0x24   // Navigation settings
#define MSG_CFG_GNSS 0x3E       // GNSS system configuration
#define MSG_CFG_PMS 0x86        // Power management
```

## GPS Update State Machine

```c
void gpsUpdate(timeUs_t currentTimeUs) {
    // Read incoming data
    while (serialRxBytesWaiting(gpsPort)) {
        uint8_t c = serialRead(gpsPort);
        
        switch (gpsData.state) {
            case GPS_STATE_DETECT_BAUD:
                // Try different baud rates
                if (gpsNewFrameUBLOX(c)) {
                    // Valid frame received at this baud
                    gpsSetState(GPS_STATE_CONFIGURATION);
                }
                break;
                
            case GPS_STATE_CONFIGURATION:
                // Configure GPS module
                gpsConfigure();
                break;
                
            case GPS_STATE_RECEIVING_DATA:
                // Normal operation
                gpsNewFrameUBLOX(c);
                
                // Check for timeout
                if (millis() - gpsData.lastNavMessage > GPS_TIMEOUT_MS) {
                    gpsData.timeouts++;
                    gpsSetState(GPS_STATE_LOST_COMMUNICATION);
                }
                break;
                
            case GPS_STATE_LOST_COMMUNICATION:
                // Attempt to recover
                gpsSetState(GPS_STATE_DETECT_BAUD);
                break;
        }
    }
}
```

## GPS Configuration (UBLOX)

### Dynamic Model

```c
void ubloxSendNAV5Message(uint8_t model) {
    ubxMessage_t tx_buffer;
    
    if (gpsData.ubloxM9orAbove) {
        // M9/M10 use VALSET
        uint8_t payload[4];
        payload[0] = (model == 0 ? 0 : model + 1);
        size_t offset = ubloxValSet(&tx_buffer, CFG_NAVSPG_DYNMODEL, payload, UBX_VAL_LAYER_RAM);
        
        // Set UTC standard
        payload[0] = ubloxUTCStandardConfig_int[gpsConfig()->gps_ublox_utc_standard];
        offset += ubloxAddValSet(&tx_buffer, CFG_NAVSPG_UTCSTANDARD, payload, offset);
        
        ubloxSendConfigMessage(&tx_buffer, MSG_CFG_VALSET, offsetof(ubxCfgValSet_t, cfgData) + offset, true);
    } else {
        // M8 and below use NAV5
        tx_buffer.payload.cfg_nav5.mask = 0xFFFF;
        tx_buffer.payload.cfg_nav5.dynModel = model == 0 ? 0 : model + 1;
        tx_buffer.payload.cfg_nav5.fixMode = 3;  // Auto 2D/3D
        tx_buffer.payload.cfg_nav5.minElev = 5;  // Minimum 5 degrees elevation
        tx_buffer.payload.cfg_nav5.pDOP = 250;   // Position DOP mask
        tx_buffer.payload.cfg_nav5.tDOP = 250;   // Time DOP mask
        tx_buffer.payload.cfg_nav5.pAcc = 100;   // Position accuracy mask
        tx_buffer.payload.cfg_nav5.tAcc = 300;   // Time accuracy mask
        
        ubloxSendConfigMessage(&tx_buffer, MSG_CFG_NAV_SETTINGS, sizeof(ubxCfgNav5_t), false);
    }
}
```

### Dynamic Models

- **0**: Portable (default)
- **2**: Stationary
- **3**: Pedestrian
- **4**: Automotive
- **5**: Sea
- **6**: Airborne <1g (recommended for multirotors)
- **7**: Airborne <2g
- **8**: Airborne <4g

### Navigation Rate

```c
void ubloxSetNavRate(uint16_t rateMs) {
    ubxMessage_t tx_buffer;
    tx_buffer.payload.cfg_rate.measRate = rateMs;    // Measurement rate (ms)
    tx_buffer.payload.cfg_rate.navRate = 1;          // Navigation rate (cycles)
    tx_buffer.payload.cfg_rate.timeRef = 0;          // UTC time
    
    ubloxSendConfigMessage(&tx_buffer, MSG_CFG_RATE, sizeof(ubxCfgRate_t), false);
}
```

## GPS Data Processing

```c
static bool gpsNewFrameUBLOX(uint8_t data) {
    switch (_msg_state) {
        case UBLOX_MSG_PREAMBLE1:
            if (PREAMBLE1 == data) {
                _msg_state = UBLOX_MSG_PREAMBLE2;
            }
            break;
            
        case UBLOX_MSG_PREAMBLE2:
            _msg_state = (PREAMBLE2 == data) ? UBLOX_MSG_CLASS : UBLOX_MSG_PREAMBLE1;
            break;
            
        case UBLOX_MSG_CLASS:
            // Process message class
            break;
            
        case UBLOX_MSG_PAYLOAD:
            // Accumulate payload
            break;
            
        case UBLOX_MSG_CHECKSUM:
            // Verify checksum
            if (checksum_valid) {
                gpsProcessMessage();
            }
            break;
    }
}
```

## GPS Rescue Integration

GPS Rescue uses GPS data for return-to-home:

```c
#ifdef USE_GPS_RESCUE
void gpsRescueUpdate(void) {
    // Get current position from GPS
    int32_t currentLat = gpsSol.llh.lat;
    int32_t currentLon = gpsSol.llh.lon;
    
    // Calculate distance and bearing to home
    GPS_distanceToHome = calculateDistanceToHome(currentLat, currentLon);
    GPS_directionToHome = calculateBearingToHome(currentLat, currentLon);
    
    // Calculate rescue setpoints
    gpsRescueAngle[FD_ROLL] = calculateRollAngleToHome();
    gpsRescueAngle[FD_PITCH] = calculatePitchAngleForSpeed();
}
#endif
```

## GPS Fix Types

```c
typedef enum {
    GPS_NO_FIX = 0,         // No fix
    GPS_FIX_2D = 1,         // 2D fix (latitude, longitude)
    GPS_FIX_3D = 2          // 3D fix (latitude, longitude, altitude)
} gpsFixType_e;
```

## State Flags

```c
typedef enum {
    GPS_FIX_HOME   = (1 << 0),   // Home position set
    GPS_FIX        = (1 << 1),   // GPS has valid fix
    GPS_FIX_EVER   = (1 << 2),   // GPS had fix at some point
} stateFlags_t;
```

## GPS Global Variables

```c
// GPS solution data
gpsSolutionData_t gpsSol;

// Home position
gpsLocation_t GPS_home_llh;

// Navigation data
uint16_t GPS_distanceToHome;        // Distance to home in meters
int16_t GPS_directionToHome;        // Direction to home in degrees * 10
uint32_t GPS_distanceFlownInCm;     // Distance flown since armed

// Satellite info
uint8_t GPS_numCh;                  // Number of channels
GPS_svinfo_t GPS_svinfo[GPS_SV_MAXSATS_M8N];  // Satellite info

// Update flag
uint8_t GPS_update;                 // Toggle flag for new position
```

## Timeout Handling

```c
#define GPS_TIMEOUT_MS 2500         // Max time between GPS updates

void gpsCheckForTimeout(void) {
    if (millis() - gpsData.lastNavMessage > GPS_TIMEOUT_MS) {
        // GPS communication lost
        sensorsClear(SENSOR_GPS);
        gpsData.timeouts++;
        gpsSetState(GPS_STATE_LOST_COMMUNICATION);
    }
}
```

## CLI Configuration

```
# GPS settings
gps_provider = UBLOX              # GPS protocol
gps_sbas_mode = AUTO              # SBAS mode
gps_auto_config = ON              # Auto-configure GPS
gps_auto_baud = ON                # Auto-detect baud rate
gps_ublox_utc_standard = AUTO     # UTC standard

# GPS rescue (if compiled with USE_GPS_RESCUE)
gps_rescue_angle = 32             # Rescue lean angle
gps_rescue_initial_alt = 50       # Initial climb altitude (m)
gps_rescue_descent_dist = 200     # Start descent at this distance (m)
gps_rescue_ground_speed = 2000    # Ground speed target (cm/s)
gps_rescue_throttle_p = 150       # Throttle PID
gps_rescue_throttle_i = 20
gps_rescue_throttle_d = 50
```

## GPS Version Detection

```c
struct ubloxVersion_s ubloxVersionMap[] = {
    [UBX_VERSION_UNDEF] = { ~0, "UNKNOWN" },
    [UBX_VERSION_M5] = { 0x00040005, "M5" },
    [UBX_VERSION_M6] = { 0x00040007, "M6" },
    [UBX_VERSION_M7] = { 0x00070000, "M7" },
    [UBX_VERSION_M8] = { 0x00080000, "M8" },
    [UBX_VERSION_M9] = { 0x00190000, "M9" },
    [UBX_VERSION_M10] = { 0x000A0000, "M10" },
};
```

## Key Timing Constants

```c
#define GPS_TIMEOUT_MS 2500                 // Max time between nav solutions
#define UBLOX_ACK_TIMEOUT_MS 150            // ACK/NAK timeout
#define GPS_CONFIG_BAUD_CHANGE_INTERVAL 330 // Baud test interval (ms)
#define GPS_CONFIG_CHANGE_INTERVAL 110      // Config step interval (ms)
#define GPS_RECV_TIME_MAX 25                // Max receive processing time (us)
```
