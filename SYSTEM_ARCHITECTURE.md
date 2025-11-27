# Tremor Suppression Glove - System Architecture

## System States

The device operates in three states:

### 1. **STATE_BOOT** (Initialization Phase)
- Configures I2C bus
- Tests sensors (MPU6050 × 2)
- Tests motor drivers (L293DN)
- Tests encoder connections (M0, M1)
- Initializes PID controllers
- Connects to WiFi
- Starts web server
- Creates FreeRTOS tasks
- **Duration:** ~5 seconds

### 2. **STATE_CALIBRATING** (Baseline Collection)
- Collects sensor data for 5 seconds (configurable: `CALIBRATION_TIME_MS`)
- Measures baseline RMS acceleration for both sensors
- Patient must **keep device still and relaxed**
- Calculates:
  - `rmsBaseline[0]` - Sensor 1 baseline
  - `rmsBaseline[1]` - Sensor 2 baseline
  - `rmsMax[0/1]` - 150% of baseline (sensitivity threshold)
- **Auto-transition to STATE_READY after calibration timeout**

### 3. **STATE_READY** (Active Tremor Suppression)
- Monitors sensor data continuously
- Detects tremor when RMS exceeds baseline × 1.2 (20% threshold)
- Maps tremor intensity to motor RPM:
  - **Detected tremor** → Motors activate at 100 RPM minimum
  - **Higher tremor intensity** → Motors scale up to 2000 RPM max
  - **No tremor** → Motors stop
- Motors actively suppress tremor by applying counteracting force

---

## Task Architecture

All tasks run on Core 1 of ESP32-S3 (dual-core system):

### **SensorTask** (Priority: 3, 4KB stack)
- **Frequency:** 250 Hz (one sample every 4ms)
- Reads from both MPU6050 sensors
- Fills circular sensor buffers
- Detects I2C errors and reinitializes if needed
- **Period:** 10ms

### **DSPTask** (Priority: 3, 12KB stack)
- **Frequency:** 5 Hz
- Processes 256-sample blocks
- **Calibration Mode:**
  - Collects RMS measurements
  - Accumulates baseline data
  - Auto-transitions to READY state
- **Normal Mode:**
  - Applies 3-12 Hz bandpass filter (high-pass 3Hz + low-pass 12Hz)
  - Computes FFT to find dominant frequency
  - Analyzes tremor characteristics
  - Stores results in `tremorResults[2]`
- **Period:** 200ms

### **MotorTask** (Priority: 2, 4KB stack)
- **Frequency:** 20 Hz
- Reads encoder counts and computes motor RPM
- PID control loop:
  - Error = desired RPM - measured RPM
  - Output scaled to PWM duty (0-255)
- **TEST_MODE:** Forces 500 RPM (for hardware testing)
- **NORMAL_MODE:** Uses tremor detection above baseline
- Manages both motors independently
- **Period:** 50ms

### **WebTask** (Priority: 1, 4KB stack)
- **Frequency:** 5 Hz
- Sends JSON telemetry via WebSocket to all connected clients
- Includes:
  - System state, uptime
  - Health status (I2C, sensors, motors)
  - Sensor data (RMS, frequency, tremor flag, confidence)
  - Motor RPM and command values
  - Calibration status and baseline values
- **Period:** 200ms

---

## Signal Processing Pipeline

### Input: Raw Acceleration Data
- 2 × MPU6050 sensors
- Measurement range: ±4g
- Sampling rate: 250 Hz
- 256-sample blocks = 1.024 second windows

### Stage 1: Temporal Filtering
- **High-Pass Filter (3 Hz):** Removes low-frequency noise and gravity
- **Low-Pass Filter (12 Hz):** Removes measurement noise
- **Implementation:** 2nd-order Biquad IIR filters

### Stage 2: FFT Analysis
- Window function: Hann window (reduces spectral leakage)
- Resolution: ~0.98 Hz per bin at 250 Hz sampling
- Frequency range: 3-12 Hz (physiological tremor range)

### Stage 3: Feature Extraction
- **dominantFreq:** Frequency with highest magnitude (3-12 Hz)
- **amplitude:** Peak magnitude at dominant frequency
- **rms:** RMS of filtered signal
- **consistency:** Ratio of fundamental to harmonics
- **confidence:** Score combining amplitude, frequency, and consistency

### Stage 4: Tremor Classification
```
isTremor = (rms > RMS_THRESHOLD) AND (3 Hz ≤ freq ≤ 12 Hz)
confidence = 0.4 × ampScore + 0.4 × consistencyScore + 0.2 × rmsScore
tremor_detected = confidence > 0.4
```

---

## Motor Control Strategy

### Baseline-Relative Detection
- During **CALIBRATION:** Records patient's normal tremor at rest
- During **READY:** Triggers motor only when tremor **exceeds baseline**
- Provides **personalized calibration** per patient

### RPM Mapping
```
IF tremor_detected AND rms > baseline × 1.2 THEN:
  excessRMS = rms - baseline
  desiredRPM = clipd(excessRMS × 200.0, 100.0, 2000.0)
  
  Apply PID: output = Kp×error + Ki×∫error + Kd×d(error)/dt
  PWM_duty = output mapped to 0-255
ELSE:
  desiredRPM = 0.0  (motors stop)
```

### PID Parameters
- **Kp = 1.2:** Proportional gain (response speed)
- **Ki = 0.02:** Integral gain (steady-state error)
- **Kd = 0.0:** Derivative gain (disabled)
- **Integral windup protection:** Limits error accumulation

---

## Web Dashboard

### Real-Time Features
- **System State Indicator:** Boot → Calibrating → Ready (color-coded)
- **Uptime Display:** MM:SS format
- **System Health Panel:** I2C, MPU1/2, Motors status
- **Sensor Panels:** 
  - RMS amplitude with progress bar
  - Dominant frequency in Hz
  - Tremor detection status
  - Confidence percentage
- **Motor Control Panel:**
  - Individual RPM readouts
  - Visual RPM progress bars (0-2000 scale)
- **Calibration Panel:**
  - Calibration status (Pending/Complete)
  - Baseline RMS values for both sensors

### WebSocket Protocol
- **Endpoint:** `ws://device-ip/ws`
- **Update Rate:** 5 Hz (200ms intervals)
- **Data Format:** JSON with nested objects
- **Auto-reconnect:** Client reconnects on disconnect

---

## Hardware Interfaces

### I2C Bus
- **Pins:** SDA=D5 (GPIO5), SCL=D6 (GPIO6)
- **Clock:** 400 kHz
- **Devices:**
  - MPU6050 @ 0x68 (Sensor 1)
  - MPU6050 @ 0x69 (Sensor 2, with AD0=HIGH)

### Motor Control (L293DN Dual Driver)
- **Motor 0:**
  - Enable: D7 (PWM 20kHz, 8-bit)
  - Direction: D8 (IN1), D9 (IN2)
  - Encoder: D2 (Phase A), D3 (Phase B) with pullups
  
- **Motor 1:**
  - Enable: D10 (PWM 20kHz, 8-bit)
  - Direction: Shares D7 (IN3), D10 (IN4)
  - Encoder: D0 (Phase A), D1 (Phase B) with pullups
  - **Note:** D1 may have connection issues (requires 4.7kΩ pullup check)

### Encoder Feedback
- **Type:** Quadrature encoders on N20 motors
- **PPR:** 7 pulses per revolution (configurable)
- **Resolution:** 7×4 = 28 edges per revolution
- **RPM Calculation:** Counted every 50ms

---

## Configuration Parameters

```cpp
#define SAMPLES 256              // FFT size (1.024s window @ 250Hz)
#define SAMPLE_RATE 250          // Sampling rate in Hz
#define ENCODER_PPR 7            // Encoder pulses per revolution
#define DEBUG_ENABLED 1          // Serial debug output
#define MOTOR_TEST_MODE 0        // 0=tremor mode, 1=constant 500 RPM
#define CALIBRATION_TIME_MS 5000 // Calibration duration (5 seconds)

// Tremor Detection Thresholds
const double RMS_THRESHOLD = 0.5;     // Base threshold
const double TREMOR_THRESHOLD_FACTOR = 1.2;  // 20% above baseline

// Motor Control
const double MAX_RPM = 2000.0;
const double MIN_RPM = 100.0;
const double RPM_SCALE = 200.0;  // excessRMS → RPM multiplier
```

---

## Tuning Guide

### Sensitivity (Change in Boot Task)
- **More sensitive:** Reduce baseline threshold from 1.2 to 1.1
- **Less sensitive:** Increase from 1.2 to 1.3

### Motor Response
- Increase `Kp` (1.2 → 2.0) for faster response
- Increase `Ki` for steady-state accuracy
- Increase `Kd` for damping (if oscillatory)

### Calibration Time
- **Default:** 5 seconds (reasonable for rest tremor)
- **Longer:** 10 seconds for variable baseline
- **Shorter:** 3 seconds for quick deployment

---

## Performance Metrics

| Metric | Value |
|--------|-------|
| Sensor Sample Rate | 250 Hz |
| FFT Block Rate | 5 Hz |
| Motor Control Rate | 20 Hz |
| Telemetry Rate | 5 Hz |
| Boot Time | ~5-7 seconds |
| Calibration Time | ~5 seconds (configurable) |
| System Ready | ~10-12 seconds |
| Typical Motor Response | 500-2000 RPM in <100ms |
| Power Consumption | ~500mW (all systems active) |

---

## Troubleshooting

### Motors Not Running
1. Check if system is in STATE_READY (not BOOT or CALIBRATING)
2. Verify tremor is above baseline threshold
3. Check encoder connections for proper pullups
4. See boot status report for motor driver status

### Calibration Not Working
1. Verify STATE_CALIBRATING message on serial
2. Keep device still during calibration
3. Check baseline RMS values are reasonable (>0.1)
4. Extend CALIBRATION_TIME_MS if baselines unstable

### Weak Tremor Suppression
1. Increase motor Kp gain for faster response
2. Check if baseline was too high (reduce TREMOR_THRESHOLD_FACTOR)
3. Verify motor RPM is reaching expected values
4. Check mechanical coupling between motor and load

---

## Safety Notes

⚠️ **Before first use:**
- Verify all connections (I2C, motors, encoders)
- Run boot sequence and check status report
- Perform 5-second calibration with device resting
- Confirm motors spin in expected direction
- Test at low tremor intensity before patient use
