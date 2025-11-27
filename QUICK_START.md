# Tremor Suppression Glove - Quick Start Guide

## System Startup Sequence

### 1. **Boot Phase** (~5-7 seconds)
When powered on, the device initializes:
- ✓ I2C communication bus
- ✓ Dual MPU6050 sensors
- ✓ Motor drivers (L293DN)
- ✓ Encoder modules
- ✓ WiFi connection
- ✓ Web server

**Serial Output:** Watch for "BOOT STATUS REPORT"

### 2. **Calibration Phase** (5 seconds - DEFAULT)
After boot completes, the device enters calibration:

⚠️ **IMPORTANT: Keep the device COMPLETELY STILL during this phase!**

- Device measures patient's baseline tremor (at rest)
- Records baseline RMS for both sensors
- Calculates tremor detection thresholds
- **Do not move your hand/arm**

**Serial Output:** "CALIBRATION PHASE - KEEP DEVICE STILL"

### 3. **Ready Phase** (System operational)
After calibration completes:
- ✓ Motors armed and ready
- ✓ Tremor suppression active
- ✓ Web dashboard available
- Real-time motor control activates

**Serial Output:** "✓ CALIBRATION COMPLETE - SYSTEM READY"

---

## Accessing the Web Dashboard

### Prerequisites
- Device connected to WiFi (SSID: "Sky Net")
- Same network as your computer/phone

### Connection
1. Open browser and go to: `http://<device-ip>`
2. Or use IP shown in boot message: `IP: 192.168.X.X`

### Dashboard Features

#### System State (Top Bar)
- 🟡 **BOOTING:** Hardware initialization
- 🟠 **CALIBRATING:** Collecting baseline data (5 sec)
- 🟢 **READY:** Active tremor suppression

#### System Health
- I2C Bus status
- MPU1 & MPU2 sensor status
- Motor M0 & M1 status

#### Sensor Monitoring
- **RMS Amplitude:** Tremor intensity (m/s²)
- **Dominant Frequency:** Peak tremor frequency (Hz)
- **Tremor Detected:** Yes/No with confidence %
- Progress bars show relative amplitude

#### Motor Control
- **M0 RPM:** Motor 0 speed
- **M1 RPM:** Motor 1 speed
- Both show real-time feedback

#### Calibration Status
- Baseline RMS values for both sensors
- Completion status

---

## Normal Operating Mode

### When Tremor Detected
1. Motor RPM increases proportionally to tremor intensity
2. Minimum activation: 100 RPM (threshold)
3. Maximum output: 2000 RPM (saturation)
4. Response time: <100ms

### When No Tremor
- Motors remain idle (0 RPM)
- Minimal power consumption
- Ready for immediate response

---

## Hardware Configuration

### Sensors
- **Sensor 1 (Upper Arm):** I2C address 0x68
- **Sensor 2 (Forearm):** I2C address 0x69
- Range: ±4g acceleration
- Bandwidth: 21 Hz

### Motors
- **Motor 0:** D7 (EN), D8 (IN1), D9 (IN2)
- **Motor 1:** D10 (EN), shares D7/D10 (IN3/IN4)
- Max speed: ~2000 RPM
- Force output: Tremor counteraction

### Encoders
- **M0 Encoder:** D2 (A), D3 (B) - 7 PPR
- **M1 Encoder:** D0 (A), D1 (B) - 7 PPR
- Feedback resolution: 28 pulses/rev

---

## Troubleshooting

### Motors Not Running After Calibration
**Symptom:** System shows READY but motors don't spin
**Solution:**
1. Move your hand to trigger tremor
2. Ensure tremor amplitude exceeds baseline by 20%
3. Check boot status for motor driver errors
4. Test in TEST_MODE by setting `MOTOR_TEST_MODE 1`

### Calibration Stuck
**Symptom:** Device stays in CALIBRATING state
**Solution:**
1. Wait 5 seconds for auto-timeout
2. Check if device is moving (keep still!)
3. Restart device and recalibrate

### WiFi Not Connecting
**Symptom:** Web dashboard unreachable
**Solution:**
1. Check WiFi SSID: "Sky Net"
2. Check password: "nizam@kollam"
3. Verify network 2.4GHz (not 5GHz)
4. Device works offline (control via serial)

### Weak Tremor Suppression
**Symptom:** Motors activate but tremor continues
**Solution:**
1. Increase `Kp` from 1.2 to 2.0 in code
2. Reduce tremor threshold from 1.2× to 1.1×
3. Verify motor speeds reach 1500+ RPM
4. Check mechanical coupling between motor and glove

---

## Serial Debug Information

### Boot Phase
```
[BOOT] Configuring I2C bus...
[BOOT] Testing I2C bus... (Found device at 0x68, 0x69)
[BOOT] Testing motor driver...
[BOOT] Testing encoder pins...
[BOOT] Initializing sensors...
[BOOT] Creating FreeRTOS tasks...
[BOOT] Setup complete.
```

### Calibration Phase
```
[CALIB] Calibration phase started for 5000 ms
[CALIB] Collecting baseline sensor readings...
[CALIB] Time remaining: 4 seconds...
[CALIB] Calibration complete! Baseline S1: 0.234, S2: 0.189
```

### Ready Phase
```
[READY] Baseline S1: 0.234 m/s² | S2: 0.189 m/s²
[READY] Motors will activate when tremor is detected above baseline.
```

---

## Advanced Configuration

### To Change Calibration Time
Edit in `main.cpp`:
```cpp
#define CALIBRATION_TIME_MS 10000  // 10 seconds instead of 5
```

### To Enable Test Mode (Constant Motor Speed)
Edit in `main.cpp`:
```cpp
#define MOTOR_TEST_MODE 1  // Forces 500 RPM on both motors
```

### To Adjust Tremor Sensitivity
Edit in `MotorTask()` function:
```cpp
double threshold0 = calibrationData.rmsBaseline[0] * 1.1;  // More sensitive
// or
double threshold0 = calibrationData.rmsBaseline[0] * 1.3;  // Less sensitive
```

### To Adjust Motor Response Speed
Edit PID gains in `BootTask()`:
```cpp
pidState[i].kp = 2.0;   // Faster response (default 1.2)
pidState[i].ki = 0.05;  // Better steady-state (default 0.02)
```

---

## Power Management

### Typical Power Consumption
| State | Current | Power |
|-------|---------|-------|
| Boot | 150mA | 0.75W |
| Calibration | 200mA | 1.0W |
| Ready (Idle) | 100mA | 0.5W |
| Ready (Motors Active) | 400mA | 2.0W |

**Note:** Use 5V USB power supply, minimum 1A rating

---

## Performance Targets

- **Tremor Detection:** <200ms latency
- **Motor Response:** <100ms acceleration
- **Suppression Effectiveness:** 40-70% amplitude reduction (typical)
- **System Reliability:** >99% uptime (after warm-up)

---

## Support & Contact

For issues or questions:
1. Check serial debug output for error messages
2. Review SYSTEM_ARCHITECTURE.md for detailed information
3. Verify all hardware connections per schematic
4. Test in TEST_MODE for motor functionality

**Last Updated:** November 27, 2025
**Firmware Version:** Main.cpp (Tremor Suppression v1.0)
