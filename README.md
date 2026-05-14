# USB-OTG Hazard Detection System

A real-time hazard detection system using an **ESP32-S3** microcontroller with camera and IMU sensors, connected via **USB CDC** to a **Mac** running Python-based YOLO26 object detection with CoreML acceleration.

**No WiFi. No BLE. No networking. Pure USB.**

```
┌──────────────────────┐     USB-C CDC     ┌──────────────────────┐
│     ESP32-S3         │ ◄──────────────►  │     Mac Server       │
│  ┌─────────────────┐ │   JPEG frames     │  ┌────────────────┐  │
│  │  OV3660 Camera  │ │   IMU data ──►    │  │ YOLO26 (CoreML)│  │
│  │  MPU6050 IMU    │ │   ◄── Alerts      │  │ Hazard Rules   │  │
│  │  Buzzer + Motor │ │                   │  │ Dashboard      │  │
│  └─────────────────┘ │                   │  └────────────────┘  │
└──────────────────────┘                   └──────────────────────┘
```

## Architecture

### Binary Packet Protocol

All communication uses a shared binary protocol over USB CDC:

| Field      | Size         | Description                              |
|------------|--------------|------------------------------------------|
| Start      | 1 byte       | `0xAA`                                   |
| Type       | 1 byte       | `0x01` JPEG, `0x02` IMU, `0x03` Alert   |
| Length      | 4 bytes (LE) | Payload length                           |
| Payload    | N bytes      | Message data                             |
| CRC8       | 1 byte       | Poly 0x07, init 0x00 over TYPE+LEN+DATA  |

### Message Types

- **0x01 JPEG_FRAME** (ESP32 → Mac): Raw JPEG bytes (QVGA 320×240)
- **0x02 IMU_DATA** (ESP32 → Mac): 12 bytes — accel XYZ + gyro XYZ (int16 LE)
- **0x03 ALERT** (Mac → ESP32): 3 bytes — severity, confidence, label_id

### Severity Levels

| Byte | Level    | Buzzer Pattern                      | Vibration |
|------|----------|-------------------------------------|-----------|
| 0x00 | CLEAR    | Silence                             | Off       |
| 0x01 | LOW      | 1 beep 100ms @1kHz                  | None      |
| 0x02 | MED      | 2 beeps 150ms @1.5kHz               | 300ms     |
| 0x03 | HIGH     | 3 fast beeps 100ms @2kHz            | 500ms     |
| 0x04 | CRITICAL | Continuous 500Hz                    | Continuous|

### Hazard Labels (20 items)

| ID | Label       | Severity | ID | Label      | Severity |
|----|-------------|----------|----|------------|----------|
| 0  | knife       | CRITICAL | 10 | syringe    | HIGH     |
| 1  | fire        | CRITICAL | 11 | bat        | MED      |
| 2  | car         | HIGH     | 12 | axe        | CRITICAL |
| 3  | person      | LOW      | 13 | bottle     | —        |
| 4  | scissors    | MED      | 14 | skateboard | LOW      |
| 5  | dog         | LOW      | 15 | backpack   | —        |
| 6  | truck       | HIGH     | 16 | cell phone | —        |
| 7  | motorcycle  | HIGH     | 17 | laptop     | —        |
| 8  | bicycle     | LOW      | 18 | umbrella   | —        |
| 9  | gun         | CRITICAL | 19 | book       | —        |

## Hardware

| Component            | Interface           | Notes                    |
|----------------------|---------------------|--------------------------|
| ESP32-S3-WROOM-N16R8 | —                  | 16MB flash, 8MB PSRAM    |
| OV3660 Camera        | DVP parallel + I²C  | QVGA JPEG @ ~15fps      |
| MPU6050 IMU          | I²C (addr 0x68)     | Shared bus with camera   |
| Buzzer               | GPIO21 (LEDC PWM)   | 5kHz timer, 10-bit      |
| Vibration Motor      | GPIO47 (N-MOSFET)   | Digital on/off           |
| USB-C                | Native USB CDC      | TinyUSB, 921600 baud     |

## Project Structure

```
├── firmware/                    # ESP-IDF v5.x C firmware
│   ├── CMakeLists.txt
│   ├── sdkconfig.defaults
│   └── main/
│       ├── CMakeLists.txt
│       ├── pins.h              # GPIO pin definitions
│       ├── main.c              # Entry point, task orchestration
│       ├── camera.c/h          # OV3660 DVP camera driver
│       ├── imu.c/h             # MPU6050 I²C driver
│       ├── usb_cdc.c/h         # TinyUSB CDC initialization
│       ├── packet.c/h          # Binary protocol + CRC8
│       ├── actuators.c/h       # Buzzer + vibrator patterns
│       └── alert.c/h           # Alert RX + actuator dispatch
│
├── mac_server/                  # Python 3.11 inference server
│   ├── requirements.txt
│   ├── main.py                 # Asyncio event loop
│   ├── serial_io.py            # Serial reader/writer + auto-reconnect
│   ├── packet.py               # Protocol mirror (Python)
│   ├── detector.py             # YOLO26 CoreML inference
│   ├── hazard_rules.py         # Severity classification
│   └── dashboard.py            # OpenCV display
│
└── README.md
```

## Setup & Installation

### Firmware (ESP32-S3)

**Prerequisites:**
- [ESP-IDF v5.x](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/get-started/index.html)
- USB-C cable with data support (not charge-only)

**Steps:**

```bash
# 1. Install ESP-IDF (follow Espressif docs for your OS)
# https://docs.espressif.com/projects/esp-idf/

# 2. Navigate to firmware directory
cd firmware

# 3. Add the esp32-camera component
idf.py add-dependency "espressif/esp32-camera"

# 4. Set target to ESP32-S3
idf.py set-target esp32s3

# 5. Build
idf.py build

# 6. Flash (hold BOOT button if needed)
idf.py flash

# 7. Monitor logs (optional)
idf.py monitor
```

### Mac Server (Python 3.11)

**Prerequisites:**
- Python 3.11 (3.10–3.13 supported for CoreML export; **not** 3.14+)
- macOS with Apple Silicon or Intel (CoreML works on both)

**Steps:**

```bash
# 1. Create virtual environment with Python 3.11
python3.11 -m venv venv
source venv/bin/activate

# 2. Install dependencies
cd mac_server
pip install -r requirements.txt

# 3. Run the server
python main.py
```

**First run behavior:**
1. `yolo26x.pt` downloads automatically if it is not already cached
2. CoreML export runs once and creates `yolo26x.mlpackage`
3. Subsequent runs load the cached CoreML model instantly
4. Dashboard window opens automatically

**Controls:**
- Press **Q** in the dashboard window to quit cleanly
- **Ctrl+C** also triggers clean shutdown (sends CLEAR alert first)

## FreeRTOS Task Architecture

| Task         | Core | Priority | Stack  | Role                          |
|--------------|------|----------|--------|-------------------------------|
| `cam_task`   | 1    | 5        | 8192 B | Capture JPEG @ ~15fps         |
| `imu_task`   | 0    | 3        | 4096 B | Read MPU6050 @ 50Hz           |
| `usb_tx_task`| 0    | 6        | 4096 B | Drain TX queue → USB CDC      |
| `alert_task` | 0    | 7        | 2048 B | Parse RX alerts → actuators   |

Camera/IMU transport uses **FreeRTOS queues**, while the actuator subsystem keeps a
small internal mutex to arbitrate local tilt warnings versus remote hazard alerts.

## Troubleshooting

### Port not found
- Verify the USB-C cable supports **data** (not charge-only)
- Try a different USB port
- Check `ls /dev/cu.usb*` on Mac to see available ports
- The server auto-detects Espressif VID `0x303A`

### Camera init fails
- Verify DVP pin assignments match `pins.h` exactly
- Check PSRAM is available (N16R8 module has 8MB)
- Ensure XCLK frequency is 20MHz

### CoreML export fails
- Confirm Python version: `python --version` → must be 3.10–3.13
- Python 3.14+ is **not** supported by coremltools
- Try deleting `yolo26x.mlpackage` and re-running

### Serial disconnects frequently
- The server auto-reconnects every 2 seconds
- Check for USB hub issues — connect directly to Mac
- Verify baud rate matches (921600)

### No detections showing
- Ensure adequate lighting for the camera
- YOLO26 confidence threshold is 0.45 (configurable in `detector.py`)
- Check that the camera is outputting valid JPEG (monitor ESP32 logs)

## Design Decisions

- **No WiFi/BLE**: All communication is wired USB CDC for reliability and minimal latency
- **Queue-first IPC**: Camera/IMU data still flows through FreeRTOS queues, while actuators keep a small internal mutex for alert arbitration
- **Non-blocking actuators**: All buzzer/vibrator timing uses `esp_timer` callbacks — never `vTaskDelay`
- **Local tilt warning**: The ESP32 now beeps locally when the MPU6050 detects a strong tilt from horizon or a free-fall-like drop in acceleration
- **Hysteresis alerts**: Alerts only re-sent on severity change, except CRITICAL which re-sends every 500ms
- **Resync-capable parsers**: Both C and Python packet parsers handle byte corruption by scanning for the next `0xAA` start byte
- **CoreML acceleration**: YOLO26 exported to CoreML for optimal inference speed on macOS (Apple Neural Engine on M-series Macs)

## License

This project is provided as-is for educational and prototyping purposes.
