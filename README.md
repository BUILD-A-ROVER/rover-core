# Rover Core HAL & Safety Watchdog Daemon

`rover-core` is the hardware abstraction layer (HAL) and real-time safety watchdog running on the Raspberry Pi 4B for the **BUILD-A-ROVER** hands-on robotics workshop.

---

## Hardware Architecture

- **SBC**: Raspberry Pi 4B (4GB / 8GB RAM)
- **Chassis**: 6WD / Differential Drive Chassis with dual DC motor drivers (PWM + Dual Direction Pins)
- **LiDAR**: RPLidar A1M8 connected via USB Serial (`/dev/ttyUSB0` @ 115200 baud)
- **Camera**: USB Camera (`/dev/video0`) serving MJPEG stream on port `8080`
- **Power**: 3S LiPo Battery (11.1V nominal, 10.2V min cut-off threshold)

---

## Directory Layout

```
rover-core/
├── config/
│   ├── pinout_mapping.yaml    # BCM pin mapping for motor PWM/DIR & LEDs
│   └── safety_limits.yaml     # Kinematic bounds & 300ms watchdog timeout
├── drivers/
│   ├── motor_driver.py        # lgpio / gpiozero differential driver
│   ├── lidar_bridge.py        # RPLidar A1M8 360-degree scan thread
│   └── camera_streamer.py     # OpenCV MJPEG HTTP streamer (port 8080)
├── core/
│   ├── chassis_controller.py  # Differential kinematics & speed clamping
│   ├── watchdog.py            # 300 ms heartbeat timeout auto-stop daemon
│   └── ipc_server.py          # JSON protocol TCP server (port 5555) & Unix socket
├── scripts/
│   ├── calibrate_motors.py    # Motor channel trim & polarity tester
│   └── hardware_selftest.py   # Diagnostics & 0.5s spin test script
├── systemd/
│   └── rover-core.service     # Boot service unit file for Raspberry Pi
├── requirements.txt           # Dependency manifest
└── README.md                  # System documentation
```

---

## Configuration & Safety Parameters

- **`config/safety_limits.yaml`**:
  - `max_linear_velocity`: `0.6 m/s`
  - `max_angular_velocity`: `1.2 rad/s`
  - `pwm_frequency_hz`: `1000 Hz`
  - `watchdog_timeout_ms`: `300 ms`
  - `min_voltage`: `10.2 V`

---

## IPC Protocol (Port 5555 / `/tmp/rover_ipc.sock`)

All requests and responses use line-delimited JSON (`\n`).

### 1. Drive Request (Feeds Watchdog)
**Request**:
```json
{"action": "drive", "linear": 0.3, "angular": 0.1}
```
**Response**:
```json
{
  "status": "ok",
  "command": {"linear": 0.3, "angular": 0.1},
  "applied_duty": {"left": 0.45, "right": 0.55},
  "watchdog_active": true
}
```

### 2. Fetch 360-degree LiDAR Scan
**Request**:
```json
{"action": "get_lidar"}
```
**Response**:
```json
{
  "status": "ok",
  "count": 360,
  "ranges": [0.8, 0.82, ..., 1.1]
}
```

### 3. System Status Telemetry
**Request**:
```json
{"action": "get_status"}
```

---

## Installation & Running on Raspberry Pi

### Manual Execution:
```bash
python3 core/ipc_server.py
```

### Systemd Service Installation:
```bash
sudo cp systemd/rover-core.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable rover-core.service
sudo systemctl start rover-core.service
```

---

## Diagnostics & Tools

```bash
# Motor Trim & Direction Polarity Calibration
python3 scripts/calibrate_motors.py

# Hardware Self-Test & Spin Check
python3 scripts/hardware_selftest.py
```
