# Slab Robot

Work-in-progress four-wheeled-legged balancing robot platform combining an ESP32-CAM controller, a shared C control and messaging library (`libslab`), ODrive v3.6 motor controllers over CAN, physics modeling and trajectory optimization scripts, Onshape-exported URDF assets, and a PyBullet simulator.

## Overview & Architecture

The robot has two articulated legs (front and back, position-controlled) and four driven wheels (two per leg, velocity-controlled) connected to six ODrive axes over a 1 Mbps CAN/TWAI bus. When all wheels or the chassis rest on the ground, `libslab` runs differential-drive ground control; when only one pair of legs is detected in contact with the ground (and balance is enabled), it automatically transitions into a two-wheeled balancing controller driven by IMU roll and wheel-speed feedback.

The same `libslab` C code runs both on the ESP32 firmware (at 100 Hz) and inside the host PyBullet simulation (via `libslab.so` and `ctypesgen`-generated Python bindings).

```mermaid
flowchart LR
    subgraph Host["Host / Operator"]
        GP["gamepad_udp.py (USB gamepad)"]
        PS3["PS3 Gamepad (Bluetooth)"]
        HTTP["HTTP Client (192.168.4.1)"]
        SER["serial_json.py / serial_json_udp.py"]
        SIM["sim.py (PyBullet + ctypesgen)"]
    end

    subgraph ESP32["ESP32-CAM Firmware (ESP-IDF v4.3)"]
        MAIN["main.c (control 100 Hz, telemetry 20 Hz, HTTP)"]
        IMU_DRV["mpu6050_dmp.cpp (I2Cdev / MPU6050)"]
        CAN_DRV["odrive_can_espidf (TWAI 1 Mbps)"]
        PS3_DRV["esp32-ps3 (Bluetooth)"]
        LIB["libslab (slab.c, msg_defs.h, mxgen.h)"]
    end

    subgraph HW["Hardware / Storage / Telemetry"]
        MPU["MPU-6050 IMU (I2C 400 kHz)"]
        ODRIVE["ODrive v3.6 (2 Legs, 4 Wheels)"]
        SD["SD Card (slabN/data.csv)"]
        TEL["UDP Telemetry Listener (port 9870)"]
    end

    GP -->|"UDP 9871 (GamepadMsg)"| MAIN
    PS3 -->|"BT L2CAP"| PS3_DRV
    PS3_DRV --> MAIN
    HTTP <-->|"GET /config, /status, /tasks, /param"| MAIN
    MAIN <-->|"UART logs, flash, monitor"| SER
    MAIN <--> LIB
    MPU -->|"I2C (SDA 13, SCL 16)"| IMU_DRV
    IMU_DRV --> MAIN
    MAIN <--> CAN_DRV
    CAN_DRV <-->|"CAN (TX 12, RX 4)"| ODRIVE
    MAIN -->|"SDMMC 1-line"| SD
    MAIN -->|"UDP broadcast 9870 (JSON)"| TEL
    SER -.->|"UDP localhost 9870"| TEL
    SIM <-->|"libslab.so and libslab_py.py"| LIB
    SIM -->|"UDP localhost 9870 (JSON)"| TEL
```

### Firmware Runtime Details

- **Tasks (`firmware/esp32_app/main/main.c`)**:
  - `control_loop` pinned to core 1 (priority 9), running at `CONFIG_FREERTOS_HZ = 100` (100 Hz) to match the MPU-6050 DMP output rate and ODrive 10 ms encoder rate.
  - `telemetry_loop` pinned to core 0 (priority 1), running every 5 ticks (20 Hz), broadcasting `AppStatus` JSON over UDP port `9870` and appending CSV rows to `slab<N>/data.csv` on `/sdcard` when mounted.
  - Status LED heartbeat on `GPIO 33` encodes `AppError` bit flags as blink patterns.
- **Networking**: Starts an open Wi-Fi AP with SSID `slab_robot` (default address `192.168.4.1`), receives 8-byte serialized `GamepadMsg` packets on UDP port `9871`, and runs an HTTP server on port `80` exposing `/`, `/config`, `/status`, `/tasks`, and runtime tuning endpoints (`/ground_rise_threshold`, `/ground_fall_threshold`, `/incline_p_gain`, `/speed_p_gain`, `/speed_i_gain` with `?val=<float>`).
- **Motor mapping**: 6 ODrive axes — front/back legs (gear ratios `-26` / `26`, position control, homing required on boot) and front-left, front-right, back-left, back-right wheels (gear ratios `-1`, `1`, `-1`, `1`, velocity control).
- **Safety & timeouts**: 50-tick (0.5 s) comms timeouts for motors, IMU, and gamepad. Any active `AppError` flag transitions all motors to `ODRIVE_AXIS_STATE_IDLE`.

## Project Structure

| Path | Description |
| --- | --- |
| `libslab/` | Shared C control and message library (`slab.c`, `slab.h`, `msg_defs.h`, `math_utils.h`, `py_lib.c`). Uses `mxgen.h` (symlinked from `submodules/mxgen`) for struct serialization, JSON, and CSV generation; builds `libslab.so` and `libslab_py.py` via CMake + `ctypesgen`. |
| `firmware/` | ESP32-CAM firmware project (`esp32_app/`), Docker build wrapper (`idf.sh`), core-dump helper (`coredump.sh`), host serial JSON tools (`serial_json.py`, `serial_json_udp.py`), and hardware/setup notes (`firmware/README.md`). |
| `model/` | Planar multibody dynamics and trajectory optimization scripts using CasADi (`slab.py`, `test/dae_multiple_shooting.py`) and SymPy (`opt.py`). |
| `simple_model/` | Simplified 5-DOF SymPy Euler-Lagrange symbolic derivation (`opt.py`). |
| `urdf/` | Onshape-exported URDF models (`robot.urdf`, `robotf.urdf`), `.part`/`.stl` meshes (`body`, `leg`, `wheel`), and `onshape-to-robot` config (`config.json`). |
| `odrive/` | ODrive v3.6 / FW v5.2 setup guide (`odrive/README.md`), saved motor/axis JSON configs (`BDUAV6384_legs.json`, `hub-config.json`, `odrv_b.json`, `odrv_c.json`), and JSON pretty-printer (`print_json.py`). |
| `submodules/` | Git submodules: `mxgen`, `i2cdevlib`, `esp32-ps3`, and `odrive_can_espidf`. |
| `images/` | Hardware prototype, simulation mode, and Bluetooth pairing screenshots. |
| `sim.py` | Interactive PyBullet GUI simulation loading `urdf/robot.urdf`, stepping `libslab`, reading gamepad/keyboard input, and streaming JSON telemetry to `localhost:9870`. |
| `gamepad_udp.py` | Reads a local USB gamepad and streams serialized `GamepadMsg` packets over UDP to the ESP32 (defaults: `192.168.4.1:9871`). |
| `requirements.txt` | Core Python dependencies for simulation, bindings, serial tools, and formatting. |
| `autoformat.sh` | Runs `clang-format` (using `.clang-format`, skipping `build/` and `submodules/`) and `black .`. |
| `bom.ods` | Bill of materials spreadsheet. |

## Mechanical Design

<img src="images/prototype.png" width="50%"/>

[OnShape CAD Document](https://cad.onshape.com/documents/01b7bf47ac0296002ad3efc0/w/656ec7f127d0c64f6943908d/e/5454fd1cd4994d1435836e10)

## Simulation

![Compact](images/compact.png)
![Ground](images/ground.png)
![Balance](images/balance.png)

## Requirements

### System & Firmware

- **Host build tools**: `cmake`, `gcc`, `make`, `python3`, `pip3`.
- **ESP32 firmware**: ESP-IDF `release-v4.3` (recommended via Docker image `espressif/idf:release-v4.3`, matching `firmware/idf.sh` and `firmware/coredump.sh`).
- **URDF export (optional)**: `openscad`, `meshlab`, and `onshape-to-robot`.

### Python Dependencies

Core packages listed in `requirements.txt`:

- `tk`, `matplotlib`, `pybullet`, `ctypesgen`, `pyserial`, `inputs`, `black`

Additional packages used by optional scripts (not listed in `requirements.txt`):

- `onshape-to-robot` — regenerating `urdf/` from Onshape CAD
- `casadi` — running `model/slab.py` and `model/test/dae_multiple_shooting.py`
- `sympy` — running `model/opt.py` and `simple_model/opt.py`

### Git Submodules

Configured in `.gitmodules` and symlinked into `libslab/` and `firmware/esp32_app/components/`:

| Submodule | Upstream | Purpose |
| --- | --- | --- |
| `submodules/mxgen` | [`wzli/mxgen`](https://github.com/wzli/mxgen) | C macro serialization, JSON, and CSV generation (`libslab/include/mxgen.h`) |
| `submodules/i2cdevlib` | [`jrowberg/i2cdevlib`](https://github.com/jrowberg/i2cdevlib) | `I2Cdev` and `MPU6050` ESP-IDF components |
| `submodules/esp32-ps3` | [`jvpernis/esp32-ps3`](https://github.com/jvpernis/esp32-ps3) | Bluetooth PS3 DualShock controller driver |
| `submodules/odrive_can_espidf` | [`wzli/odrive_can_espidf`](https://github.com/wzli/odrive_can_espidf) | ESP-IDF TWAI/CAN driver for ODrive |

## Build & Run

### 1. Clone & Initialize Submodules

```bash
git clone https://github.com/wzli/SlabRobot.git
cd SlabRobot
git submodule update --init --recursive
```

### 2. Build `libslab` & Python Bindings

```bash
# Install system dependencies
sudo apt install cmake gcc python3

# Install Python dependencies
pip3 install -r requirements.txt

# Build libslab.so and generate libslab_py.py via ctypesgen
mkdir -p libslab/build
(cd libslab/build && cmake .. && make)
```

### 3. Run the PyBullet Simulation

```bash
./sim.py
```

A connected USB gamepad is required to drive the robot (`sim.py` also exposes PyBullet debug sliders for `sim_rate`, `Incline Kp`, `Speed Kp`, `Speed Ki`, `reset`, and `center`).

#### Gamepad Controls

- **Home** button resets the simulation.
- **Select** button recenters the camera in `sim.py` (triggers estop on the ESP32 firmware).
- **Start** button clears errors and requests leg homing on the ESP32 firmware.
- **Left stick** controls wheels:
  - X-axis controls turning velocity.
  - Y-axis controls forward velocity.
  - D-pad scaled by L-trigger (L2) overrides left stick controls.
- **Right stick** controls legs:
  - X-axis controls rotation of both legs in the same direction.
  - Y-axis controls rotation of both legs in different directions (when not balancing).
  - Y-axis controls body incline (when balancing).
  - Diagonal axis controls individual legs.
  - Face buttons (Square/Circle/Triangle/Cross) scaled by R-trigger (R2) override right stick controls.
- Holding **R1** maps the right stick to leg position presets:
  - Up maps to U preset.
  - Down maps to inverted U preset.
  - Left maps to fully unfolded preset.
  - Right maps to fully folded preset.
- Holding **L1** disables the balance controller in `libslab` (note: `firmware/esp32_app/main/main.c` currently XORs `GAMEPAD_BUTTON_L1` on incoming PS3/UDP packets).
- The balance controller automatically engages when one pair of legs is detected to be off the ground.

### 4. Remote Gamepad Over UDP

With `libslab/build` built and connected to the `slab_robot` Wi-Fi AP:

```bash
./gamepad_udp.py -a 192.168.4.1 -p 9871
```

### 5. Build & Flash ESP32 Firmware

See [firmware/README.md](firmware/README.md) for ESP32-CAM hardware prep, `menuconfig` options, PS3 Bluetooth pairing, and CAN bus troubleshooting.

```bash
docker pull espressif/idf:release-v4.3

cd firmware
./idf.sh menuconfig
./idf.sh build

# Ground IO0 and connect USB-serial to UART pins before flashing
./idf.sh -p /dev/ttyUSB0 -b 921600 flash
```

To open a serial monitor inside ESP-IDF, run `idf.py monitor` (or `./idf.sh -p /dev/ttyUSB0 monitor`). To inspect a flash core dump, run `./coredump.sh` from `firmware/`.

### 6. Serial Telemetry & HTTP Tuning

Host helper scripts for serial JSON streams (non-JSON lines such as `ESP_LOG` output are passed through to stdout; the current `main.c` broadcasts `AppStatus` JSON directly over UDP port `9870` and serves JSON over HTTP):

```bash
# Live Tkinter tree view + matplotlib plotter for newline-delimited JSON over serial
./firmware/serial_json.py -p /dev/ttyUSB0 -b 921600

# Forward newline-delimited JSON over serial to a UDP port
./firmware/serial_json_udp.py -d /dev/ttyUSB0 -b 921600 -p 9870
```

When connected to the `slab_robot` AP, inspect runtime state and tune gains via HTTP:

- `http://192.168.4.1/` — list of available URIs
- `http://192.168.4.1/config` — current `SlabConfig` JSON
- `http://192.168.4.1/status` — latest `AppStatus` JSON
- `http://192.168.4.1/tasks` — FreeRTOS task list, runtime stats (if enabled), and heap info
- `http://192.168.4.1/incline_p_gain?val=100` (also `speed_p_gain`, `speed_i_gain`, `ground_rise_threshold`, `ground_fall_threshold`)

### 7. ODrive Configuration

See [odrive/README.md](odrive/README.md) for ODrive v3.6 (FW v5.2) setup, CAN bus configuration (`1000000` bps, `encoder_rate_ms = 10`, `heartbeat_rate_ms = 100`), motor/Hall calibration, and error troubleshooting. Saved configs in `odrive/` can be pretty-printed with:

```bash
./odrive/print_json.py odrive/hub-config.json
```

### 8. Regenerate URDF From Onshape

[Onshape to Robot](https://onshape-to-robot.readthedocs.io/) is used to generate robot simulation URDF files based on the concept assembly CAD.

```bash
# Install system and Python dependencies
sudo apt install openscad meshlab
pip install onshape-to-robot

# Generate and output to urdf/ based on urdf/config.json
onshape-to-robot urdf
```

> **Note:** Supply your own Onshape API credentials locally (for example via environment variables or a local `urdf/config.json`) and avoid committing real API keys to version control.

### 9. Modeling Scripts & Formatting

```bash
python3 model/slab.py                         # CasADi 4-DOF planar model animation
python3 model/opt.py                          # SymPy Euler-Lagrange derivation (simplified)
python3 simple_model/opt.py                   # SymPy 5-DOF Euler-Lagrange derivation
python3 model/test/dae_multiple_shooting.py   # CasADi multiple-shooting inverted pendulum NLP

# Format C/C++ (clang-format) and Python (black)
./autoformat.sh
```

## Related Repositories

- [`wzli/odrive_can_espidf`](https://github.com/wzli/odrive_can_espidf) — ESP-IDF component for ODrive CAN interface.
- [`wzli/mxgen`](https://github.com/wzli/mxgen) — Minimal C macros for basic serialization and string conversion to JSON and CSV format.
- [`wzli/ODrive`](https://github.com/wzli/ODrive) — ODrive fork (high-performance motor control).
