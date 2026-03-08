# Amiga M4 CAN Bus ROS Bridge

Lightweight ROS 2 bridge for the [farm-ng Amiga](https://farm-ng.com/products/la-maquina-amiga) using an [Adafruit Feather M4 CAN](https://www.adafruit.com/product/4759) as a CAN-to-USB-serial bridge. No Amiga Brain required.

The M4 reads CAN bus traffic (vehicle state, motor RPMs, pendant, heartbeats) and streams it to the host over a compact binary protocol. The ROS 2 node publishes all data to standard topics and accepts `/cmd_vel` for driving.

## Architecture

```
CAN Bus ←→ Feather M4 CAN ←(USB Serial)→ Host PC ←→ ROS 2
```

## Prerequisites

- [Adafruit Feather M4 CAN](https://www.adafruit.com/product/4759) with CircuitPython installed
- farm-ng Amiga with **Dashboard firmware v0.6.0 or later** (for battery SOC support)
- ROS 2 Jazzy (Ubuntu 24.04)
- Python 3 + `pyserial`

> **Dashboard firmware too old?** Update via OTA:
> [Dashboard Firmware Update Guide](https://amiga.farm-ng.com/docs/dashboard/dashboard-fw/)

For full MCU kit setup reference, see:
[Amiga MCU Kit Documentation](https://amiga.farm-ng.com/docs/mcu_kit/)

## Setup

### 1. Install the CircuitPython Libraries on the M4

The M4 firmware depends on the `farm_ng` library from the
[amiga-dev-kit](https://github.com/farm-ng/amiga-dev-kit) repo.

Plug the M4 into your computer. It should appear as a USB drive named `CIRCUITPY`.

Copy the `lib/` folder from the amiga-dev-kit to the M4:

```bash
# Clone the amiga-dev-kit (or use the submodule already in this repo)
git clone https://github.com/farm-ng/amiga-dev-kit.git

# Copy the library to the M4
cp -r amiga-dev-kit/circuitpy/lib/farm_ng /media/$USER/CIRCUITPY/lib/farm_ng
```

The M4 should now have this structure:

```
CIRCUITPY/
├── lib/
│   └── farm_ng/
│       └── utils/
│           ├── __init__.py
│           ├── can.py
│           ├── cobid.py
│           ├── main_loop.py
│           ├── packet.py
│           ├── ticks.py
│           └── ...
```

### 2. Copy the Firmware Files

Copy `boot.py` and `code.py` from this repo to the M4:

```bash
cp circuitpy/boot.py /media/$USER/CIRCUITPY/boot.py
cp circuitpy/code.py /media/$USER/CIRCUITPY/code.py
```

### 3. Power Cycle the M4

**Important:** After copying `boot.py`, you must power-cycle the M4 (unplug and replug USB) for the dual serial port configuration to take effect.

After rebooting, the M4 will expose **two serial ports**:

| Port | Interface | Purpose |
|------|-----------|---------|
| `/dev/ttyACM0` | `if00` | Console (REPL) |
| `/dev/ttyACM1` | `if02` | Data (binary protocol) |

> The actual device numbers may vary. The bridge auto-detects the correct data port by USB VID/PID.

### 4. Install the ROS 2 Package

```bash
# Source ROS 2
source /opt/ros/jazzy/setup.bash

# Install pyserial
pip install pyserial

# Build the package
cd <workspace>  # parent of this repo
colcon build --symlink-install --packages-select amiga_bridge
source install/setup.bash
```

## Usage

### Verify Connection

Run the connection test first to make sure everything works:

```bash
ros2 run amiga_bridge test_connection
```

Sample output:

```
Auto-detected: /dev/ttyACM1
  /dev/ttyACM0  VID:0x239A  PID:0x80CE  serial:8B055109433748532020204E35430FFF  loc:1-2:1.0
  /dev/ttyACM1  VID:0x239A  PID:0x80CE  serial:8B055109433748532020204E35430FFF  loc:1-2:1.2
Connecting to /dev/ttyACM1 ...
Connected. Collecting data for 5s ...

============================================================
  Amiga M4 CAN Bridge - Connection Test Report
============================================================
  Port:           /dev/ttyACM1
  Duration:       5.0s
  Bytes received: 6649

--- Frame Statistics ---
  Total frames:     513
  Checksum errors:  0
  Unknown types:    0

--- Message Rates ---
  VEHICLE       rx:   249  (  49.8 Hz)  errors: 0  [OK]
  MOTORS        rx:   249  (  49.8 Hz)  errors: 0  [OK]
  PENDANT       rx:     5  (   1.0 Hz)  errors: 0  [OK]
  HEARTBEAT     rx:    10  (   2.0 Hz)  errors: 0  [OK]

--- Vehicle (last sample) ---
  state:    A_RDY (4)
  speed:    +0.000 m/s
  ang_rate: +0.000 rad/s
  pto:      0x00
  hbridge:  0x00
  soc:      37%

--- Motors (last sample) ---
  A: +0  B: +0  C: +0  D: +0  rpm

--- Pendant (last sample) ---
  x: +0.035  y: -0.221  buttons: 0x0

--- Heartbeats ---
  Dashboard     state: 5  ticks: 3943133
  Pendant       state: 5  ticks: 3943470

============================================================
  RESULT: ALL PASS
============================================================
```

### Run the Bridge Node

```bash
ros2 run amiga_bridge bridge
```

With a specific port:

```bash
ros2 run amiga_bridge bridge --ros-args -p port:=/dev/ttyACM1
```

### Live Monitor (no ROS)

A standalone dashboard that displays all data in real-time:

```bash
ros2 run amiga_bridge monitor
```

Press `Ctrl+A` then `K` to exit screen, or `Ctrl+C` to stop the monitor.

## ROS Topics

### Published

| Topic | Type | Rate | Description |
|-------|------|------|-------------|
| `/amiga/vel` | `geometry_msgs/TwistStamped` | 50 Hz | Measured linear/angular velocity |
| `/amiga/odom` | `nav_msgs/Odometry` | 50 Hz | Dead-reckoned odometry |
| `/amiga/state` | `std_msgs/Int8` | 50 Hz | Vehicle state (see below) |
| `/amiga/battery` | `std_msgs/UInt8` | 50 Hz | Battery SOC (%) |
| `/amiga/motors` | `std_msgs/Int16MultiArray` | 50 Hz | Motor RPMs [A, B, C, D] |
| `/amiga/pendant` | `geometry_msgs/Vector3Stamped` | 1 Hz | Pendant joystick (x, y, buttons) |

### Subscribed

| Topic | Type | Description |
|-------|------|-------------|
| `/cmd_vel` | `geometry_msgs/Twist` | Velocity command (linear.x, angular.z) |

### TF Broadcast

| Parent | Child | Rate |
|--------|-------|------|
| `odom` | `base_link` | 50 Hz |

## Vehicle States

| Value | Name | Description |
|-------|------|-------------|
| 0 | `BOOT` | Booting |
| 1 | `M_RDY` | Manual Ready |
| 2 | `M_ACT` | Manual Active |
| 3 | `CC` | Cruise Control |
| 4 | `A_RDY` | Auto Ready |
| 5 | `A_ACT` | Auto Active (accepting `/cmd_vel`) |
| 6 | `ESTOP` | Emergency Stop |

## Serial Protocol

Binary protocol over USB CDC data port:

```
Frame: [0xAA] [0x55] [type] [len] [payload...] [checksum]
Checksum: XOR of type, len, and all payload bytes
```

### M4 -> Host

| Type | Name | Struct | Fields | Size |
|------|------|--------|--------|------|
| 0x01 | VEHICLE | `<BhhBBB` | state, speed\*1000, ang_rate\*1000, pto, hbridge, soc | 8 |
| 0x02 | MOTORS | `<hhhh` | a_rpm, b_rpm, c_rpm, d_rpm | 8 |
| 0x03 | PENDANT | `<hhI` | x\*32767, y\*32767, buttons | 8 |
| 0x04 | HEARTBEAT | `<BBI` | node_id, node_state, ticks_ms | 6 |

### Host -> M4

| Type | Name | Struct | Fields | Size |
|------|------|--------|--------|------|
| 0x10 | CMD | `<Bhh` | state_req, speed\*1000, ang_rate\*1000 | 5 |

## Troubleshooting

- **No M4 detected**: Check USB cable. Run `ls /dev/ttyACM*` to see available ports.
- **Battery SOC always 0**: Dashboard firmware is too old. [Update to v0.6.0+](https://amiga.farm-ng.com/docs/dashboard/dashboard-fw/).
- **Only one ACM port**: `boot.py` was not copied or M4 was not power-cycled after copying.
- **HEARTBEAT parse errors**: Some CAN nodes send 1-byte CANopen heartbeats instead of 8-byte farm-ng heartbeats. The firmware filters these automatically.
- **Permission denied on serial port**: Add your user to the `dialout` group:
  ```bash
  sudo usermod -aG dialout $USER
  # Log out and back in
  ```

## License

MIT
