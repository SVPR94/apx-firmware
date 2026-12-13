# APX Autopilot & Flight Control System

[![License](https://img.shields.io/badge/License-CC_BY--NC_4.0-lightgrey.svg)](LICENSE)
[![Standard](https://img.shields.io/badge/C%2B%2B-17-purple.svg)]()
[![Build System](https://img.shields.io/badge/Build-CMake_%26_Ninja-orange.svg)]()
[![CI/CD](https://github.com/SVPR94/apx-firmware/actions/workflows/firmware_ci_cd.yml/badge.svg)](https://github.com/SVPR94/apx-firmware/actions/workflows/firmware_ci_cd.yml)
[![Simulation](https://img.shields.io/badge/SITL-Gazebo_Harmonic_%26_RK4-green.svg)]()
[![Protocol](https://img.shields.io/badge/GCS-MAVLink_v2-brightgreen.svg)]()

**APX** is a modular flight controller for multirotors, written in C++17 and built for
agricultural spraying drones (Quad X/+, Hex X, Octo X/Coaxial). The same flight code runs in
simulation (SITL with Gazebo Harmonic or a built-in 6DOF physics engine), on embedded Linux
companion computers, and on STM32H7/F4 flight controllers under Zephyr RTOS or bare metal.

Its ground station is **[APX Flight Manager](https://github.com/SVPR94/apx-flight-manager)**.

![APX SITL: hexacopter spraying in Gazebo (left) while APX Flight Manager tracks the AUTO mission (right)](docs/images/hex_spray_sitl_with_flight_manager.png)

*APX SITL hexacopter flying a spray survey: Gazebo shows the nozzle spray, APX Flight Manager shows the mission, the flown track and live telemetry.*

---

## Contents

1. [Features](#features)
2. [Feature block diagram](#feature-block-diagram)
3. [Board diagram](#board-diagram)
4. [Screenshots](#screenshots)
5. [Environment setup](#environment-setup)
6. [Build and run (SITL)](#build-and-run-sitl)
7. [Compiling the firmware](#compiling-the-firmware)
8. [Documentation](#documentation)
9. [Repository layout](#repository-layout)
10. [License](#license)

---

## Features

| Area | What APX provides |
|---|---|
| **Estimation** | 24-state EKF3 (attitude, velocity, position, IMU biases, wind, baro bias, magnetic field) with chi-squared innovation gating |
| **Sensor redundancy** | Up to 4 IMUs, barometers, magnetometers and GPS receivers, pairwise voting and automatic failover |
| **Filtering** | 2nd-order Butterworth low-pass and RPM-tracking harmonic notch filters ahead of the EKF |
| **Flight modes** | STABILIZE, ALT_HOLD, AUTO, GUIDED, LOITER, RTL, LAND, POS_HOLD, BRAKE, AGRI_SPRAY, AGRI_ZIGZAG |
| **Navigation** | Jerk-limited S-curve path tracker, corner blending, turn-speed limiting, configurable yaw behaviour |
| **Agriculture** | Sprayer pump dosing proportional to ground speed, spinner control, spray cut-off in turns, A-B zigzag coverage |
| **Safety** | Pre-flight checks, battery/RC/GCS failsafes, geofence, precision landing with braking |
| **Ground link** | MAVLink v2 over UDP, TCP and UART; missions, parameters, commands, WIND telemetry |
| **IPC** | Lock-free single-producer/multi-consumer `uBus` topics |
| **Platforms** | SITL (Gazebo Harmonic or built-in RK4 physics), embedded Linux, STM32H7 bare metal, Zephyr RTOS on 21 boards |
| **Tooling** | Firmware build utility (GUI + CLI) with board diagrams and memory reports, parameter CLI, MAVLink console, test-suite runner |

Details: [flight modes](docs/flight_modes.md) · [parameters](docs/autopilot_parameters.md) ·
[architecture](docs/architecture.md).

---

## Feature block diagram

```mermaid
flowchart TB
    GCS["APX Flight Manager / any MAVLink v2 GCS"]

    subgraph LINK["Ground link"]
        MAV["MAVLink handler<br/>UDP · TCP · UART<br/>missions · params · commands"]
    end

    subgraph CORE["APX flight stack (OS-independent C++17)"]
        BUS(["uBus: lock-free pub/sub IPC"])
        SENS["Sensor manager<br/>4-way voting · failover"]
        FILT["Filters<br/>Butterworth · RPM notch"]
        EKF["EKF3 estimator<br/>24 states · wind"]
        MODES["Flight modes<br/>AUTO · GUIDED · LOITER · RTL · LAND<br/>AGRI_SPRAY · AGRI_ZIGZAG"]
        NAV["Path tracker<br/>S-curve · corner blending"]
        CTRL["Position → attitude → rate control"]
        MIX["Motor mixer<br/>Quad · Hex · Octo"]
        AGRI["Sprayer<br/>speed-proportional pump"]
        SAFE["Safety<br/>pre-flight · failsafes · fence"]
    end

    subgraph HW["Hardware / simulation"]
        DRV["Drivers (HAL)<br/>IMU · baro · compass · GPS · RC"]
        OUT["Outputs<br/>PWM · DShot · IO MCU · pump/spinner"]
        SIM["SITL<br/>Gazebo Harmonic or RK4 physics"]
    end

    subgraph OS["Targets"]
        T1["Linux / SITL"]
        T2["Zephyr RTOS (21 boards)"]
        T3["STM32H7 bare metal"]
    end

    GCS <--> MAV <--> BUS
    DRV --> SENS --> FILT --> EKF --> BUS
    BUS --> MODES --> NAV --> CTRL --> MIX --> OUT
    MODES --> AGRI --> OUT
    SAFE <--> BUS
    SIM <-.-> DRV
    SIM <-.-> OUT
    CORE -.runs on.-> OS
```

---

## Board diagram

The firmware build utility draws each flight controller's wiring from its hardware description:
the main MCU with every pin it uses, the buses and the sensors on them, serial ports and what
connects to them, motor outputs, and the IO coprocessor where the board has one.

![Board diagram of the Holybro Pixhawk 6X: main MCU, IO MCU, serial ports, SPI/I2C sensors, CAN, microSD and outputs](docs/images/board_diagram_pixhawk6x.svg)

*Holybro Pixhawk 6X (with IO MCU), exported with
`python3 tools/apx_build.py diagram pixhawk6x --os zephyr --svg pixhawk6x.svg`.*

---

## Screenshots

| | |
|---|---|
| ![Gazebo: APX hexacopter spraying over the agricultural field](docs/images/gazebo_hex_spraying.png) | ![Gazebo: wider view of the field, trees and spray plume](docs/images/gazebo_hex_spraying_wide.png) |
| *Gazebo SITL: `hex_x` spraying during an AUTO survey* | *The agricultural field world* |
| ![APX Flight Manager Fly view with the hexacopter in AUTO](docs/images/flight_manager_fly_hex_auto.png) | ![Firmware build utility: build statistics and memory usage](docs/images/build_tool_statistics.png) |
| *APX Flight Manager Fly view, connected to the SITL hexacopter* | *Firmware build utility: result, flash/RAM usage, artifacts* |
| ![Firmware build utility: build console](docs/images/build_tool_console.png) | ![Firmware build utility: board diagram tab for APX H743 v1](docs/images/build_tool_board_diagram.png) |
| *Build console (APX H743 v1, bare metal)* | *Board diagram tab* |

---

## Environment setup

Ubuntu 22.04 or newer is the reference host. The firmware build utility also runs on Windows and macOS.

**1. Base tools and Python packages**

```bash
sudo apt update
sudo apt install -y build-essential cmake ninja-build git pkg-config python3 python3-pip libeigen3-dev
pip3 install --user -r requirements.txt        # pymavlink (SITL scripts and tests)
```

Or let the setup script do it, including the pinned Arm GNU toolchain (into
`platforms/stm32h7/toolchain/`, gitignored):

```bash
tools/setup_ubuntu_env.sh                 # apt packages + Python + Arm toolchain + PATH
tools/setup_ubuntu_env.sh --with-gazebo   # also install Gazebo Harmonic
tools/setup_ubuntu_env.sh --no-apt        # no sudo: Python + Arm toolchain only
```

**Windows 10/11** (firmware for flight controllers: bare metal and Zephyr; SITL stays Linux-only).
No administrator rights needed; everything is installed inside the repository (gitignored):
Python 3.12 (per-user, only if none is found), a `.venv` with `requirements.txt`, CMake and Ninja in
`.tools\`, and the pinned Arm GNU toolchain in `platforms\stm32h7\toolchain\`.

```bat
tools\setup_windows_env.cmd                 :: Python venv + CMake + Ninja + Arm toolchain + user PATH
tools\setup_windows_env.cmd -WithZephyr     :: also Git (if missing) and the Zephyr workspace
tools\setup_windows_env.cmd -NoPersist      :: leave the user PATH alone; use .tools\env.ps1 per shell

python tools\apx_build.py build stm32h7:apx_h743_v1
python tools\apx_build.py build zephyr:cube_orange_plus
```

SITL and Gazebo Harmonic are Linux-only, so on Windows they run in WSL2: `-WithSimulator` installs WSL
(administrator approval and one restart), imports an Ubuntu 22.04 distribution `APX-Ubuntu-22.04`, runs
the unchanged `tools/setup_ubuntu_env.sh --with-gazebo` in it and builds the `sitl` preset. WSL2 needs
hardware virtualization (inside a VirtualBox VM: *Enable Nested VT-x/AMD-V*).

```bat
tools\setup_windows_env.cmd -WithSimulator           :: one time
tools\run_sitl_windows.cmd -FlightManager            :: hex_x in Gazebo + APX Flight Manager (TCP 127.0.0.1:5760)
tools\run_sitl_windows.cmd -Vehicle quad_x -Sim builtin -Headless
```

Where WSL2 cannot run (e.g. a Windows VM without nested virtualization), SITL with the built-in physics
also builds as native Windows programs: `-NativeSimulator` installs a pinned MinGW-w64 GCC into
`.tools\mingw64` (SHA-256 checked) and builds `build\sitl-windows`. `run_sitl_windows.cmd` uses it
automatically when WSL is not set up, or always with `-Native`. Gazebo is not available this way.

```bat
tools\setup_windows_env.cmd -NativeSimulator         :: one time
tools\run_sitl_windows.cmd -Native -FlightManager    :: hex_x, built-in physics + APX Flight Manager (TCP 127.0.0.1:5760)
```

**2. Gazebo Harmonic** (optional, for 3D simulation; without it SITL uses the built-in RK4 physics)

```bash
sudo apt install -y lsb-release gnupg curl
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list
sudo apt update && sudo apt install -y gz-harmonic
```

**3. Zephyr workspace** (only for flight-controller firmware)

```bash
platforms/zephyr/setup_zephyr.sh          # Zephyr 4.4.2 workspace + pinned Arm toolchain, one time
```

More: [docs/build.md](docs/build.md) · [docs/troubleshooting.md](docs/troubleshooting.md).

---

## Build and run (SITL)

```bash
# Build the simulator target (flight controller + physics runner + Gazebo plugin)
cmake --preset sitl
cmake --build build/sitl -j$(nproc)

# Run: built-in physics, no Gazebo needed
python3 sitl/sim_vehicle.py --vehicle quad_x --sim builtin

# Run: hexacopter sprayer in Gazebo, with wind from the west
python3 sitl/sim_vehicle.py --vehicle hex_x --sim gazebo --wind 3,270,1
```

Connect a ground station:

| Link | Address |
|---|---|
| TCP (recommended) | `127.0.0.1:5760` (also 5761-5763) |
| UDP | listen on `14550` |

In **APX Flight Manager**: *Connect* → TCP → `127.0.0.1`, port `5760`. A second simulator can run
alongside with `-I 1` (ports +10: TCP 5770-5773, UDP 14560).

All launcher options, the radar/terrain-following simulation, the parameter CLI and the MAVLink
console: [docs/command_line_reference.md](docs/command_line_reference.md). Ports and GCS setup:
[docs/gcs_connection.md](docs/gcs_connection.md).

**Tests**

```bash
python3 tests/run_test_suite.py --all  --build-dir build/sitl   # unit tests + SITL scenarios
python3 tests/run_test_suite.py --unit --build-dir build/sitl   # C++ unit tests only
```

See [docs/testing.md](docs/testing.md).

---

## Compiling the firmware

### Option A: firmware build utility (GUI or CLI)

```bash
python3 tools/apx_build.py             # GUI: pick Board + OS, press Build (Ctrl+B)
python3 tools/apx_build.py list        # every board and OS it can build
python3 tools/apx_build.py build zephyr:cube_orange_plus
python3 tools/apx_build.py build stm32h7:apx_h743_v1 --profile Debug
python3 tools/apx_build.py flash apx_h743_v1 --os zephyr -s flash_image=combined
```

The GUI builds, flashes (OpenOCD/ST-Link or USB DFU), starts a GDB server, and shows warnings,
memory usage, the largest symbols and the board diagram. Options and bootloader settings:
[docs/building_platforms.md](docs/building_platforms.md#firmware-build-utility-gui--cli) ·
[tools/build_tools/README.md](tools/build_tools/README.md).

![Firmware build utility: successful bare-metal build of APX H743 v1 with memory usage](docs/images/build_tool_statistics.png)

### Option B: Zephyr RTOS (flight controllers)

```bash
source platforms/zephyr/workspace/env.sh
west build --sysbuild -b cube_orange_plus/stm32h757xx/m7 -d build/zephyr_cube_orange_plus platforms/zephyr/app
```

Output in `build/zephyr_<board>/firmware/`: `.apj` for upload through the bootloader,
`_combined.hex` (bootloader + firmware) for a first install over SWD, and a memory report.
The `.apj` is uploaded through the board's bootloader by a ground station's custom-firmware
upload. Supported boards (Pixhawk 6X/6C,
Cube Orange/Orange+, Durandal, CUAV, Matek, Kakute, SpeedyBee, APX boards and more):
[platforms/zephyr/README.md](platforms/zephyr/README.md). Bootloader:
[bootloader/README.md](bootloader/README.md).

### Option C: CMake presets (bare metal STM32H7, embedded Linux)

```bash
cmake --preset stm32h7 && cmake --build build/stm32h7 --target apx_firmware_apx_h743_v1
cmake --preset linux-release && cmake --build build/linux-release -j$(nproc)

# flash over ST-Link
openocd -f interface/stlink.cfg -f target/stm32h7x.cfg \
  -c "program build/stm32h7/platforms/stm32h7/boards/apx_h743_v1/apx_firmware_apx_h743_v1.elf verify reset exit"
```

Every platform, output file and flashing method: [docs/building_platforms.md](docs/building_platforms.md).

---

## Documentation

| Topic | Document |
|---|---|
| Getting started, first flight checklist | [docs/getting_started.md](docs/getting_started.md) |
| Toolchains, presets, new boards | [docs/build.md](docs/build.md) · [docs/board-management.md](docs/board-management.md) |
| Building every platform, build utility, Zephyr | [docs/building_platforms.md](docs/building_platforms.md) |
| SITL, Gazebo, radar simulation, CLI tools | [docs/command_line_reference.md](docs/command_line_reference.md) · [docs/simulation_guide.md](docs/simulation_guide.md) · [docs/simulated_sensors.md](docs/simulated_sensors.md) |
| Connecting a ground station | [docs/gcs_connection.md](docs/gcs_connection.md) |
| Flight modes, navigation, mission commands | [docs/flight_modes.md](docs/flight_modes.md) |
| Parameters | [docs/autopilot_parameters.md](docs/autopilot_parameters.md) · [full reference](docs/parameters/PARAMETER_REFERENCE.md) |
| Pre-flight checks and calibration | [docs/preflight_checks.md](docs/preflight_checks.md) · [docs/calibration_guide.md](docs/calibration_guide.md) |
| Architecture, modules, interfaces | [docs/architecture.md](docs/architecture.md) · [docs/modules.md](docs/modules.md) · [docs/interfaces.md](docs/interfaces.md) · [docs/APX_MULTI_ESTIMATOR_ARCHITECTURE.md](docs/APX_MULTI_ESTIMATOR_ARCHITECTURE.md) |
| Drivers and porting to another RTOS | [docs/driver_guide.md](docs/driver_guide.md) · [docs/porting.md](docs/porting.md) |
| Testing and CI | [docs/testing.md](docs/testing.md) · [docs/TESTING_AND_CI_RELEASE_GUIDE.md](docs/TESTING_AND_CI_RELEASE_GUIDE.md) |
| Troubleshooting | [docs/troubleshooting.md](docs/troubleshooting.md) |
| Full repository tree | [docs/repository_structure.md](docs/repository_structure.md) · [docs/code-structure.md](docs/code-structure.md) |

The docs also build as a website with MkDocs: see [docs/build.md](docs/build.md) §7.

---

## Repository layout

| Path | Contents |
|---|---|
| `main/`, `firmware/` | Flight-controller entry points and the firmware source list |
| `modules/` | Estimator, flight control, modes, GCS (MAVLink), safety, sprayer, radar, parameters |
| `drivers/`, `hal/` | Sensor/output drivers and the hardware abstraction layer |
| `kernel/` | uBus IPC and the OS abstraction (`kernel/ports/<os>/`) |
| `vehicles/` | Airframe mixers (quad, hex, octo) |
| `platforms/` | Zephyr app and boards, STM32H7 bare-metal boards, Linux |
| `bootloader/` | APX bootloader |
| `sitl/` | Simulation launcher, physics runner, Gazebo plugin, models and worlds |
| `tools/` | Build utility, board importer, parameter CLI, MAVLink console, flight-test tools |
| `tests/` | Unit and SITL tests |
| `docs/` | Documentation; screenshots in `docs/images/` |

---

## License

APX is released under the **Creative Commons Attribution-NonCommercial 4.0 International**
license (CC BY-NC 4.0). See [LICENSE](LICENSE).
