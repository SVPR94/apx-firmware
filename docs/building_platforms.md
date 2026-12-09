# Building APX for Different Platforms

> Moved from the top-level README. Toolchain setup and presets: [build.md](build.md).


APX uses modern **CMake (>= 3.22)** with standardized **CMakePresets.json** targets.

## Platform 1: Linux Native & SITL

The SITL build runs the entire autopilot on your Linux PC. It includes the simulated sensor suite, the 24-state EKF3, flight mode logic, and bidirectional MAVLink interfaces.

```bash
# Option A: Using CMake Presets (Recommended)
cmake --preset sitl
cmake --build build/sitl -j$(nproc)

# Option B: Standard CMake commands
cmake -B build/sitl -GNinja -DAPX_BOARD=sitl -DAPX_BUILD_SITL=ON -DCMAKE_BUILD_TYPE=Debug
cmake --build build/sitl -j$(nproc)
```

The resulting binaries are located at:
- `build/sitl/main/apx_flight_controller` — Autopilot flight controller daemon
- `build/sitl/sitl/apx_sim_physics_runner` — Standalone 6DOF RK4 physics engine
- `build/sitl/sitl/gazebo_plugin/apx_gazebo_plugin.so` — Gazebo Harmonic multirotor plugin

---

## Platform 2: Embedded Linux Companion Computers

For single-board computers (Raspberry Pi 4/5, NVIDIA Jetson Orin/Nano, Radxa Rock) connected to flight peripherals over `/dev/spidev*`, `/dev/i2c-*`, or `/dev/ttyUSB*`:

```bash
cmake --preset linux-release
cmake --build build/linux-release -j$(nproc)
```

Run directly on hardware:
```bash
./build/linux-release/main/apx_flight_controller
```

---

## Firmware build utility (GUI + CLI)

`python3 tools/apx_build.py` opens a GUI (CLI: `python3 tools/apx_build.py --help`) that builds every target below on
Windows, Linux or macOS. You pick a **Board** and an **OS** (Zephyr RTOS, bare-metal, or host). The GUI covers
debug/release options, probe flashing and GDB server, build statistics with memory usage, and opening the binary
folder. See [tools/build_tools/README.md](https://github.com/SVPR94/apx-firmware/blob/main/tools/build_tools/README.md).

**Board diagram** (*Board diagram* tab). It shows the selected flight controller's architecture and redraws when you change boards. The main MCU is drawn as a chip in the middle, with every pin it uses on its edge, wired to a block per peripheral group. What's connected to each block is drawn next to it with an icon:
- USB and serial ports (TELEM1/2, GPS1/2, ESC telemetry, spare; TX/RX/RTS/CTS), with a ground station, telemetry radio, GPS or RC receiver card
- SPI and I2C buses with each sensor: IMU (gyro + accelerometer), barometer, compass, power monitor, FRAM, OSD, with its chip-select pin or I2C address
- CAN buses, and the microSD card on the SD bus
- Power and analog inputs: battery voltage and current, 5 V rail, RSSI, analog airspeed
- LEDs drawn in their real colour, the buzzer, the IMU heater and the power-rail switches
- Motor outputs, one motor (or servo) per pin, with its timer channel

A header line summarises the board (IMUs, barometers, compasses, serial ports, outputs, CAN, microSD) and says whether it has an IO MCU. On boards with an IO MCU, a second chip on the right shows the UART link and the IO MCU's own pins: MAIN 1–8 motors, RC in (PPM/SBUS), DSM in, SBUS out, the safety switch and LED, servo-rail and RSSI sensing. The APX H743 Pro has an IO MCU; the APX H743 v1 is the revision without one. The tab also has a sortable pin table, zoom and fit, and SVG export. From the command line: `python3 tools/apx_build.py diagram pixhawk6x --os zephyr --svg pixhawk6x.svg`. The pin data comes from each board's hardware description: `board_pins.json`, written by `tools/import_board.py`, or APX's own `hwdef.dat` (plus `iomcu.dat` for the IO MCU) for the APX boards.

**Bootloader options** (Zephyr boards, *Bootloader* group in the GUI). These settings go to the APX bootloader image
only; the firmware is unaffected.

| Option | CLI key | Default | Purpose |
|---|---|---|---|
| Build bootloader + combined image | `bootloader` | on | Builds the bootloader with the firmware and writes `firmware/<stem>_combined.hex` |
| Wait for GCS at power-up (ms) | `bl_boot_delay_ms` | 2000 | Listening window before the firmware starts |
| Stay after reboot-to-bootloader (s) | `bl_stay_timeout_s` | 30 | Wait for an upload after a MAVLink reboot-to-bootloader |
| Start firmware after idle (s) | `bl_idle_timeout_s` | 30 | Leave the bootloader once the ground station goes quiet |
| UART link baud rate | `bl_uart_baud` | 115200 | Boards whose bootloader link is a UART (APX H743 v1, Custom H7 FC) |
| USB vendor / product ID, product string | `bl_usb_vid`, `bl_usb_pid`, `bl_usb_product` | Zephyr defaults | USB boards; APX Flight Manager detects bootloaders by USB ID |
| Optimization | `bl_optimization` | size | `debug` (-Og) for stepping through the bootloader with a probe |
| Extra bootloader Kconfig | `bl_extra_kconfig` | - | Any other `CONFIG_...` line for the bootloader |
| Image to flash (*Debug probe* group) | `flash_image` | firmware | `firmware`, `combined` (first install) or `bootloader` over SWD or USB DFU |
| Debug probe backend (*Debug probe* group) | `probe` | OpenOCD + ST-Link | add `dfu` to flash over the STM32's built-in USB DFU (no probe; hold BOOT while plugging in) |

```bash
python3 tools/apx_build.py options apx_h743_v1 --os zephyr          # list every option and default
python3 tools/apx_build.py build apx_h743_v1 --os zephyr -s bl_boot_delay_ms=500 -s bl_uart_baud=57600
python3 tools/apx_build.py flash apx_h743_v1 --os zephyr -s flash_image=combined
```


## Platform 3: STM32H7 Cross-Compilation (Bare-Metal)

To compile firmware for high-performance flight management units powered by the **STM32H743** or **STM32H757** (Cortex-M7, hardware double-precision FPU):

```bash
# 1. Generic STM32H743 board (apx_h743_v1):
cmake --preset stm32h7
cmake --build build/stm32h7 --target apx_firmware_apx_h743_v1

# 2. CubePilot Cube Orange+ (STM32H757, 3 sensor lanes):
cmake --preset stm32h7-cube-orange-plus
cmake --build build/stm32h7_cube_orange_plus --target apx_firmware_cube_orange_plus
```

The build produces:
- `apx_firmware_<board>.elf` (Executable and debug symbols)
- `apx_firmware_<board>.bin` (Raw flash binary)
- `apx_firmware_<board>.hex` (Intel HEX format)
- `apx_cube_orange_plus.apj` (Bootloader-packaged JSON with board ID 1063)
- `apx_firmware_<board>.memory.txt` / `.memory.json` (memory analysis: region usage, image fit, top components and symbols — also printed as the last build step; the build fails if the image overflows flash or RAM)

### Flashing STM32H7 Target via OpenOCD / ST-Link:
```bash
openocd -f interface/stlink.cfg -f target/stm32h7x.cfg -c "program build/stm32h7/platforms/stm32h7/boards/apx_h743_v1/apx_firmware_apx_h743_v1.elf verify reset exit"
```

---

## Platform 4: Zephyr RTOS Integration

APX flight firmware for real flight controllers runs on **Zephyr RTOS v4.4.2**. It supports 21 boards:
- **Pixhawk-class:** CubePilot Cube Orange / Orange+, Holybro Pixhawk 6X / 6C and Durandal, SIYI N7, CUAV Nora / X7 / 7-Nano, ARK V6X.
- **FPV and wing STM32H743:** Matek H743, Holybro Kakute H7 / H7 Mini, MicoAir H743.
- **STM32F405 (1 MB flash):** Matek F405-Wing / F405-TE, SpeedyBee F405 V4 / F405 Wing.
- **APX's own designs:** APX H743 Pro / v1, Custom H7 FC.

The full table is in [platforms/zephyr/README.md](https://github.com/SVPR94/apx-firmware/blob/main/platforms/zephyr/README.md). Most of these board files are generated from each board's hwdef hardware description by `tools/import_board.py`.

**IO coprocessor:** on boards with an IO MCU (Cube Orange / Orange+, Pixhawk 6X / 6C, Durandal, SIYI N7), the main outputs, RC input and safety switch are handled by the IO MCU over a 1.5 Mbaud UART. APX talks to it with its IO coprocessor driver ([drivers/iomcu](https://github.com/SVPR94/apx-firmware/blob/main/drivers/iomcu/README.md)): it detects the IO MCU, reports RC input and the safety switch to the ground station, and leaves the outputs at safe values. Boards without an IO MCU are unaffected. The flight code is OS-independent. It uses the APX OS abstraction (`kernel/ports/<os>/`) and a board interface implemented from each board's devicetree, so boards from other manufacturers need only board files, and Zephyr can later be replaced by FreeRTOS, ChibiOS or NuttX. See [docs/porting.md](porting.md) and [platforms/zephyr/README.md](https://github.com/SVPR94/apx-firmware/blob/main/platforms/zephyr/README.md).

```bash
# 1. One-time setup: installs Zephyr workspace & pinned Arm toolchain
platforms/zephyr/setup_zephyr.sh

# 2. Build firmware + APX bootloader in one step (any board in the table, e.g. pixhawk6x, matek_h743, matek_f405_wing)
source platforms/zephyr/workspace/env.sh
west build --sysbuild -b cube_orange_plus/stm32h757xx/m7 -d build/zephyr_cube_orange_plus platforms/zephyr/app
```

The build outputs, all in `build/zephyr_cube_orange_plus/firmware/`:
- `apx_cube_orange_plus.apj`: firmware for an upload through the bootloader (board ID 1063)
- `apx_cube_orange_plus_combined.hex` / `.bin`: APX bootloader + firmware in one image (first install over SWD)
- `apx_cube_orange_plus_bootloader.{hex,bin,elf}` and `apx_cube_orange_plus.{hex,bin,elf}`: each image on its own
- `*_memory.txt`: memory analysis for both images, printed at the end of every build. The build fails if an image overflows its partition or RAM. To run it by hand: `python3 tools/fw_memory_report.py --elf <elf> --map <map> --bin <bin>`.

Whether a board needs the APX bootloader (Cube Orange+ already ships with a compatible one), and how to install it: [bootloader/README.md](https://github.com/SVPR94/apx-firmware/blob/main/bootloader/README.md).

### Flashing through the board's bootloader:
1. Open **APX Flight Manager** or **Ground Control Station**.
2. Go to **Vehicle Setup -> Firmware** (or Initial Setup -> Install Firmware).
3. Connect the Cube's USB, select **Advanced settings -> Custom firmware file...**.
4. Choose `apx_cube_orange_plus.apj` to flash. The bootloader validates board ID `1063` and writes the image to `0x08020000`.
