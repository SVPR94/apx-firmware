# Command-Line Reference & Execution Guide

> Moved from the top-level README. How to run SITL, the flight-controller daemon, the physics runner, the parameter/console tools and the test runner.


APX provides a suite of command-line tools for running simulations, testing firmware, managing parameters, and monitoring telemetry.

## 1. Unified SITL Vehicle Launcher (`sim_vehicle.py`)

The primary simulation launcher script [`sitl/sim_vehicle.py`](https://github.com/SVPR94/apx-firmware/blob/main/sitl/sim_vehicle.py) orchestrates the autopilot binary, physics backend (Built-in RK4 or Gazebo), port verification, and telemetry bridge.

### Example Usage

```bash
# 1. Quick start with built-in 6DOF RK4 physics (no Gazebo required)
python3 sitl/sim_vehicle.py --vehicle quad_x --sim builtin

# 2. Hexacopter in Gazebo 3D simulation with 7.5 m/s wind from West (270°) and gusts
python3 sitl/sim_vehicle.py --vehicle hex_x --sim gazebo --wind 7.5,270,1.5

# 3. Headless simulation for CI/CD or remote servers
python3 sitl/sim_vehicle.py --vehicle quad_x --sim builtin --headless

# 4. Multi-sensor stress test with 4 IMU lanes, 2 GPS receivers, harsh noise, and CSV logging
python3 sitl/sim_vehicle.py --vehicle quad_x --sim builtin \
    --sensor-lanes 4 \
    --gps-count 2 \
    --sensor-profile harsh \
    --sensor-log logs/sensor_benchmark.csv

# 5. Custom home location and simulation speedup
python3 sitl/sim_vehicle.py --vehicle quad_x --sim builtin \
    --lat 18.5204 --lon 73.8567 --alt 540.0 --speedup 2.0

# 6. Multi-radar simulation and terrain-following in Gazebo
python3 sitl/sim_vehicle.py --vehicle hex_x --sim gazebo --radar --wind 1.2,270,1.5
```

### Parameter Reference for `sim_vehicle.py`

| Option | Type | Default | Choices / Format | Description & Meaning |
|---|---|---|---|---|
| `--vehicle` | String | `quad_x` | `quad_x`, `hex_x`, `octo_x` | Airframe layout and motor geometry matrix. |
| `--sim` | String | `builtin` | `builtin`, `gazebo` | Physics backend engine. `builtin` runs the native 1000 Hz RK4 solver; `gazebo` loads Gazebo Harmonic 3D. |
| `--radar` | Flag | `False` | Presence flag | Enables 10-channel multi-radar simulation, real-time 3D visual beams, ground target footprint projection, and terrain-following in APX firmware. |
| `--wind` | String | `None` | `SPEED,FROM_DEG[,GUST]` | Injects wind disturbance. `SPEED` in m/s, `FROM_DEG` bearing wind blows **from** (0°=N, 90°=E, 270°=W), optional `GUST` standard deviation in m/s (e.g. `8.0,270,1.5`). |
| `--sensor-lanes` | Integer | `4` | `1`, `2`, `3`, `4` | Number of concurrent IMU, Barometer, and Magnetometer lanes processed by the sensor voter. |
| `--gps-count` | Integer | `1` | `0`, `1`, `2`, `3`, `4` | Number of simulated GNSS receivers connected. |
| `--sensor-profile` | String | `realistic` | `ideal`, `realistic`, `harsh` | Sensor imperfection model: `ideal` (zero noise/drift), `realistic` (datasheet noise & thermal walk), `harsh` (high vibration & GNSS outages). |
| `--seed` | Integer | `1` | Any positive integer | Random seed for reproducible sensor noise, IMU bias random walk, and wind gusts. |
| `--sensor-log` | Path | `None` | File path (`.csv`) | Writes ground-truth and every individual sensor lane measurement to a CSV file for analysis. |
| `--lat` | Float | `18.5204` | Latitude (-90 to +90) | Home latitude origin in degrees. |
| `--lon` | Float | `73.8567` | Longitude (-180 to +180) | Home longitude origin in degrees. |
| `--alt` | Float | `540.0` | Meters | Home altitude Above Sea Level (MSL) in meters. |
| `--speedup` | Float | `1.0` | > 0.0 | Physics simulation speedup factor relative to real-time. |
| `--headless` | Flag | `False` | Presence flag | Runs simulation without graphical UI (server-only for Gazebo). |
| `--world` | Path | `None` | `.sdf` file path | Path to custom Gazebo world SDF file. |
| `--port` | Integer | `9003` | 1024 - 65535 | Internal UDP physics socket port connecting the simulator to the flight controller. |
| `--gcs-port` | Integer | `14550` | 1024 - 65535 | MAVLink UDP broadcast port for Ground Control Stations (APX Flight Manager / GCS). |
| `--tcp-ports` | String | `5760,5761,5762,5763` | Comma-separated | Dedicated TCP telemetry server ports for reliable GCS and developer connections. |

---

## Radar Simulation & Terrain-Following (Gazebo & SITL)

APX includes a complete multi-sensor radar fusion and terrain-following suite that runs identically across Gazebo simulation, the built-in 6DOF physics runner, and physical STM32H7 hardware (CAN and UART radars).

### 1. Enabling Radar in Gazebo SITL

Launch your desired vehicle with the `--radar` flag:

```bash
# Launch hexacopter in Gazebo with multi-radar and terrain-following enabled
python3 sitl/sim_vehicle.py --vehicle hex_x --sim gazebo --radar

# Or quadcopter with wind disturbance and radar
python3 sitl/sim_vehicle.py --vehicle quad_x --sim gazebo --radar --wind 1.2,270,1.5
```

When `--radar` is passed:
1. **Gazebo Visual Feedback**:
   - **Downward Radar (Channel 1 / Down)**: Renders a **vibrant cyan 3D cylindrical beam** and a **70cm circular ground footprint target disk** projected on the terrain surface directly underneath the vehicle, plus a ground contact sphere.
   - **Perimeter Radars (Channels 2-9 / 360° Horizontal)**: Renders bright green laser rays and obstacle hit markers that dynamically change color (Green $\rightarrow$ Orange $\rightarrow$ Red) based on obstacle proximity.
   - **Ceiling Radar (Channel 10 / Up)**: Renders a purple upward beam and collision warning sphere.
2. **APX Firmware Activation**:
   - Automatically sets `RADAR_ENABLE=1` and `TERRAIN_ENABLE=1` on startup.
   - Streams simulated radar distances to the firmware via `feed_sitl_radar()`.
   - Broadcasts standard MAVLink `DISTANCE_SENSOR (#132)` at 10 Hz and `OBSTACLE_DISTANCE (#330)` at 5 Hz to GCS applications.

### 2. Radar Channels & Orientations

| Channel | Identifier | Orientation | Direction Vector (FLU) | Primary Role |
|---|---|---|---|---|
| **1** | `RADAR1` | `25` (MAV_SENSOR_ROT_PITCH_270) | $[0, 0, -1]$ | **Downward Terrain-Following (Altimeter)** |
| **2** | `RADAR2` | `0` (MAV_SENSOR_ROT_NONE) | $[1, 0, 0]$ | Front Forward Obstacle Detection |
| **3** | `RADAR3` | `1` (MAV_SENSOR_ROT_YAW_45) | $[\frac{\sqrt{2}}{2}, -\frac{\sqrt{2}}{2}, 0]$ | Front-Right Corner Detection |
| **4** | `RADAR4` | `2` (MAV_SENSOR_ROT_YAW_90) | $[0, -1, 0]$ | Right Side Obstacle Detection |
| **5** | `RADAR5` | `3` (MAV_SENSOR_ROT_YAW_135) | $[-\frac{\sqrt{2}}{2}, -\frac{\sqrt{2}}{2}, 0]$ | Rear-Right Corner Detection |
| **6** | `RADAR6` | `4` (MAV_SENSOR_ROT_YAW_180) | $[-1, 0, 0]$ | Rear Backward Obstacle Detection |
| **7** | `RADAR7` | `5` (MAV_SENSOR_ROT_YAW_225) | $[-\frac{\sqrt{2}}{2}, \frac{\sqrt{2}}{2}, 0]$ | Rear-Left Corner Detection |
| **8** | `RADAR8` | `6` (MAV_SENSOR_ROT_YAW_270) | $[0, 1, 0]$ | Left Side Obstacle Detection |
| **9** | `RADAR9` | `7` (MAV_SENSOR_ROT_YAW_315) | $[\frac{\sqrt{2}}{2}, \frac{\sqrt{2}}{2}, 0]$ | Front-Left Corner Detection |
| **10** | `RADAR10` | `24` (MAV_SENSOR_ROT_PITCH_90) | $[0, 0, 1]$ | Top Ceiling Obstacle Detection |

### 3. Autopilot Parameter Reference

| Parameter | Type | Default | Range | Description |
|---|---|---|---|---|
| `RADAR_ENABLE` | Int | `1` | `0` - `1` | Master switch for multi-radar driver and processing pipeline. |
| `RADAR_RATE` | Int | `20` | `1` - `100` | Radar update and publishing loop rate in Hz. |
| `RADAR_TIMEOUT_MS`| Int | `500` | `50` - `5000` | Sensor loss timeout before marking reading as invalid/failsafe. |
| `TERRAIN_ENABLE` | Int | `1` | `0` - `1` | Enables altitude setpoint tracking relative to ground level (AGL). |
| `TERRAIN_ALT_TGT`| Float | `2.0` | `0.5` - `50.0` | Desired terrain clearance in meters (m). |
| `TERRAIN_MIN_M` | Float | `2.0` | `0.2` - `15.0` | Minimum valid altimeter reading range in meters for terrain effect to take effect. |
| `TERRAIN_MAX_M` | Float | `30.0` | `5.0` - `100.0` | Maximum valid altimeter reading range in meters for terrain effect to take effect. |
| `TERRAIN_SRC` | Int | `0` | `0` - `9` | Radar channel index used for ground distance (0 = Downward Radar 1). |
| `TERRAIN_MAX_TILT`| Float | `35.0`| `10.0` - `60.0`| Maximum vehicle tilt angle in degrees before gating radar measurements. |
| `RADAR<N>_ENABLE`| Int | `1` | `0` - `1` | Individual enable switch for radar channel $N$ ($1 \le N \le 10$). |
| `RADAR<N>_MIN_CM`| Float | `200.0` / `20.0` | `2.0` - `500.0` | Minimum valid measurement distance in cm ($200$ cm = $2$ m for altimeter). |
| `RADAR<N>_MAX_CM`| Float | `3000.0` / `4000.0` | `100.0` - `10000.0` | Maximum valid measurement distance in cm ($3000$ cm = $30$ m for altimeter). |
| `RADAR<N>_POS_X` | Float | `0.0` | `-5.0` - `5.0` | Sensor mounting offset forward/back in meters (body frame). |
| `RADAR<N>_POS_Y` | Float | `0.0` | `-5.0` - `5.0` | Sensor mounting offset right/left in meters (body frame). |
| `RADAR<N>_POS_Z` | Float | `0.0` | `-5.0` - `5.0` | Sensor mounting offset down/up in meters (body frame). |

### 4. Gazebo GPU Lidar Altimeter Range Visualizer

Both `apx_hex` and `apx_quad` models incorporate a downward-facing `<sensor name='gpu_lidar' type='gpu_lidar'>` attached to `lidar_frame` (`pitch = 90°` downward):
- **Horizontal Viewing Angle**: $50^\circ$ ($\pm 25^\circ = \pm 0.436332$ rad) with $640$ scan samples.
- **Vertical Viewing Angle**: $40^\circ$ ($\pm 20^\circ = \pm 0.349066$ rad) with $16$ scan samples.
- **Range Bounds**: $2.0\text{ m}$ to $30.0\text{ m}$.
- **Effect Gating**: The autopilot strictly gates terrain-following setpoints to only apply when measured ground clearance is within `[TERRAIN_MIN_M, TERRAIN_MAX_M]` ($2\text{ m}$ to $30\text{ m}$). Below $2\text{ m}$ (such as on the ground or during initial takeoff) or above $30\text{ m}$, `range_gated` activates, preventing unwanted setpoint adjustments outside the sensor's certified reading envelope.

### 5. Monitoring in APX Flight Manager

1. Open **APX Flight Manager**.
2. Navigate to **Vehicle $\rightarrow$ Radar & Terrain**.
3. **Live 360° Radar Ring**: Displays a top-down polar representation of the vehicle with 8-direction perimeter obstacles, color-coded based on proximity.
4. **Terrain Following Panel**: View live ground clearance ($h_{\text{AGL}}$), configure target terrain altitude (`TERRAIN_ALT_TGT`), and toggle terrain lock with one click.
5. **Sensor Matrix (1-10)**: View live distance, signal health, and enable/disable individual radar channels.
6. **Cockpit HUD / PFD**: Real-time `AGL` altitude pill displayed next to MSL altitude.

---

## 2. Flight Controller Daemon (`apx_flight_controller`)

The compiled autopilot executable can be launched standalone for debugging, bench testing, or hardware-in-the-loop:

```bash
./build/sitl/main/apx_flight_controller [options]
```

### Parameter Options for `apx_flight_controller`

| Option | Format / Default | Description & Meaning |
|---|---|---|
| `--vehicle=<type>` | String (`quad_x`) | Vehicle frame configuration (`quad_x`, `hex_x`, `octo_x`). |
| `--sitl-port=<port>` | Integer (`9003`) | UDP port listening for simulator physics state packets. |
| `--gcs-udp=<port>` | Integer (`14550`) | MAVLink telemetry broadcast UDP port. |
| `--gcs-tcp=<port>` | Integer (`5760`) | Primary MAVLink TCP listener port. |
| `--tcp-ports=<p1,p2...>` | Port list (`5760,5761,5762,5763`) | List of concurrent MAVLink TCP server ports. |
| `--home-lat=<deg>` | Float (`18.5204`) | Home origin latitude. |
| `--home-lon=<deg>` | Float (`73.8567`) | Home origin longitude. |
| `--home-alt=<m>` | Float (`540.0`) | Home origin altitude MSL. |
| `--sensor-lanes=<1-4>` | Integer (`4`) | Number of active sensor voting lanes. |
| `--gps-count=<0-4>` | Integer (`1`) | Number of active GPS receivers. |
| `--sensor-profile=<prof>` | String (`realistic`) | Noise profile (`ideal`, `realistic`, `harsh`). |
| `--sim-seed=<int>` | Integer (`1`) | Deterministic PRNG seed. |
| `--sensor-log=<path>` | String | CSV telemetry logging destination. |

---

## 3. Built-in 6DOF RK4 Physics Engine (`apx_sim_physics_runner`)

The standalone physics binary runs the 1000 Hz multirotor rigid-body simulation directly:

```bash
./build/sitl/sitl/apx_sim_physics_runner [options]
```

### Parameter Options for `apx_sim_physics_runner`

| Option | Syntax | Default | Description |
|---|---|---|---|
| Target Port | `--port=<port>` or `--port <port>` | `9003` | Destination UDP port of the flight controller daemon. |
| Local Port | `--listen-port=<port>` | `9004` | Local socket port for receiving motor throttle commands. |
| Vehicle Frame | `--vehicle=<type>` | `quad_x` | Airframe type (`quad_x`, `hex_x`, `octo_x`). |
| Wind Disturbance | `--wind=<S,D[,G]>` or `--wind <S,D[,G]>` | `0,0,0` | Wind vector: speed (m/s), direction from (deg), gust sigma (m/s). |
| Home Location | `--lat=<deg>`, `--lon=<deg>`, `--alt=<m>` | `18.5204`, `73.8567`, `540.0` | Geodetic origin coordinates. |
| Random Seed | `--seed=<int>` | `1` | PRNG seed for wind gusts and disturbance models. |

---

## 4. Developer Utilities: Parameter CLI & MAVLink Console

APX includes lightweight, zero-dependency Python tools in `tools/`:

### A. Parameter Utility (`tools/apx_param.py`)

Export, import, and inspect vehicle parameter configurations:

```bash
# Export all active parameters to a file
python3 tools/apx_param.py --udp 127.0.0.1:14550 export agricultural_quad.params

# Import and flash parameters to the vehicle
python3 tools/apx_param.py --udp 127.0.0.1:14550 import agricultural_quad.params

# List connection status
python3 tools/apx_param.py --udp 127.0.0.1:14550 list
```

### B. MAVLink Live Console (`tools/apx_console.py`)

Headless command-line tool for reading/writing individual parameters and streaming telemetry:

```bash
# Inspect a specific parameter value
python3 tools/apx_console.py --udp 127.0.0.1:14550 param get WPNAV_SPEED

# Tune a controller gain on the fly
python3 tools/apx_console.py --udp 127.0.0.1:14550 param set WPNAV_SPEED 650.0

# Connect via TCP and stream live telemetry
python3 tools/apx_console.py --tcp 127.0.0.1:5760
```

---

## 5. Unified Test Suite Runner (`run_test_suite.py`)

The automated test runner executes both GoogleTest C++ unit tests and SITL flight scenario tests:

```bash
# Run all unit tests and SITL integration tests
python3 tests/run_test_suite.py --all --build-dir build/sitl

# Run only C++ unit tests (fast verification)
python3 tests/run_test_suite.py --unit --build-dir build/sitl

# Run a specific SITL scenario test by name
python3 tests/run_test_suite.py --sitl --sitl-test test_auto_mission.py

# Generate Markdown and JUnit XML reports for CI/CD
python3 tests/run_test_suite.py --all --build-dir build/sitl \
    --report-md build/test_report.md \
    --report-junit build/junit.xml
```
