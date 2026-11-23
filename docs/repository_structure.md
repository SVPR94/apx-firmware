# Repository Structure

> Moved from the top-level README. Module-level detail: [code-structure.md](code-structure.md).


```text
apx/
├── CMakeLists.txt                # Root CMake build definition
├── CMakePresets.json             # Pre-configured build profiles (SITL, Linux, STM32H7)
├── VERSION                       # Software version (0.1.0)
│
├── kernel/                       # Core OS & IPC abstraction
│   └── include/apx/kernel/       # uBus lock-free ring buffer pub/sub, Task, Mutex, Timer
│
├── hal/                          # Hardware Abstraction Layer
│   ├── include/apx/hal/          # Pure virtual interfaces (UART, SPI, I2C, CAN, GPIO, PWM)
│   ├── linux/                    # POSIX implementation
│   └── stm32h7/                  # Embedded STM32H7 / Zephyr HAL
│
├── drivers/                      # Device Drivers
│   ├── imu/                      # ICM-42688-P, ICM-42605, ICM-20689, BMI088, BMI270
│   ├── baro/                     # MS5611, BMP388
│   ├── mag/                      # RM3100, IST8310, LIS3MDL
│   ├── gps/                      # u-blox M9, M10, ZED-F9P RTK
│   ├── battery/                  # INA226 I2C power monitor, Analog divider
│   ├── esc/                      # DShot 150/300/600/1200 & PWM backends
│   ├── rc_input/                 # S.BUS and CRSF / ExpressLRS decoders
│   ├── servo/                    # 16-channel servo controller
│   └── pump/                     # Agricultural spray pump & flow monitor
│
├── modules/                      # Autopilot Subsystems
│   ├── sensor_manager/           # 4-way redundancy voting & health scoring
│   ├── calibration/              # Guided Level Accel, Still Gyro, 2-axis Mag
│   ├── estimator/
│   │   ├── ekf3/                 # Aerospace 24-state Extended Kalman Filter
│   │   └── filters/              # 2nd-order Butterworth & Dynamic RPM Notch
│   ├── flight_control/           # PID rate, quaternion attitude, position controllers
│   ├── modes/                    # Stabilize, AltHold, PosHold, Auto, RTL, Spray, ZigZag
│   ├── rc_manager/               # Channel mapping, expo, deadbands, mode select
│   ├── safety/                   # Pre-flight check, multi-tier failsafe, watchdog
│   ├── params/                   # Parameter management engine & persistence
│   └── gcs/                      # MAVLink v2 handler & network router
│
├── sitl/                         # Simulation Infrastructure
│   ├── physics/                  # 6DOF RK4 rigid body dynamic model & wind simulation
│   ├── sensor_models/            # Realistic noisy IMU, Baro, GPS, Mag models
│   ├── gazebo_plugin/            # Gazebo Harmonic system plugin with visual indicators
│   ├── models/                   # SDF vehicle models (Quad X, Hex X), windsock & trees
│   └── sim_vehicle.py            # Unified Python simulation launcher
│
├── tools/                        # Utility & Tuning Scripts
│   ├── apx_console.py            # Headless MAVLink telemetry monitor
│   └── apx_param.py              # Parameter export, import, and diff utility
│
├── tests/                        # Automated Verification Suite
│   ├── unit/                     # GoogleTest C++ unit tests
│   └── run_test_suite.py         # Unified test executor & Markdown/JUnit reporter
│
└── docs/                         # Comprehensive Documentation
    ├── parameters/               # Complete Parameter Reference (150+ params)
    ├── simulated_sensors.md      # Sensor noise & environmental modeling guide
    └── TESTING_AND_CI_RELEASE_GUIDE.md # Local testing & CI/CD deployment guide
```
