# Autopilot Parameters Reference

> Moved from the top-level README. The full generated table is in [parameters/PARAMETER_REFERENCE.md](parameters/PARAMETER_REFERENCE.md).


APX parameters are stored in non-volatile flash and can be queried or updated via APX Flight Manager, Ground Control Station, or `tools/apx_param.py`.

## Navigation & Waypoint Parameters

| Parameter | Type | Default | Range | Units | Description & Meaning |
|---|---|---|---|---|---|
| **`WPNAV_SPEED`** | FLOAT | `500.0` | 20 - 2000 | cm/s | Maximum horizontal cruise velocity during autonomous missions ($5.0\text{ m/s}$). |
| **`WPNAV_RADIUS`** | FLOAT | `200.0` | 10 - 1000 | cm | Waypoint arrival acceptance radius and maximum allowable corner cut distance ($2.0\text{ m}$). |
| **`WPNAV_ACCEL`** | FLOAT | `250.0` | 50 - 1000 | $\text{cm/s}^2$ | Maximum allowable along-track and cornering acceleration ($2.5\text{ m/s}^2$). |
| **`WPNAV_JERK`** | FLOAT | `5.0` | 1.0 - 20.0 | $\text{m/s}^3$ | Rate of change of acceleration. Controls how smoothly velocity ramps in and out. |
| **`WPNAV_BLEND`** | INT32 | `1` | 0 - 1 | Bool | `1`: Curvature-continuous spiral blending (smooth turns). `0`: Traditional circular arc. |
| **`WPNAV_SPEED_UP`**| FLOAT | `250.0` | 10 - 1000 | cm/s | Maximum vertical climb rate during waypoint missions ($2.5\text{ m/s}$). |
| **`WPNAV_SPEED_DN`**| FLOAT | `150.0` | 10 - 500 | cm/s | Maximum vertical descent rate during waypoint missions ($1.5\text{ m/s}$). |
| **`BRAKE_ACCEL`** | FLOAT | `250.0` | 50 - 1000 | $\text{cm/s}^2$ | Horizontal deceleration applied when entering `BRAKE` or `LAND` modes. |
| **`LOIT_SPEED`** | FLOAT | `180.0` | 20 - 2000 | cm/s | Maximum horizontal velocity commanded by pilot stick deflection in `LOITER` mode. |

---

## Attitude, Rate & Heading (Yaw) Control

| Parameter | Type | Default | Range | Units | Description & Meaning |
|---|---|---|---|---|---|
| **`WP_YAW_BEHAVIOR`**| INT32 | `2` | 0 - 4 | Enum | Auto yaw mode: `0`=Constant heading, `1`=Face next WP, `2`=Face next WP except RTL, `3`=Along course, `4`=Condition yaw. |
| **`AUTO_YAW_HEAD`** | FLOAT | `-1.0` | -1 - 360 | deg | Fixed heading for `WP_YAW_BEHAVIOR=0`. `-1` maintains the heading angle at mode entry. |
| **`ATC_ANG_YAW_P`** | FLOAT | `4.5` | 1.0 - 12.0 | Gain | Yaw angle P gain (converts heading error to desired yaw rate). |
| **`ATC_RAT_YAW_P`** | FLOAT | `0.600` | 0.01 - 2.0 | Gain | Yaw angular rate PID proportional gain. |
| **`ATC_RAT_YAW_I`** | FLOAT | `0.060` | 0.001 - 0.5 | Gain | Yaw angular rate PID integral gain. |
| **`ATC_RATE_Y_MAX`** | FLOAT | `45.0` | 5.0 - 180.0 | deg/s | Maximum commandable yaw rotation rate ceiling. |
| **`ATC_ANG_RLL_P`** | FLOAT | `4.5` | 1.0 - 12.0 | Gain | Roll attitude angle P gain. |
| **`ATC_ANG_PIT_P`** | FLOAT | `4.5` | 1.0 - 12.0 | Gain | Pitch attitude angle P gain. |
| **`ATC_RAT_RLL_P`** | FLOAT | `0.135` | 0.01 - 1.0 | Gain | Roll angular rate PID P gain. |
| **`ATC_RAT_RLL_I`** | FLOAT | `0.135` | 0.01 - 1.0 | Gain | Roll angular rate PID I gain. |
| **`ATC_RAT_RLL_D`** | FLOAT | `0.0036`| 0.0001 - 0.1 | Gain | Roll angular rate PID D gain. |
| **`ATC_RAT_PIT_P`** | FLOAT | `0.135` | 0.01 - 1.0 | Gain | Pitch angular rate PID P gain. |
| **`ATC_RAT_PIT_I`** | FLOAT | `0.135` | 0.01 - 1.0 | Gain | Pitch angular rate PID I gain. |
| **`ATC_RAT_PIT_D`** | FLOAT | `0.0036`| 0.0001 - 0.1 | Gain | Pitch angular rate PID D gain. |
| **`ANGLE_MAX`** | INT32 | `2500` | 1000 - 4500 | cdeg | Maximum allowable vehicle lean angle ($25.0^\circ$). |

---

## Landing & Return to Launch (RTL)

| Parameter | Type | Default | Range | Units | Description & Meaning |
|---|---|---|---|---|---|
| **`RTL_ALT`** | FLOAT | `1500.0` | 0 - 10000 | cm | Return-to-Launch climb altitude ($15.0\text{ m}$). |
| **`LAND_SPEED`** | FLOAT | `50.0` | 30 - 200 | cm/s | Final touchdown descent speed ($0.5\text{ m/s}$). |
| **`LAND_SPEED_HIGH`**| FLOAT | `0.0` | 0 - 500 | cm/s | High-altitude descent speed above `LAND_ALT_LOW` (`0` uses `WPNAV_SPEED_DN`). |
| **`LAND_ALT_LOW`** | FLOAT | `1000.0` | 100 - 10000 | cm | Altitude threshold where descent rate transitions from high to `LAND_SPEED` ($10.0\text{ m}$). |
| **`LAND_REPOS_SPEED`**|FLOAT | `150.0` | 20 - 500 | cm/s | Maximum horizontal velocity allowed during pilot stick repositioning while landing. |
| **`DISARM_DELAY`** | FLOAT | `30.0` | 0 - 127 | s | Automatic motor disarm timeout after landing is confirmed (`0` = disabled). |

---

## Throttle & Hover Position Control

| Parameter | Type | Default | Range | Units | Description & Meaning |
|---|---|---|---|---|---|
| **`MOT_SPIN_ARM`** | FLOAT | `0.10` | 0.0 - 0.30 | Fraction | Motor idle spin throttle percentage when armed ($10\%$) for pilot awareness. |
| **`MOT_THST_HOVER`** | FLOAT | `0.50` | 0.1 - 0.9 | Fraction | Estimated hover thrust baseline. Automatically learned and refined in-flight. |
| **`PSC_POSXY_P`** | FLOAT | `1.0` | 0.1 - 3.0 | Gain | Horizontal position controller P gain (converts position error to velocity). |
| **`PSC_VELXY_P`** | FLOAT | `2.0` | 0.1 - 6.0 | Gain | Horizontal velocity controller P gain. |
| **`PSC_POSZ_P`** | FLOAT | `1.0` | 0.1 - 3.0 | Gain | Vertical altitude position controller P gain. |
| **`PSC_VELZ_P`** | FLOAT | `1.5` | 0.1 - 6.0 | Gain | Vertical climb-rate controller P gain (drives collective thrust correction). |
| **`PILOT_SPEED_UP`** | FLOAT | `250.0` | 50 - 500 | cm/s | Maximum climb rate commanded by pilot stick in `ALT_HOLD` / `LOITER`. |
| **`PILOT_SPEED_DN`** | FLOAT | `150.0` | 50 - 500 | cm/s | Maximum descent rate commanded by pilot stick in `ALT_HOLD` / `LOITER`. |

---

## Agricultural Crop Sprayer

| Parameter | Type | Default | Range | Units | Description & Meaning |
|---|---|---|---|---|---|
| **`SPRAY_ENABLE`** | INT32 | `1` | 0 - 1 | Bool | Master enable for agricultural spraying subsystem. |
| **`SPRAY_PUMP_RATE`**| FLOAT | `10.0` | 0 - 100 | % / (m/s) | Pump output percentage per $1\text{ m/s}$ of horizontal ground speed. |
| **`SPRAY_PUMP_MIN`** | FLOAT | `0.0` | 0 - 100 | % | Minimum pump output fraction while spraying is active. |
| **`SPRAY_SPEED_MIN`**| FLOAT | `100.0` | 0 - 1000 | cm/s | Minimum ground speed required to spray ($1.0\text{ m/s}$). Auto-shuts off below this speed. |
| **`SPRAY_SPINNER`** | INT32 | `1300` | 1000 - 2000 | µs | Centrifugal atomizer / spinner servo PWM duty while spraying. |
| **`SPRAY_PUMP_CH`** | INT32 | `9` | 1 - 16 | Index | Output servo channel mapped to the liquid chemical pump (Default: Aux Channel 9). |
| **`SPRAY_SPIN_CH`** | INT32 | `10` | 1 - 16 | Index | Output servo channel mapped to the droplet atomizer (Default: Aux Channel 10). |
| **`SPRAY_PWM_MIN`** | INT32 | `1100` | 800 - 2200 | µs | Pump motor full-off PWM signal. |
| **`SPRAY_PWM_MAX`** | INT32 | `1900` | 800 - 2200 | µs | Pump motor full-on ($100\%$) PWM signal. |

---

## Safety, Battery & Failsafe

| Parameter | Type | Default | Range | Units | Description & Meaning |
|---|---|---|---|---|---|
| **`ARMING_CHECK`** | INT32 | `1` | 0 - 1 | Bool | `1` enables comprehensive pre-flight sensor checks before allowing arming. |
| **`FS_THR_ENABLE`** | INT32 | `1` | 0 - 3 | Enum | Action on RC signal loss: `0`=Disabled, `1`=RTL, `2`=Land, `3`=Brake. |
| **`FS_GCS_ENABLE`** | INT32 | `1` | 0 - 3 | Enum | Action on GCS telemetry timeout: `0`=Disabled, `1`=RTL, `2`=Land. |
| **`BATT_CAPACITY`** | FLOAT | `5000.0` | 100 - 100000 | mAh | Total battery capacity for state-of-charge tracking. |
| **`BATT_LOW_VOLT`** | FLOAT | `10.5` | 5.0 - 50.0 | Volts | Low battery voltage threshold triggering warnings or RTL. |
| **`BATT_CRT_VOLT`** | FLOAT | `10.0` | 5.0 - 50.0 | Volts | Critical battery voltage threshold triggering emergency landing. |

---

## RC Input & Channel Mapping

| Parameter | Type | Default | Range | Units | Description & Meaning |
|---|---|---|---|---|---|
| **`RCMAP_ROLL`** | INT32 | `1` | 1 - 8 | Channel | Physical RC channel assigned to Roll control. |
| **`RCMAP_PITCH`** | INT32 | `2` | 1 - 8 | Channel | Physical RC channel assigned to Pitch control. |
| **`RCMAP_THROTTLE`**| INT32 | `3` | 1 - 8 | Channel | Physical RC channel assigned to Throttle control. |
| **`RCMAP_YAW`** | INT32 | `4` | 1 - 8 | Channel | Physical RC channel assigned to Yaw control. |
| **`RCn_MIN`** | INT32 | `1100` | 800 - 2200 | µs | Minimum calibrated pulse width for RC Channel $n$ ($n = 1..8$). |
| **`RCn_MAX`** | INT32 | `1900` | 800 - 2200 | µs | Maximum calibrated pulse width for RC Channel $n$. |
| **`RCn_TRIM`** | INT32 | `1500` | 800 - 2200 | µs | Neutral center stick position for RC Channel $n$. |
| **`RCn_DZ`** | INT32 | `30` | 0 - 200 | µs | Center deadzone threshold for RC Channel $n$. |
| **`FLTMODE1..6`** | INT32 | `0` | 0 - 101 | Enum | Flight mode assigned to each position of the 6-position flight mode switch. |

---

## Sensor Redundancy & Calibration

| Parameter | Type | Default | Range | Units | Description & Meaning |
|---|---|---|---|---|---|
| **`EK3_ENABLE`** | INT32 | `1` | 0 - 1 | Bool | Master enable for 24-state EKF3 navigation engine. |
| **`SIM_TRUTH_ALT`** | INT32 | `0` | 0 - 1 | Bool | `0`: Estimator uses baro+IMU (like real hardware). `1`: Uses simulator truth. |
| **`COMPASS_OFS_{X,Y,Z}`**| FLOAT| `0.0` | -2000 - 2000| mGauss | Primary magnetometer hard-iron bias offsets. |
| **`COMPASS_DEC`** | FLOAT | `0.0` | -3.14 - 3.14| rad | Local magnetic declination angle in radians. |
| **`INS_ACCSCAL_{X,Y,Z}`**|FLOAT| `1.0` | 0.8 - 1.2 | Scale | Primary accelerometer orthogonal scaling factor. |
| **`INS_ACCOFFS_{X,Y,Z}`**|FLOAT| `0.0` | -3.5 - 3.5 | $\text{m/s}^2$| Primary accelerometer static zero-gravity bias offsets. |

For detailed low-level documentation on all 150+ internal parameters, see the **[Parameter Reference Guide](parameters/PARAMETER_REFERENCE.md)**.
