# Supported Flight Modes & Navigation Logic

> Moved from the top-level README. Flight modes, navigation behaviour and the supported MAVLink mission commands.


## Flight Mode Summary

| Mode Name | Custom ID | GPS Required | Position Lock | Description & Pilot Experience |
|---|---|---|---|---|
| **`STABILIZE`** | `0` | No | No | Manual pilot control with automatic self-leveling. Throttle directly commands collective thrust. |
| **`ALT_HOLD`** | `2` | No | Altitude Only | Automatic altitude hold. Roll/pitch control tilt; throttle stick centered maintains current height. |
| **`AUTO`** | `3` | **Yes** | 3D Trajectory | Autonomous execution of pre-programmed MAVLink missions and condition commands. |
| **`GUIDED`** | `4` | **Yes** | 3D Position | "Point-and-click" interactive flight from GCS (Takeoff, Go-To-Location, Reposition). |
| **`LOITER`** | `5` | **Yes** | 3D Position | Automatic 3D position and altitude hold. Deflecting sticks nudges position with smooth deceleration. |
| **`RTL`** | `6` | **Yes** | 3D Position | Return-to-Launch. Climbs to `RTL_ALT`, flies straight home, loiters, and auto-lands. |
| **`LAND`** | `9` | Optional | Descent | Stabilized vertical descent with forward braking and optional joystick repositioning. |
| **`POS_HOLD`** | `16` | **Yes** | 3D Position | Hybrid mode: behaves like Stabilize when sticks are moved, locks 3D position when sticks center. |
| **`BRAKE`** | `17` | **Yes** | 3D Position | Immediate emergency stop. Applies `BRAKE_ACCEL` to bring the vehicle to an instant hover. |
| **`AGRI_SPRAY`**| `100` | **Yes** | 3D Position | Precision spraying mode with speed-proportional chemical pump dosing. |
| **`AGRI_ZIGZAG`**| `101` | **Yes** | 3D Position | Autonomous back-and-forth agricultural field coverage between points A and B. |

---

## Autonomous Navigation, Yaw & Cornering Logic

APX incorporates an advanced **S-curve and Jerk-Limited Path Tracker** (`modules/modes/path_tracker.cpp`) that eliminates aggressive waypoint overshoot:

1. **Curvature-Continuous Corner Blending (`WPNAV_BLEND = 1`)**:
   - Instead of sharp circular cuts or abrupt stops, APX blends fly-through waypoints using spiral-arc-spiral curves.
   - Lateral acceleration smoothly ramps in and out at no more than `WPNAV_JERK` (default $5.0\text{ m/s}^3$).
2. **Turn-Speed Deceleration Limiting**:
   - The path generator evaluates the turn angle between consecutive waypoints.
   - For sharp turns (e.g. $90^\circ$ or $180^\circ$ switchbacks), the cruise velocity is automatically capped before the corner so the vehicle stays safely within `WPNAV_RADIUS` without swinging wide.
3. **Flexible Heading Behaviors (`WP_YAW_BEHAVIOR`)**:
   - `0`: **Constant Heading** — Drone holds a constant heading angle (set by `AUTO_YAW_HEAD`). If the next waypoint is to the side, the drone slides sideways while maintaining its orientation.
   - `1`: **Face Next Waypoint** — Nose automatically turns to face the approaching waypoint.
   - `2`: **Face Next Waypoint Except RTL** (Default) — Nose faces next waypoint during mission legs, but holds heading during RTL return.
   - `3`: **Along Course** — Nose continuously tracks the tangent of the flight path.
   - `4`: **Fixed / Condition Yaw** — Heading is commanded exclusively by `MAV_CMD_CONDITION_YAW`.

---

## Precision Land Mode & Manual Repositioning

Traditional autopilots often start vertical descent at the exact moment a `LAND` command is received, causing the drone to drift down diagonally if it had forward momentum. APX introduces two safety enhancements:

1. **Active Forward Velocity Braking**:
   - Upon entering `LAND`, APX applies horizontal deceleration based on `BRAKE_ACCEL` to bring horizontal speed to zero.
   - The landing point is locked **where the vehicle comes to a complete stop**, ensuring a perfectly vertical touchdown.
2. **Interactive Manual Repositioning**:
   - During descent in `LAND`, the pilot can deflect the roll and pitch sticks to nudge the vehicle horizontally up to `LAND_REPOS_SPEED` (default $1.5\text{ m/s}$) to steer clear of obstacles, puddles, or uneven ground.
   - Yaw stick enables rotating the aircraft heading to face into the wind for a safer landing.
3. **Two-Stage Descent Speed Profile**:
   - Above `LAND_ALT_LOW` (default $10\text{ m}$), the drone descends at `LAND_SPEED_HIGH` (or `WPNAV_SPEED_DN`, $1.5\text{ m/s}$).
   - Below `LAND_ALT_LOW`, descent smoothly slows down to `LAND_SPEED` (default $0.5\text{ m/s}$) for gentle ground contact.

---

## Agricultural Spraying & ZigZag Modes

Tailored for commercial spraying multirotors:
- **Automatic Pump Dosing (`SPRAY_PUMP_RATE`)**: Regulates spray pump PWM output proportional to ground speed ($10\%$ pump duty per $1\text{ m/s}$ ground speed).
- **Auto Boundary Cutoff**: Stops the spray pump whenever the drone slows down below `SPRAY_SPEED_MIN` ($1.0\text{ m/s}$) or enters a turn leg.
- **Pilot Altitude Override in `AGRI_ZIGZAG`**: While the drone flies automated parallel swaths, the pilot can adjust flight altitude via the throttle stick in real time without disengaging autonomy.

---

# Supported MAVLink Mission & Condition Commands

APX supports standard MAVLink mission protocols for autonomous flight plans:

| MAVLink Command | ID | Parameters & Mappings | Behavior in APX Firmware |
|---|---|---|---|
| **`MAV_CMD_NAV_WAYPOINT`** | `16` | **p1**: Hold time (s)<br>**p2**: Acceptance radius (m)<br>**p3**: Pass radius (m)<br>**p4**: Yaw angle (deg)<br>**p5..7**: Lat, Lon, Alt (m) | Flies to targeted 3D coordinate. Uses S-curve velocity profiling. If `p2 = 0`, falls back to `WPNAV_RADIUS`. |
| **`MAV_CMD_NAV_TAKEOFF`** | `22` | **p7**: Target altitude (m) | Commands vertical climb to target altitude above home at `WPNAV_SPEED_UP` rate. |
| **`MAV_CMD_NAV_LAND`** | `21` | **p5..7**: Lat, Lon, Alt (optional) | Safely brings horizontal velocity to a stop, locks touchdown position, and executes stabilized descent. |
| **`MAV_CMD_NAV_RETURN_TO_LAUNCH`** | `20` | None | Climbs to `RTL_ALT` (default $15\text{ m}$), flies straight to home coordinates, and auto-lands. |
| **`MAV_CMD_CONDITION_YAW`** | `115` | **p1**: Target angle (deg)<br>**p2**: Turn rate (deg/s)<br>**p3**: Direction (-1=CCW, 1=CW)<br>**p4**: 0=Absolute, 1=Relative | Rotates the drone to the target heading at the specified turn rate **before advancing to the next mission item**. Features smooth deceleration to prevent overshoot, and locks heading for subsequent legs. |
| **`MAV_CMD_CONDITION_CHANGE_ALT`** | `113` | **p1**: Climb/descent rate (m/s)<br>**p7**: Finish altitude (m) | Suspends waypoint navigation until the vehicle climbs or descends to the target altitude. |
| **`MAV_CMD_DO_CHANGE_SPEED`** | `178` | **p1**: Speed type (0=Airspeed, 1=Groundspeed)<br>**p2**: Target speed (m/s, or `-2` to reset) | Adjusts the horizontal cruise speed on the fly during mission execution. |
| **`MAV_CMD_DO_SET_SERVO`** | `183` | **p1**: Channel (1 - 16)<br>**p2**: PWM value (800 - 2200 µs) | Directly sets auxiliary PWM output (e.g. Channel 9 controls the chemical spray pump). |
| **`MAV_CMD_DO_CHANGE_ALTITUDE`** | `186` | **p7**: Target altitude (m) | Adjusts mission altitude while maintaining current flight progression. |
| **`MAV_CMD_DO_SPRAYER`** | `216` | **p1**: 0=Disable, 1=Enable | Toggles the automated crop sprayer system. |
| **`MAV_CMD_DO_SET_MODE`** | `176` | **p1**: Base mode<br>**p2**: Custom mode number | Changes the active flight mode via MAVLink. |
| **`MAV_CMD_DO_SET_HOME`** | `179` | **p1**: 1=Current position, 0=Use p5..7<br>**p5..7**: Lat, Lon, Alt MSL (m; NaN keeps the current home altitude) | Moves home, the point RTL and mission RTL items return to; takes effect at once, also in flight. Accepted as COMMAND_LONG or COMMAND_INT (exact lat/lon). Kept across arming and landing until reboot. Refuses invalid coordinates (`DENIED`) and "current position" without a fix (`FAILED`). Confirmed by `HOME_POSITION` (1 Hz). |
| **`MAV_CMD_COMPONENT_ARM_DISARM`** | `400` | **p1**: 0=Disarm, 1=Arm<br>**p2**: 21196 (Force flag) | Arms or disarms the multirotor motors following safety checks. |
| **`MAV_CMD_PREFLIGHT_CALIBRATION`** | `241` | **p1**: Accel cal<br>**p2**: Compass cal<br>**p5**: Gyro cal | Triggers DJI-style guided sensor calibration routines. |
