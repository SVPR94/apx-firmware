# Pre-Flight Checks & Sensor Calibration

> Moved from the top-level README. See also [calibration_guide.md](calibration_guide.md).


## DJI-Style Simple Sensor Calibration

Traditional autopilot calibrations requiring tumbling the aircraft 360 degrees on all axes are impractical for large agricultural drones. APX provides guided calibrations:

1. **Level Accelerometer Calibration**:
   - Place drone on a flat, level surface.
   - In APX Flight Manager / GCS, send MAVLink command `MAV_CMD_PREFLIGHT_CALIBRATION` with param1 = 1 (or click **Calibrate Accelerometer**).
   - APX samples gravity vector for 3 seconds, determines static offsets, and locks reference. Done.
2. **Stationary Gyroscope Calibration**:
   - Drone must remain completely still for 2 seconds.
   - Gyro biases are averaged and nullified. If movement ($>0.05\text{ rad/s}$) is detected, the test safely aborts.
3. **Compass Calibration**:
   - Slowly rotate the vehicle in a single horizontal circle ($360^\circ$ yaw) over 15 seconds.
   - APX performs an automated ellipsoid fit to calculate hard-iron offsets without needing vertical tumbling.
