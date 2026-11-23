# Connecting Ground Control Stations (GCS)

> Moved from the top-level README. Ports and steps for connecting APX Flight Manager or another MAVLink ground station.


APX implements standard **MAVLink v2** communication compatible with all major GCS suites.

## Communication Ports & Telemetry

| Protocol | Address / Interface | Port | Purpose |
|---|---|---|---|
| **UDP** | `127.0.0.1` | **`14550`** | Standard GCS telemetry broadcast (GCS default discovery) |
| **TCP** | `127.0.0.1` | **`5760`** | Primary reliable telemetry link / GCS connection |
| **TCP** | `127.0.0.1` | **`5761` - `5763`** | Additional concurrent telemetry taps (companion computer / logging) |
| **UART** | `/dev/ttyUSB0` (or `ttyAMA0`) | Baud `57600` / `115200` | Real hardware telemetry radios (SiK, Holybro, RFD900) |

---

## APX Flight Manager Setup

1. Start **APX Flight Manager**.
2. APX Flight Manager **automatically listens on UDP port 14550**. Once you launch `sim_vehicle.py`, GCS connects automatically within 2 seconds.
3. If auto-connection is disabled:
   - Navigate to **Application Settings** $\rightarrow$ **Comm Links**.
   - Click **Add**: **Type**: `UDP`, **Port**: `14550`.
   - Click **Connect**.
4. The Primary Flight Display (PFD) will immediately indicate live artificial horizon, compass heading, GPS satellites, battery status, and flight mode.

---

## Ground Control Station Setup

1. Start Ground Control Station.
2. In the top-right connection dropdown:
   - Select **UDP**.
   - Click **Connect**.
   - When prompted for the local port, enter: `14550`.
3. Ground Control Station will download the parameter table from APX.
4. Open the **Flight Data** tab to view live telemetry or **Config/Tuning** $\rightarrow$ **Full Parameter List** to adjust gains.
