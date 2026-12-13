# AirMouse — Autonomous Indoor Search-and-Mapping Drone

**NIDAR — Team Roxx Air Vehicles**

`airmouse_ws` is a complete ROS 2 workspace for **AirMouse**, an autonomous
indoor search-and-mapping drone built to find and report survivor targets
(`S1`–`S6`) inside a **15 m × 15 m wooden-partition maze**. It maps unknown
indoor space with 2D SLAM, explores it with Wavefront Frontier Detection +
A\*, inspects every detected survivor, and returns home with an A\* path —
streaming telemetry, the live map, detections and MJPEG video to the
**ROXX GCS** ground control station over a 5 GHz offline Wi-Fi link.

This repository **is** the ROS 2 workspace (`airmouse_ws`): clone it, build
it, and run a full mission with one command.

```bash
./run_mission.sh sitl     # full firmware+software simulation — no drone needed
./run_mission.sh hw       # live flight on the real airframe
```

---

## 1. Hardware stack

| Component | Role |
|---|---|
| **Airframe: NIDAR Drone V.6** | 260 mm True-X carbon frame, 4× Ø132 mm prop-ducts, 4-tier stack (see below) |
| **Radxa Dragon Q6A** (Qualcomm QCS6490) | Companion computer running this ROS 2 workspace (WLAN `192.168.0.10`) |
| **Zerodrag Strix H7** (ArduPilot/Copter) | Flight controller — UART `/dev/ttyHS1` @ **921600** baud |
| **55 A 4-in-1 ESC** | Speed controller on the 30.5 × 30.5 mm center stack |
| **T-Motor Velox V2207 V3 1750 KV** ×4 | Propulsion, 5S–6S capable (flown on 6S), 5-inch tri-blades in ducts |
| **6S1P Li-ion battery** | **Trydan Tech 5000T** true-tabless 21700 cells (5000 mAh) — 25.2 V max / 22.2 V nominal / 18.0 V cutoff |
| **OAK-D Lite** (DepthAI, USB 3.1) | Stereo depth + IMU (200 Hz) + onboard Spatial-YOLO; MJPEG video |
| **Holybro H-Flow** (DroneCAN/UART) | Optical flow + downward ToF (0.08–30 m) + 6-axis IMU — EKF flow+ToF fallback (§8a) |
| **Slamtec RPLIDAR C1** | 360° 2D laser (10 Hz, 12 m) on the top deck (damped) → `slam_toolbox` mapping via `sllidar_ros2` |
| **ROXX GCS** (desktop) | Ground control station on the TP-Link Archer C6 LAN (5 GHz offline AP) |
| **TP-Link Archer C6** | Offline 5 GHz Wi-Fi router (no internet) |

### Airframe — NIDAR Drone V.6 (260 mm True-X)

The assembly design (`Drone V.6.f3d/.step/.stl`, engineering drawings and the
260 mm True-X CAD spec live in the team's **"NIDAR Drone"** Google Drive
folder). Key numbers, straight from the spec:

* **Frame:** 260.0 mm diagonal motor-to-motor (True-X), 3 mm 3K carbon base
  plate (223.7 × 223.1 mm), motor centers (±91.92, ±91.92) mm, 30.5 × 30.5 mm
  FC/ESC stack, 16 × 16 mm motor mounts. 5-inch tri-blades inside Ø132 mm
  PETG-CF ducts with 95A TPU bumpers ("crash-proof" shrouds).
* **4-tier stack:** Tier 1 base = power/landing gear (65 mm ground clearance,
  shock-damped skids) · Tier 2 = avionics bay (pitot-cooled chamber with the
  Strix H7 + Radxa Q6A + NVMe, "radax box") · Tier 3 = middle battery deck
  (Z = +41 mm) + nose-mounted OAK-D Lite · Tier 4 = top LiDAR deck
  (Z = +116 mm) on 4× silicone damper balls.
* **Power train:** T-Motor **Velox V2207 V3 1750 KV** (5S–6S) on the
  **55 A 4-in-1 ESC**, **6S1P** pack built on **Trydan Tech 5000T**
  true-tabless 21700 cells (5000 mAh, 25.2 / 22.2 / 18.0 V ≈ 108 Wh),
  12 V buck for the compute/sensor rail. AUW ≈ 1.05 kg with the pack;
  ~4:1 thrust-to-weight on 6S (hover ≈ 26 % throttle); expected mapping
  endurance **27–30 min**.
* **Sensor mounts** (`base_link` = plate center, FLU; these are the defaults
  in `static_tf` and both config files):

  | Sensor | x [m] | y [m] | z [m] | tilt |
  |---|---|---|---|---|
  | RPLIDAR C1 (`laser_frame`) | 0 | 0 | +0.122 | level, on dampers |
  | OAK-D Lite (`oakd_frame`) | +0.062 | 0 | +0.055 | 15° nose-down |
  | H-Flow (ToF/flow, belly) | 0 | −0.026 | −0.03 | lens straight down |

  The 65 mm landing gear + 3 mm plate puts the H-Flow lens ≈ 68 mm above the
  pad — below its 80 mm ToF minimum on the ground (reading is invalid until
  liftoff, by design).
* **Competition envelope (NIDAR 2026, MeitY / Drone Federation of India):**
  15 × 15 m maze, six 2 × 2 m rooms (1 survivor each), corridors ≥ 1 m,
  ceiling **2.438 m** (8 ft) → cruise at 1.5 m, hard cap 2.2 m;
  launch pad 0.61 × 0.61 m; **30 min mission limit** (mission_manager RTLs at
  25 min for a 5-min reserve); strictly autonomous; E-Stop = `kill` (§13).
* **As-built deviations from the CAD BOM** (CAD was drafted with earlier
  choices; the assembly mounts are identical): Strix H7 (not Kakute H7),
  55 A 4-in-1 ESC (not Tekko32 50 A), Velox V2207 V3 1750 KV (not 1800 KV),
  **RPLIDAR C1** on the top deck (not A1 — lighter/smaller, same damper
  deck; `sllidar_ros2` C1 launch, 460800 baud), **Trydan Tech 5000T**
  tabless 21700s for the 6S1P pack (5000 mAh class, as specced), and the
  Holybro **H-Flow** replaces the underside PMW3901 flow sensor (same belly
  mount; H-Flow adds ToF + IMU — see §8a).

## 2. Architecture

```
                       ┌────────────────────────────────────────────────────┐
                       │          Radxa Dragon Q6A  (ROS 2 / this ws)       │
  OAK-D Lite ──USB3.1──▶ oakd_bridge_node ──┬── /oakd/rgb/image_raw ──┐     │
  (stereo+IMU+YOLO)     │  (DepthAI, MJPEG) ├── /oakd/imu              │     │
                        │                    └── /detections (3D)      │     │
  2D LiDAR ────────────▶ (driver) ── /scan                             │     │
                        │                                              ▼     │
                        │  basalt_wrapper_node ── /vio/odom ──▶ wfd_astar_   │
                        │   (Basalt VIO, 6-DoF)  └── /vio/vision_estimate    │
                        │                              planner (WFD + A*)    │
                        │  slam_toolbox  ◀── /scan + odom ── /map ──▶  │    │
                        │                                              ▼    │
                        │                             path_follower_node     │
                        │                            (pure pursuit, /cmd_vel)│
                        │  mission_manager  (IDLE→ARM_TAKEOFF→EXPLORE→       │
                        │   INSPECT→ASTAR_RTL→LAND)  ── /fc/cmd ──▶  │      │
                        │                                              ▼    │
                        │  mavlink_bridge_node ◀══ UART 921600 ══ Zerodrag  │
                        │   SET_POSITION_TARGET_LOCAL_NED / arm / takeoff    │
                        │   VISION_POSITION_ESTIMATE (Basalt → ArduPilot EKF3│
                        │  gcs_telemetry_relay ── UDP JSON ──┐               │
                        └────────────────────────────────────┼───────────────┘
                                                             │ Wi-Fi 5 GHz
                       ┌─────────────────────────────────────▼───────────────┐
                       │  ROXX GCS:  MAVLink udp:…:14550 · telemetry :15000  │
                       │            MJPEG http://…:8080 · map/survivors S1-S6│
                       └─────────────────────────────────────────────────────┘
```

**One stack, two modes.** The node graph is identical in `hw` and `sitl`;
only the transports and sensor back-ends change (see §4):

* **`hw`** — real UART, real OAK-D pipeline, real LiDAR, Basalt VIO.
* **`sitl`** — ArduPilot SITL (`sim_vehicle.py -v ArduCopter`) flies the real
  ArduPilot firmware, while `airmouse_sim` plays the world: a seeded
  15 m × 15 m wooden-partition maze with hidden survivors `S1`–`S6`,
  raycast `/scan`, mock VIO odometry (with drift) and mock Spatial-YOLO
  detections. ROXX GCS connects to SITL at `udp:127.0.0.1:14550`.

## 3. Repository layout

```
airmouse_ws/                      ← this repository (the ROS 2 workspace)
├── README.md
├── run_mission.sh                # single-command launcher: ./run_mission.sh hw|sitl
├── models/
│   ├── README.md                 # model expectations + conversion guide
│   ├── prepare_model.sh          # install / validate / convert soldier_yolov8n.blob
│   └── soldier_yolov8n.blob      # PLACEHOLDER (runs camera-only until replaced)
└── src/
    ├── airmouse_bringup/         # launch + configs (ament_cmake)
    │   ├── config/
    │   │   ├── hardware.yaml     # UART /dev/ttyHS1@921600, OAK-D, LiDAR, 15x15 m
    │   │   ├── sitl.yaml         # SITL UDP ports (14550 GCS / 14551 bridge), maze seed
    │   │   └── slam_toolbox.yaml # lightweight 2D SLAM for the 15x15 m maze
    │   └── launch/
    │       ├── mission.launch.py # master launch: mode:=hw | mode:=sitl
    │       └── static_tf.launch.py
    ├── airmouse_perception/      # ament_python
    │   └── airmouse_perception/
    │       ├── oakd_bridge_node.py     # DepthAI: stereo+IMU+Spatial-YOLO+MJPEG :8080
    │       └── basalt_wrapper_node.py  # 6-DoF /vio/odom + MAVLink VISION_POSITION_ESTIMATE
    ├── airmouse_navigation/      # ament_python
    │   └── airmouse_navigation/
    │       ├── wfd_astar_planner.py    # WFD + cv2.dilate(0.45 m) + A* + smoothing
    │       ├── path_follower_node.py   # pure pursuit → velocity & yaw-rate setpoints
    │       └── mission_manager.py      # IDLE→ARM_TAKEOFF→EXPLORE→INSPECT→ASTAR_RTL→LAND
    ├── airmouse_fc_bridge/       # ament_python
    │   └── airmouse_fc_bridge/
    │       ├── mavlink_bridge_node.py  # pymavlink 2: serial(hw)/UDP(sitl), GUIDED,
    │       │                           #   SET_POSITION_TARGET_LOCAL_NED, vision fwd
    │       └── gcs_telemetry_relay.py  # /map + /survivors(S1-S6) + pose → ROXX GCS
    └── airmouse_sim/             # ament_python
        └── airmouse_sim/
            └── sim_maze_harness.py     # 15x15 m maze GT, raycast /scan, mock VIO+YOLO
```

## 4. Install

Tested with **ROS 2 Humble** (Ubuntu 22.04) on x86-64 dev machines and on the
Radxa Dragon Q6A (Ubuntu 20.04/22.04 images with ROS 2). `jazzy` also works.

```bash
# ROS 2 (skip if already installed): https://docs.ros.org/en/humble/Installation.html
sudo apt update
sudo apt install -y \
  ros-${ROS_DISTRO}-slam-toolbox \
  ros-${ROS_DISTRO}-tf2-ros ros-${ROS_DISTRO}-vision-msgs \
  python3-colcon-common-extensions python3-rosdep \
  python3-opencv python3-numpy tmux

# Python deps (pymavlink for the FC bridge, depthai for the OAK-D Lite)
pip3 install pymavlink depthai

# ArduPilot SITL (sitl mode only)
git clone https://github.com/ArduPilot/ardupilot.git && cd ardupilot
Tools/environment_install/install-prereqs-ubuntu.sh -y
source ~/.profile
# put Tools/autotest on PATH so `sim_vehicle.py` is found:
echo 'export PATH=$PATH:'"$(pwd)"'/Tools/autotest' >> ~/.bashrc
```

ROS packages: `python3-pymavlink` (apt) also satisfies the bridge if you
prefer distro packages.

## 5. Build

```bash
cd airmouse_ws               # the clone of this repository
./run_mission.sh sitl --build   # builds with colcon on first run automatically
# or explicitly:
colcon build --symlink-install --base-paths src
source install/setup.bash
```

## 6. Run a mission

### 6.1 Full simulation — `./run_mission.sh sitl`

No flight hardware required. Everything runs in a `tmux` session
**`airmouse`**:

| window | content |
|---|---|
| `sitl` | `sim_vehicle.py -v ArduCopter --console --map` + MAVProxy fan-out |
| `mission` | `ros2 launch airmouse_bringup mission.launch.py mode:=sitl` |
| `shell` | workspace shell |

MAVProxy UDP fan-out (set up automatically):

| port | consumer |
|---|---|
| **14550** | **ROXX GCS** (MAVLink) |
| 14551 | `mavlink_bridge` (`udpin`) — commands, telemetry, vision forwarding |
| 14552 | `basalt_wrapper` vision link (`udpin`) — direct `VISION_POSITION_ESTIMATE` |
| 14553 | `sim_maze_harness` (`udpin`) — ground-truth pose for the mimic world |

ROXX GCS connections in `sitl`:

* **MAVLink** — `udp:127.0.0.1:14550`
* **Telemetry / map / survivors S1–S6** — `udp:127.0.0.1:15000` (JSON datagrams)
* **MJPEG video** — `http://localhost:8080` (synthetic top-down camera view)

The mission **auto-starts** (`mission_manager.auto_start: true`) and walks the
full loop: takeoff → explore the maze → inspect survivors `S1`–`S6` as the
mock YOLO sees them → A\* return-to-launch → land.

Useful variations:

```bash
SITL_ARGS="--console" ./run_mission.sh sitl          # no MAVProxy map window
./run_mission.sh sitl --fresh                        # kill an old session first
```

### 6.2 Live flight — `./run_mission.sh hw`

Runs on the Radxa Dragon Q6A. **Propellers off for bench tests.**

```bash
# LiDAR driver starts automatically (RPLIDAR C1 via sllidar_ros2).
# Serial device defaults to /dev/ttyUSB0 — override with LIDAR_PORT=... or
# supply your own LIDAR_CMD (anything publishing /scan).
LIDAR_PORT=/dev/ttyUSB0 ./run_mission.sh hw
```

* Flight controller: `/dev/ttyHS1` @ **921600** (`hardware.yaml`)
* OAK-D Lite: full DepthAI pipeline (stereo + IMU + Spatial-YOLO), MJPEG on
  `http://192.168.0.10:8080`
* Basalt VIO: install the `basalt` binary + calibration JSON and point
  `basalt_wrapper.basalt_executable` / `basalt_config` at them (or run
  `basalt_ros` externally and set `input_odom_topic`). Without Basalt the
  wrapper logs **DEGRADED** and integrates IMU — fine for bench tests, not
  for flight.
* ROXX GCS telemetry: `udp://<GCS_IP>:15000` (set `gcs_telemetry_relay.gcs_host`,
  default `192.168.0.20`).
* The mission starts on `ros2 topic pub --once /mission/start std_msgs/Bool "data: true"`
  (`auto_start: false` in `hardware.yaml`).

ROXX GCS MAVLink on hardware: run `mavlink-router` (or `mavproxy.py`) on the
Q6A to fan the UART out to the GCS, e.g. `mavlink-routerd` with:

```ini
[UartEndpoint uart]
Type = Serial
Device = /dev/ttyHS1
Baud = 921600

[UdpEndpoint gcs]
Mode = Eavesdropping
Address = 192.168.0.20
Port = 14550
```

## 7. The autonomy loop

| Stage | Component | Detail |
|---|---|---|
| VIO | `basalt_wrapper_node` | 6-DoF `/vio/odom` + `VISION_POSITION_ESTIMATE` → ArduPilot EKF3 |
| 2D SLAM | `slam_toolbox` | `/scan` + odom → `/map` (`config/slam_toolbox.yaml`, 0.05 m cells) |
| Frontiers | `wfd_astar_planner` | Wavefront Frontier Detection, clusters ≥ 6 cells |
| Safety | `wfd_astar_planner` | `cv2.dilate` circular inflation **0.45 m** around all walls |
| Planning | `wfd_astar_planner` | A\* (octile) to best frontier (`gain = size/(1+dist)`) + LOS smoothing |
| Control | `path_follower_node` | Pure pursuit → body-frame velocity + yaw-rate (`/cmd_vel`) |
| Setpoints | `mavlink_bridge_node` | `SET_POSITION_TARGET_LOCAL_NED` @ 20 Hz (GUIDED mode) |
| Mission | `mission_manager` | `IDLE → ARM_TAKEOFF → EXPLORE → INSPECT → ASTAR_RTL → LAND` |

**INSPECT**: on a fresh Spatial-YOLO hit the drone points the camera at the
victim, approaches to 2.2 m, hovers 5 s, records the survivor (`S1`–`S6` on
`/survivors`) and resumes exploring. **ASTAR_RTL** plans an A\* path *through
the maze* back home instead of ArduPilot RTL (which would fly into walls
indoors).

## 7a. Preflight Home Lock & automated maze entry (`ENTER_MAZE`)

NIDAR missions start on the 2 ft × 2 ft launch pad *outside* the entrance;
the drone must enter, explore, and **exit through the same opening**. The
autonomous flight is started in **three operator steps** (implemented across
this workspace and ROXX-GCS-V.2, identical for SITL (`run_mission.sh sitl`)
and real flight (`run_mission.sh hw`)):

1. **Lock the home position** (GCS, IDLE + disarmed): the operator confirms
   home; the GCS sends
   `{"type": "preflight_home_lock", "confirm_home": true, "takeoff_alt_m": 1.2,
   "require_hflow_lock": true}` (no `entry_forward_m`) on the :8765 WebSocket.
   The relay validates it (rejects when armed / not `IDLE` / H-Flow lock
   unhealthy) and forwards it to `mission_manager`, which stores
   `P_home = (x0, y0, yaw0)` and immediately broadcasts `homeLocked` +
   `homePose` in the telemetry patch.
2. **Give the entry point**: the operator picks the entry distance
   (`entry_forward_m` = 1.0 / 1.5 / 2.0 m forward along yaw0) and confirms;
   the GCS re-sends the same frame with `entry_forward_m`. The mission
   manager keeps the locked home and projects
   `P_entry = (x0 + d·cos yaw0, y0 + d·sin yaw0, yaw0)`, broadcast as
   `entryWaypoint` (rendered on the GCS map as an entry-gate marker
   connected to `P_home`). A one-shot frame with both steps is also
   accepted.
3. **Start the autonomous flight**: `START_MISSION` is rejected unless the
   home is locked **and** the entry point is set (the GCS button also
   requires the H-Flow lock to be green). Then:

   - **`ARM_TAKEOFF`:** climb to 1.2 m AGL and hold at `P_home` (EKF3 +
     H-Flow velocity/ToF aiding).
   - **`ENTER_MAZE`:** verify forward LiDAR (`/scan`, ±30° sector) clearance
     for the entry leg, then command `path_follower` from `P_home` to
     `P_entry`. Within **0.15 m** of `P_entry` the FSM auto-transitions to
     `EXPLORE`. (Without a preflight lock the mission keeps the fallback
     `ARM_TAKEOFF → EXPLORE`.)
   - **`ASTAR_RTL` (exit routing):** A* first to `P_entry` (inside the
     entrance), then the straight exit segment `P_entry → P_home`, then
     `LAND`/`DONE` — the drone exits cleanly through the designated opening.

## 8. ROXX GCS V.2 integration

This workspace is wire-compatible with **[ROXX-GCS-V.2](https://github.com/Aster1145/ROXX-GCS-V.2)**
(Tauri + React desktop GCS). Three live channels:

| Channel | Drone side | GCS side | Notes |
|---|---|---|---|
| **MAVLink 2** | ArduPilot SITL / Strix H7 | *Native Rust backend*, `udp:0.0.0.0:14550` | telemetry @ 20 Hz, arm/mode/land/kill, guided goto — works out of the box in `sitl` |
| **Telemetry WS** | `gcs_telemetry_relay` **`ws://<drone>:8765`** | *MAVLink 2 / ROS 2 WebSocket Bridge*, default `ws://192.168.0.10:8765` | pose, mode, battery, detections, commands |
| **MJPEG video** | `oakd_bridge_node` **`:8080`** | `http://192.168.0.10:8080/stream?topic=/oak/annotated` | default VisionPanel URL, boxes annotated in-stream + drawn client-side |

### WebSocket bridge (port 8765)

The relay accepts **both** GCS protocol adapters — select either
`mavlink_ws_json` (raw JSON) or `rosbridge_v2` in the GCS connection dialog;
the server speaks plain JSON bodies (valid for both) and tolerates rosbridge
`{"op": "subscribe", ...}` frames.

Telemetry patch (5 Hz default, `IncomingTelemetryPatch` schema, ENU —
x East, y North, z Up, `yawRad` CCW from +X):

```jsonc
{"pose": {"x": 1.2, "y": -3.4, "z": 1.5, "yawRad": 1.57,
          "vx": 0.3, "vy": 0.0, "vz": 0.0, "rollDeg": 1.2, "pitchDeg": -0.4},
 "mode": "GUIDED", "armed": true,
 "voltage": 15.8, "current": 4.2, "percentage": 78.0,
 "vioActive": true, "tofRangeM": 1.5, "oakdFps": 19.8,
 "detections": [{"x1": 0.41, "y1": 0.32, "x2": 0.58, "y2": 0.81,
                 "label": "S3", "conf": 0.91, "depthM": 3.2}],
 "statusText": "SURVIVOR CONFIRMED: S2"}
```

Commands accepted (raw `{"type": "MAV_CMD", "command", "params"}` or
rosbridge publishes on `/airmouse/gcs_command`), forwarded to `/fc/cmd`:

| GCS command | Effect |
|---|---|
| `SET_MODE {mode}` | ArduPilot mode (`GUIDED`, `LOITER`, `RTL`, `LAND`, …) |
| `GOTO {x,y,z}` | guided ENU position setpoint (map frame) |
| `HOLD` | `LOITER` station-keeping |
| `LAND` | `LAND` mode descent |
| `ARM` / `ARM_TOGGLE` | arm / disarm (toggle uses live armed state) |
| `KILL` | force-disarm (magic `21196`) + `MAV_CMD_DO_FLIGHTTERMINATION` |
| `MAV_CMD_COMPONENT_ARM_DISARM` | arm/disarm with ArduPilot param semantics |
| `MAV_CMD_DO_FLIGHTTERMINATION` | emergency ESC cut |

### Legacy UDP JSON (port 15000, custom tools)

`gcs_telemetry_relay` still broadcasts `telemetry` and `map` datagrams
(map = slam_toolbox grid, `zlib+base64|int8`, `-1` unknown / `0` free /
`100` occupied, row-major `y*width + x`) to `gcs_telemetry_relay.gcs_host`.
Disable with `udp_enabled: false`.

## 8a. Holybro H-Flow (optical flow + downward ToF) integration

The **Holybro H-Flow** (3-in-1: optical flow + ToF 0.08–30 m + 6-axis IMU,
low-light ready >5 lux with built-in IR LED, 15.2 g) is the flow/rangefinder
sensor this stack and the ROXX GCS are designed around — the GCS parses
`OPTICAL_FLOW` + `DISTANCE_SENSOR` and its `FLOW_TOF_FALLBACK` EKF failover
(Set 1 VIO → Set 2 flow+ToF in low-lux corridors) expects exactly this pair.

**Wiring (to the Zerodrag Strix H7):**

* **DroneCAN (recommended)** — H-Flow CAN → Strix H7 CAN (use a 120 Ω
  terminator at the bus end). Single cable, hot-pluggable.
* **Alternative: UART MAVLink** — H-Flow serial → a free FC UART
  (`SERIALx_PROTOCOL = 2`).

**ArduPilot parameters** (matches the ROXX GCS parameter templates, adapted
for the H-Flow — the GCS ParametersPanel ships the full set):

| Param | H-Flow over CAN | H-Flow over UART | Notes |
|---|---|---|---|
| `FLOW_TYPE` | **6** (DroneCAN) | **5** (MAVLink) | reboot required |
| `RNGFND1_TYPE` | **24** (DroneCAN) | **10** (MAVLink) | reboot required |
| `RNGFND1_ORIENT` | 25 | 25 | downward (PITCH_270) |
| `RNGFND1_MIN_CM` | 8 | 8 | H-Flow min 80 mm |
| `RNGFND1_MAX_CM` | 3000 | 3000 | H-Flow max 30 m (800 = 8 m indoor) |
| `FLOW_FXSCALER` / `FLOW_FYSCALER` | 0 / 0 | 0 / 0 | |
| `FLOW_POS_Z` | measured | measured | sensor Z offset below FC [m] |

EKF3 source sets (GCS failover template — **Set 1 = VIO primary,
Set 2 = flow+ToF fallback**):

```
EK3_SRC1_POSXY=6  EK3_SRC1_VELXY=6  EK3_SRC1_POSZ=2  EK3_SRC1_YAW=6   # VIO + ToF
EK3_SRC2_POSXY=0  EK3_SRC2_VELXY=5  EK3_SRC2_POSZ=2  EK3_SRC2_YAW=0   # Flow + ToF
VISO_TYPE=1  VISO_DELAY_MS=50  VISO_POS_M_NSE=0.15
AHRS_EKF_TYPE=3  COMPASS_ENABLE=0  GPS_TYPE=0
```

**Mounting (NIDAR Drone V.6 belly bay):** underside of the base plate at
(0, −26, −3) mm in plate coordinates (the belly flow-sensor slot), lens
pointing straight down, case arrow = body forward. On Drone V.6 the H-Flow
replaces the originally specced PMW3901 at this mount. The 65 mm landing gear
keeps the lens > 8 cm from the ground the moment the drone lifts — the H-Flow
ToF minimum. `FLOW_POS_Z` ≈ 0.05 m (measure on the built frame). Keep clear
of prop-wash.

**What this workspace does with it:**

* `mavlink_bridge_node` parses `OPTICAL_FLOW` + `DISTANCE_SENSOR` from the FC
  → `/fc/optical_flow` (JSON: quality, flow-compensated m/s) and
  `/fc/rangefinder` (`sensor_msgs/Range`).
* `gcs_telemetry_relay` streams `flowQuality` / `flowVx` / `flowVy` /
  `tofRangeM` to the ROXX GCS (flow gauge + ToF readout light up).
* `sim_maze_harness` mimics the H-Flow in SITL (mock `OPTICAL_FLOW` +
  `DISTANCE_SENSOR` at 10 Hz, quality decaying with height) — so the GCS
  flow/ToF panels and the EKF flow-fusion path can be tested with no hardware.
  To fly the fusion in SITL set `FLOW_TYPE = 5` (MAVLink mock stream) or
  `FLOW_TYPE = 10` (ArduPilot's native simulated flow).

## 9. Key ROS interfaces

| Topic / service | Type | Notes |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | 2D LiDAR (frame `laser_frame`) |
| `/vio/odom`, `/vio/vision_estimate` | `nav_msgs/Odometry` | VIO (ENU, `odom`→`base_link`) |
| `/detections` | `vision_msgs/Detection3DArray` | Spatial-YOLO, frame `oakd_frame` (FLU) |
| `/map` | `nav_msgs/OccupancyGrid` | from `slam_toolbox` |
| `/planned_path`, `/goal`, `/frontiers` | `Path`, `PoseStamped`, `MarkerArray` | planner outputs |
| `/cmd_vel` | `geometry_msgs/Twist` | body-frame velocity + yaw rate |
| `/fc/cmd` | `std_msgs/String` | JSON commands: `arm`, `disarm`, `takeoff`, `mode`, `land`, `rtl`, `yaw`, `goto` |
| `/fc/arm`, `/fc/disarm` | `std_srvs/Trigger` | arming services |
| `/mission/state`, `/survivors` | `std_msgs/String` | JSON state + `S1`–`S6` list |
| `/mission/start` | `std_msgs/Bool` | manual mission start (hw) |
| `/planner/goal` | `geometry_msgs/PoseStamped` | set home goal (ASTAR_RTL) |
| `/follower/enable` | `std_msgs/Bool` | engage/disengage pure pursuit |

## 10. Spatial-YOLO model

`models/soldier_yolov8n.blob` is a **placeholder** so the whole stack runs
with zero downloads. With the placeholder, `oakd_bridge_node.py` runs the
OAK-D pipeline camera-only (stereo + IMU + MJPEG) and logs a warning. Install
a real YOLOv8n blob to enable onboard detections:

```bash
./models/prepare_model.sh /path/to/soldier_yolov8n.blob   # or --from-onnx
./models/prepare_model.sh --check
```

Full conversion walkthrough (blobconverter, OpenVINO 2021.4, 6 SHAVEs):
see [`models/README.md`](models/README.md).

## 11. Configuration reference

Everything lives in `src/airmouse_bringup/config/`:

* **`hardware.yaml`** — UART device/baud, OAK-D rates & model, GCS IP, mission
  timings, planner/follower tuning, static TF geometry.
* **`sitl.yaml`** — SITL UDP port map, maze seed (`sim_maze_harness.maze_seed`,
  deterministic), mock-sensor noise levels, auto-start.
* **`slam_toolbox.yaml`** — 2D SLAM tuned for the 15 m × 15 m maze
  (0.05 m cells, 12 m max range, 0.2 m min travel).

The static transforms (`base_link`→`laser_frame`, `base_link`→`oakd_frame`)
are in `static_tf.launch.py` — edit the XYZ there for your airframe.

## 12. Testing without hardware

All suites are ROS-free (stubbed) and live in `tests/`:

```bash
# pure-algorithm sanity: maze, raycast, WFD, A*, ENU<->NED
python3 tests/smoke_test.py

# ROXX GCS V.2 wire compatibility (WebSocket handshake, commands, MJPEG)
python3 tests/gcs_compat_test.py

# Preflight Home Lock & ENTER_MAZE workflow (unit + FSM scenarios)
python3 tests/fixture.py

# same workflow over a real WebSocket loopback (Node >= 21; needs numpy)
PYTHON=/tmp/venv/bin/python node tests/sync.mjs

# the sim world can run standalone (no SITL) with cmd_vel integration:
ros2 run airmouse_sim sim_maze_harness --ros-args -p pose_source:=cmd_vel \
  -p mode:=sitl --params-file install/airmouse_bringup/share/airmouse_bringup/config/sitl.yaml
```

## 13. Safety notes

* **Props off** for all bench runs. `run_mission.sh hw` commands real arming
  once `/mission/start` is received (and `auto_start` is false on hardware
  for exactly this reason).
* Indoor flight: no GPS. The ArduPilot EKF must be in **non-GPS** nav
  (`EK3_SRC1_POSXY = 6 (External Nav)`, `EK3_SRC1_VELXY = 6`,
  `EK3_SRC1_POSZ = 6` or rangefinder, `EK3_SRC1_YAW = 6 (GPS) / 1` with
  vision yaw). Set `AHRS_EKF_TYPE = 3`, `GPS_TYPE = 0`, `ARMING_CHECK` on.
* Vision input: `VISO_TYPE = 1` is **not** used; we send
  `VISION_POSITION_ESTIMATE` directly (enable `EK3_SRC1_POSXY = 6`).
* Always test `sitl` mode before every flight iteration.

## 14. Troubleshooting

| Symptom | Fix |
|---|---|
| `sim_vehicle.py not found` | add ArduPilot `Tools/autotest` to `PATH` (§4) |
| `/fc/connected` false | check `serial_port`/baud, udev perms (`dialout` group), cable |
| no `/map` | is the LiDAR driver publishing `/scan`? `ros2 topic hz /scan` |
| no detections on hw | run `./models/prepare_model.sh --check`; see `models/README.md` |
| MJPEG 404/port busy | another process owns `:8080`; change `oakd_bridge.mjpeg_port` |
| drone drifts in SITL | normal — mock VIO has intentional drift; tune `odom_drift_per_s` |
| `depthai` import error | `pip3 install depthai`; node degrades to sim-relay instead of crashing |
| tmux session exists | `./run_mission.sh … --fresh` or `tmux kill-session -t airmouse` |

---

*NIDAR — Team Roxx Air Vehicles. Built for autonomous indoor search and
rescue mapping contests. Fly safe.*
