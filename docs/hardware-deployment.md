# Hardware Setup & Calibration Guide

This guide walks you through setting up **Go2-SkyDive** on your own **Unitree Go2** quadruped robot from scratch — from hardware mounting and software installation to camera calibration, read-only verification, and supervised live control.

---

## Step 1: Prepare Hardware & Network

You will need:

1. **Unitree Go2** (EDU / developer edition with Ethernet access to the robot's DDS network and physical remote controller).
2. **Onboard companion computer** running Ubuntu + ROS 2 (for example, a Jetson Orin NX mounted on the Go2 back rail and wired to the Go2 internal Ethernet interface).
3. **Intel RealSense D435 or D435i** rigidly mounted facing forward on the robot chassis and connected to the companion computer via a **USB 3.0** cable.
4. **Operator desktop / laptop** (Windows, macOS, or Linux) with Chrome or Edge and an OpenSSH client to access the onboard services over SSH port forwarding.

Verify that your operator PC can SSH into the companion computer and that the companion computer can receive ROS 2 topics from the Go2:

```bash
ssh <user>@<robot-ip>
lsusb | grep -Ei "realsense|D435"
```

---

## Step 2: Install Onboard Software Dependencies

Run the following steps on the onboard companion computer (e.g., Jetson Orin NX):

### 2.1 System Packages (ROS 2, Unitree SDK2 & RealSense)

1. Install **ROS 2** (e.g., Foxy or Humble) with `rmw_cyclonedds_cpp` and build the Unitree ROS 2 message packages (`unitree_go`, `unitree_api`) in your ROS workspace.
2. Configure CycloneDDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` and `CYCLONEDDS_URI`) to bind to the Ethernet interface connected to your Go2 (e.g., `eth0` or `eth10`).
3. Install **Intel `librealsense2` C++ SDK** (headers and `librealsense2.so` under `/usr/local/lib` or system library path) and a C++17 compiler (`g++`).

### 2.2 Python Environment

Clone this repository onto the onboard computer and install the Python dependencies into a virtual environment (inheriting system ROS 2 packages via `--system-site-packages` if your ROS 2 Python bindings are installed globally):

```bash
git clone https://github.com/JingrongZheng/Go2-SkyDive.git
cd Go2-SkyDive
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r robot_bridge/requirements.txt
```

### 2.3 Compile the Native D435 Capture Library

`robot_bridge/front.py` reads aligned 640 × 480 @ 30 fps BGR8 + metric depth frames from a lightweight C++ shared library (`libgo2_d435.so`) compiled from [`robot_bridge/d435.cpp`](../robot_bridge/d435.cpp):

```bash
cd robot_bridge
g++ -O2 -std=c++17 -fPIC -shared d435.cpp -o libgo2_d435.so -L/usr/local/lib -lrealsense2
```

Verify that your D435 opens and streams cleanly (make sure no other camera process is currently holding the device):

```bash
python3 -B test_front.py
```

---

## Step 3: Configure ROS 2 Interfaces & Safety Gate

Before launching the bridge, make sure your onboard ROS 2 environment provides the topics and helper modules expected by `robot_bridge`:

### 3.1 Required ROS 2 Topics

| Topic | Message Type | Used By |
| --- | --- | --- |
| `/utlidar/robot_odom` | `nav_msgs/msg/Odometry` (`odom` → `base_link`) | `bev.py` |
| `/utlidar/cloud` | `sensor_msgs/msg/PointCloud2` (`utlidar_lidar`) | `bev.py` |
| `/sportmodestate` | `unitree_go/msg/SportModeState` | `trial.py` |
| `/lowstate` | `unitree_go/msg/LowState` | `trial.py` |
| `/wirelesscontroller` | `unitree_go/msg/WirelessController` | `trial.py` |
| `/api/sport/request` | `unitree_api/msg/Request` (publisher) | `trial.py --live` |

### 3.2 Onboard Helper Modules

Make the following modules importable on your `PYTHONPATH` before starting the corresponding services:

- **`local_bev`** (required by `bev.py`): provides `transform_utlidar_to_base(points)` and `UTLIDAR_T_BASE_FROM_CLOUD` to transform raw lidar clouds into `base_link`.
- **`classic_move`** (required by `trial.py --live`): provides `ros_classic_move(node, pub, fault_fn)` for issuing velocity commands on `/api/sport/request`.
- **MPPI tracker** (required by `navigation.py` when running `trial.py --live`): `navigation.py` loads `MppiPathTracker`, `PoseVelocityEstimator`, and `config/relative_mppi.json` from `~/go2-dialogue/shared/lightnav`. Place your tracker implementation there (or adjust the import path to match your local navigation stack).

### 3.3 Independent RC Takeover Guard

For safety, `trial.py` checks `systemctl --user is-active go2-rc-guard go2-dialogue` every 0.5 s and only permits arming when:

- **`go2-rc-guard`** is `active` — an independent user service that monitors `/wirelesscontroller` and creates `/tmp/go2_rc_takeover` whenever the physical RC sticks are moved (latched until explicitly released via the RC).
- **`go2-dialogue`** is `inactive` — ensuring no other high-level motion daemon publishes conflicting commands to `/api/sport/request` at the same time.

Set up your RC takeover guard service and stop any other autonomous motion services before live testing.

---

## Step 4: Calibrate Your D435 Camera Mount

Every custom bracket places the D435 at a slightly different offset and pitch angle. Update the camera-to-body extrinsics in [`robot_bridge/providers.js`](../robot_bridge/providers.js) to match your own physical mount:

```js
const DEFAULT_CAM_OFFSET_M = Object.freeze([0.30, 0, 0.098]); // [forward, left, height_above_odom_base] in metres
const DEFAULT_CAM_ELEVATION_DEG = -10.4;                      // pitch relative to horizontal (negative = tilted down)
```

How to measure and tune these values:

1. Measure the approximate position of the D435 optical center relative to `base_link` (`+x` forward, `+y` left, `+z` upward offset added to the odometry body height `odom.height`) and downward tilt angle in degrees.
2. Start the system in **read-only preflight mode** (Step 5 below) with the Go2 standing on a flat floor.
3. Place a tape mark at known distances (e.g., 1.0 m and 2.0 m directly ahead of the robot).
4. Drag a box over the floor around each mark in the browser console. The status bar displays projected `forward`, `left`, and signed `height` above ground (`离地`).
5. Adjust `DEFAULT_CAM_OFFSET_M` and `DEFAULT_CAM_ELEVATION_DEG` until flat-floor clicks read within `±2 cm` of `0.0 cm` height and match your measured horizontal distances.

> **Note**: Fixed effective extrinsics assume a level standing stance; slopes or crouching stances introduce projection bias.

---

## Step 5: Run Read-Only Preflight & Verify Perception

Always verify perception and safety gates **before** enabling motion.

### 5.1 Run the Preflight Check Script

```bash
bash robot_bridge/nx_preflight.sh
```

Confirm that the D435 USB device, ROS 2 topics, and `go2-rc-guard` status look healthy, and that ports `4174`, `4175`, `4176`, `4177` are free.

### 5.2 Start the Four Onboard Services (Loopback Only)

All services bind exclusively to `127.0.0.1` so they are never exposed directly to the network:

| Terminal | Command | Port | Role |
| --- | --- | --- | --- |
| 1 | `python3 robot_bridge/front.py --host 127.0.0.1` | `4174` | D435 RGB-D HTTP stream (`/`, `/frame.jpg`, `/rgbd`, `/status`) |
| 2 | `python3 robot_bridge/bev.py` | `4175` | ROS 2 ground-separated 6 m × 6 m BEV map (`/`, `/data`) |
| 3 | `python3 robot_bridge/console.py` | `4176` | Unified hardware web console (`/`) |
| 4 | `python3 robot_bridge/trial.py` *(no `--live`)* | `4177` | Read-only preflight control bridge (`/trial`) |

### 5.3 Open the Console via SSH Port Forwarding

From your operator PC, forward ports `4176` and `4177`:

```bash
ssh -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:4176:127.0.0.1:4176 \
  -L 127.0.0.1:4177:127.0.0.1:4177 \
  <user>@<robot-ip>
```

Open `http://127.0.0.1:4176/` in Chrome or Edge and verify:

- Live D435 image updates smoothly and camera FOV cone appears on the right-hand BEV map.
- Heading-up BEV map shows blue-gray observed ground, orange 20 cm inflation, red obstacles, and black unknown cells.
- Moving the physical RC controller immediately switches the header badge to RC takeover latched.
- Dragging a box on the floor displays metric `forward`, `left`, and `height` in read-only calibration mode (press `Esc` to clear).

*(Optional)* Forward `4174` or `4175` as well if you want to inspect the standalone camera page (`http://127.0.0.1:4174/`) or standalone BEV page (`http://127.0.0.1:4175/`).

---

## Step 6: Enable Supervised Live Control & MPPI Navigation

Once preflight and calibration are verified, keep the physical remote controller in hand, clear the area around the robot, and restart `trial.py` with `--live`:

```bash
python3 robot_bridge/trial.py --live
```

How live control works in the console (`http://127.0.0.1:4176/`):

- **Arming**: The bridge always starts disarmed. Click **聚焦控制台** (*Focus Console*), confirm the status is clear of faults and RC takeover, then click the top-right **启用驾驶与导航** (*Enable Drive & Nav*). Only one browser window can own control at a time (`trial.py` enforces an exclusive lock at `~/.go2-trial.lock`).
- **Driving**: Use `W`/`S` (30 cm), `Q`/`E` (20 cm), `A`/`D` (15°), `↺90°`/`↻90°` (90°), or `Shift` + direction for 2.5 s timed motion. Switch between Normal (`0.25 m/s, 0.30 rad/s`) and Fast (`0.40 m/s, 0.60 rad/s`) gears while idle.
- **RGB-D & BEV Navigation (MPPI)**:
  - Drag a box on the RGB floor view or click an observed free (blue-gray) cell on the BEV map within `0.35–2.8 m`.
  - The target and its 12 cm arrival disk must lie entirely in observed free space; ground height must be within `±5 cm`.
  - Side/rear BEV goals first align heading in place via MPPI before moving forward.
  - Speed is capped at `0.30 m/s` linear and `0.50 rad/s` angular (independent of drive gear), with a 45 s task deadline.
  - Camera selections older than `1.5 s` or with odometry sync error `> 180 ms` are rejected; slow drags while stationary are revalidated against a fresh frame before dispatch.
- **Stopping & Safety**:
  - Press `Space` (or click **停止**) to halt motion immediately while keeping control armed.
  - Click **退出驾驶与导航** to disarm control completely.
  - Window blur, heartbeat lapse (`350 ms`), stale sensors, hold lease timeout (`300 ms`), or blocked paths halt motion and pause control without replaying queued commands.
  - Physical RC takeover, WebSocket disconnect, ownership check failure, or brake watchdog loss revokes ownership immediately. In `--live` mode, an isolated `brake_watch` process automatically publishes emergency stop (`api_id=1003`) if the motion loop stalls while moving.

---

## Step 7: Offline Regression Testing

You can validate changes on any development machine without connecting a robot:

```bash
npm test
python3 -B -m unittest discover -s robot_bridge -v
npm run smoke
```

- `npm test` tests control arbitration, simulator physics/costmap, RGB-D back-projection, and hardware provider math.
- `unittest discover -s robot_bridge` tests ground-separated BEV mapping, near-body low-singleton filtering, hardware console isolation from simulator code, MPPI safety checks, and `Gate`/`Bridge` state transitions.
- `npm run smoke` launches an isolated Playwright browser session against local simulation, WebSocket simulation, and a mocked hardware bridge.
