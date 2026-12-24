# Hardware Deployment & Calibration (Jetson Orin NX)

This guide covers building, verifying, and running the `robot_bridge` services on a Unitree Go2 equipped with a Jetson Orin NX and an Intel RealSense D435 / D435i camera.

## Prerequisites

- **Jetson Orin NX** with ROS 2 (e.g., Foxy / CycloneDDS), `unitree_go`, `unitree_api`, `classic_move`, and `local_bev` available in your board environment.
- **Intel RealSense SDK (`librealsense2`)** and a C++17 compiler (`g++`).
- **Python dependencies**: see [`robot_bridge/requirements.txt`](../robot_bridge/requirements.txt) (`aiohttp`, `httpx`, `numpy`, `opencv-python`, `Pillow`).
- **Onboard MPPI tracker**: `robot_bridge/navigation.py` loads `MppiPathTracker`, `PoseVelocityEstimator`, and `config/relative_mppi.json` from `~/go2-dialogue/shared/lightnav`.
- **Independent RC guard**: `go2-rc-guard` must be active (`systemctl --user is-active go2-rc-guard`) and `go2-dialogue` must be inactive before `trial.py` permits arming.

## 1. Environment Preflight (Read-Only)

Run the non-destructive preflight script on Jetson Orin NX to verify user services, RC takeover latch (`/tmp/go2_rc_takeover`), ports, D435 USB presence, and ROS 2 topics:

```bash
bash robot_bridge/nx_preflight.sh
```

## 2. Build the Native D435 Library

Compile [`robot_bridge/d435.cpp`](../robot_bridge/d435.cpp) into `libgo2_d435.so` next to `front.py`:

```bash
cd robot_bridge
g++ -O2 -std=c++17 -fPIC -shared d435.cpp -o libgo2_d435.so -L/usr/local/lib -lrealsense2
```

Verify direct D435 capture (ensure no other process holds the camera):

```bash
python3 -B test_front.py
```

`d435.cpp` opens a single 640 × 480 @ 30 fps BGR8 + Z16 pipeline aligned to the color stream and converts Z16 depths to metric `float32` using the device depth scale. `front.py` publishes samples at up to 12 Hz and clears stale frames if the camera disconnects.

## 3. Start Onboard Services (Loopback Only)

All services bind exclusively to `127.0.0.1`:

| Service | Port | Purpose |
| --- | --- | --- |
| `robot_bridge/front.py` | `4174` | D435 RGB-D preview (`/`, `/frame.jpg`, `/rgbd`, `/status`) |
| `robot_bridge/bev.py` | `4175` | ROS 2 ground-separated 6 m × 6 m BEV map (`/`, `/data`) |
| `robot_bridge/console.py` | `4176` | Unified hardware web console (`/`) |
| `robot_bridge/trial.py` | `4177` | Exclusive `go2-v4` WebSocket control & MPPI bridge (`/trial`) |

1. **Front RGB-D service**:
   ```bash
   python3 robot_bridge/front.py --host 127.0.0.1
   ```
2. **ROS 2 BEV mapping service** (with ROS 2 + CycloneDDS environment sourced):
   ```bash
   python3 robot_bridge/bev.py
   ```
3. **Hardware console server**:
   ```bash
   python3 robot_bridge/console.py
   ```
4. **Control bridge** — start in **read-only preflight mode** first (without `--live`):
   ```bash
   python3 robot_bridge/trial.py
   ```
   When ready for supervised live operation (only after confirming site safety and clear RC takeover state):
   ```bash
   python3 robot_bridge/trial.py --live
   ```

## 4. Connect from Desktop via SSH Tunnel

Forward the loopback ports over SSH (never expose hardware ports directly to LAN or public networks):

```bash
ssh -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:4176:127.0.0.1:4176 \
  -L 127.0.0.1:4177:127.0.0.1:4177 \
  <user>@<nx-host>
```

Open `http://127.0.0.1:4176/` in Chrome or Edge.

For standalone read-only inspection of the camera or BEV stream, you can also forward `4174` (`http://127.0.0.1:4174/`) or `4175` (`http://127.0.0.1:4175/`).

## 5. Read-Only Calibration Preview

Both preflight mode and disarmed `--live` sessions allow safe read-only measurement:

- Keep the robot stationary and click or drag a box on the RGB view.
- The console selects an actual valid depth pixel near the median of the central patch (marked with a cyan ring and white center) and projects its metric `forward`, `left`, and signed `height` above ground without snapping to a free costmap cell.
- Press `Esc` to clear the frozen measurement overlay.
- Fixed effective mount parameters (`[0.30, 0, 0.098]` m, elevation `-10.4°`) live in [`robot_bridge/providers.js`](../robot_bridge/providers.js) and assume level standing posture; slopes or stance changes introduce projection offset.

## 6. Control Arbitration, Navigation & Safety

- **Exclusive ownership**: Only one browser connection may arm the bridge at a time (`trial.py` also holds a flock lock at `~/.go2-trial.lock`). Once armed, ownership persists while idle without an inactivity countdown.
- **Pause vs. Disarm**: Window blur, heartbeat lapse (350 ms), sensor staleness, hold lease timeout (300 ms), or navigation blockage halts motion and pauses control without transferring ownership; recovery never replays old commands. Physical RC takeover, disconnect, ownership check failure, or brake watchdog failure revokes ownership completely.
- **Independent brake watchdog**: In `--live` mode, `trial.py` spawns an isolated `brake_watch` process that publishes emergency stop (`api_id=1003`) if the main motion loop stalls while moving.
- **MPPI navigation constraints**:
  - Range: `0.35–2.8 m`; ground tolerance: `±5 cm`; arrival criterion: `≤ 12 cm`; deadline: `45 s`.
  - Speed limits: `0.30 m/s` linear, `0.50 rad/s` angular (independent of drive speed gear).
  - Target cell and 12 cm arrival disk must be observed free (`cost == 0`). Side/rear clicks on the BEV map first verify in-place heading alignment via MPPI before moving forward.
  - Camera selections older than `1.5 s` or with odometry time-match error `> 180 ms` are rejected. Stationary slow drags are revalidated against a fresh frame before dispatch.
  - Pressing `Space` stops motion while keeping control armed; clicking the top-right **退出驾驶与导航** (*Exit Drive & Nav*) disarms control.

## 7. Offline Regression Testing

Run the full offline regression suite from the repository root (no robot hardware required):

```bash
npm test
python3 -B -m unittest discover -s robot_bridge -v
npm run smoke
```

- `npm test` verifies control arbitration, simulator physics/costmap, RGB-D projection, and hardware provider conversions.
- `unittest discover -s robot_bridge` verifies ground-separated BEV mapping, near-body low-singleton filtering, console isolation from simulator scripts, MPPI navigation checks, and `Gate`/`Bridge` safety states.
- `npm run smoke` runs an isolated Playwright browser test against local simulation, WebSocket simulation, and a mocked hardware bridge.
