# Architecture & Interfaces

This document explains the runtime boundaries, module responsibilities, coordinate conventions, and wire protocols in **Go2-SkyDive** so you can understand, extend, or adapt the console to your own robot setup.

## Runtime Boundaries

| Entrypoint | Loaded Modules | Capabilities |
| --- | --- | --- |
| Offline / Local Simulator (`index.html` or port `4173`) | `index.html`, `core/*`, `sim/engine.js`, `sim/sim-depth.js`, `sim/sim.js` | Offline browser simulation, RGB-D ground drag, BEV navigation, simulated moving obstacle, extended gestures |
| WebSocket Simulator (`/?bridge` on port `4173`) | Same frontend + Node.js WebSocket backend (`/sim` in `server.js`) | Per-connection isolated simulator, 10 Hz costmap & 20 Hz state stream, 600 ms heartbeat timeout |
| Hardware Console (`robot_bridge/console.py`, port `4176`) | `index.html` template + `core/*`, `robot_bridge/providers.js`, `robot_bridge/hardware.js` | Real D435 RGB-D preview, ROS 2 BEV map, `go2-v4` authorized driving, posture actions, and onboard MPPI navigation (accessed over the robot's Wi-Fi link via SSH forwarding) |

- `robot_bridge/console.py` slices `index.html` at the `<!-- adapter -->` marker and injects only `providers.js` and `hardware.js`. Simulator scripts (`sim/*`) are never served or loaded in hardware mode.
- URL query parameters never grant hardware access or authorization.
- Clicking **聚焦控制台** (*Focus Console*) only acquires browser keyboard focus; ownership, takeover latching, and emergency stopping are enforced exclusively on the onboard computer.

## Core Data Flow

1. **`core/console.js`**: Mounts platform-specific UI capabilities, manages keyboard focus detection, maps physical/virtual key events and clickable `<kbd>` buttons, populates drive gears, and builds posture/gesture buttons.
2. **`core/region.js`**: Binds pointer selection on `#selection` to the active camera snapshot, current pose, and costmap. Single click performs read-only measurement; dragging (width ≥ 5 px and height ≥ 5 px) and releasing inside the frame dispatches a validated goal. Active navigation task IDs are forwarded when retargeting mid-route.
3. **`core/rgbd.js`**: Back-projects pixels in the capture frame using camera intrinsics and `bodyFromCamera` extrinsics, checks ground-height tolerance, verifies 4-connected free-space reachability on the 60 × 60 (10 cm/cell) costmap, and enforces clearance across the arrival disk.
4. **`core/control.js` & `core/navigation.js`**: `ControlManager` arbitrates exclusive ownership across drive, action, and navigation executors and blocks new tasks until remote stops are acknowledged and standstill is reported. `NavigationExecutor` manages goal submission, task IDs, map freshness (400 ms), and the 45 s timeout.

## Execution Backend Contract

Navigation backends (`SimNavigationBackend` in `sim/engine.js` or custom hardware adapters) implement:

- `reachable(grid, state, goal)` — verifies whether a goal is reachable on the current costmap.
- `submit(id, goal, replace)` — returns `true` when accepted locally (with `replace=true` for mid-route retargeting).
- `advance(grid, state, task, now)` — returns a terminal status string when finished/blocked, or `undefined` while running.
- `requestStop(id)` — initiates cancellation. Only synchronous simulation backends (`synchronous = true`) complete immediately; asynchronous backends must confirm via `stopAcknowledged(id) === true` alongside `state.fresh === true && state.isStationary === true`.

## Coordinate Conventions

### Simulator (`sim/engine.js`)

- World raster coordinates: `+x` right, `+y` down (metres), heading `a` clockwise from `-y` (up), in radians.
- The UI displays odometry relative to the initial pose (`X` forward, `Y` left, clockwise heading).
- Rolling costmap: 60 × 60 `Uint8Array` (6 m × 6 m at 10 cm/cell), row-major, top-left grid index `floor(pos * 10 + 1e-9) - 30`.
- Cell costs: `0` free, `1–253` inflated (30 cm radius in sim), `254` obstacle, `255` unknown (cells expire after 3 s).

### Real Robot (`robot_bridge/providers.js` & `bev.py`)

- ROS 2 odometry frame (`odom` → `base_link`): `+X` forward at `yaw = 0`, `+Y` left, `yaw` counter-clockwise.
- `BevProvider` converts onboard BEV grids into the console's raster convention by preserving `x`, negating `y`, mapping heading to `π/2 - yaw`, and flipping map rows vertically. `odomGoal()` converts target coordinates back to ROS odometry.
- Hardware BEV cell values: `0` observed ground, `128` 20 cm inflation, `254` obstacle or drop-off, `255` unknown (3 s expiry).

## Perception & Wire Protocols

### `/rgbd` Binary Format (`front.py` & `console.py`)

Served on ports `4174` and `4176` (supports lossless HTTP `gzip` when requested via `Accept-Encoding: gzip`):

```text
[ 4 bytes: uint32 little-endian JSON length N ]
[ N bytes: UTF-8 JSON metadata ]
[ jpeg_bytes bytes: RGB JPEG image (640×480) ]
[ 640 × 480 × 4 bytes: row-major float32 LE optical-Z depth in metres (0 = invalid) ]
```

JSON metadata includes `intrinsics` (`width`, `height`, `fx`, `fy`, `cx`, `cy`, `model` as `rs2_distortion` enum, `coeffs`), `color_ms`, `depth_ms`, `jpeg_bytes`, and `depth: "float32-le-m"`. The `X-Frame` response header carries the onboard monotonic receive timestamp.

### D435 Camera Mount Parameters (`robot_bridge/providers.js`)

Standing-posture effective extrinsics used for RGB-D projection:

- `DEFAULT_CAM_OFFSET_M = [0.30, 0.0, 0.098]` (forward, left, and height added to odometry base height, in metres)
- `DEFAULT_CAM_ELEVATION_DEG = -10.4°` relative to horizontal (camera projection assumes level stance; lidar leveling uses odometry quaternion independently)
- Ground acceptance tolerance during box selection: `±5 cm` (`0.05 m`)

### Ground-Separated BEV & Near-Body Side-Singleton Filter (`robot_bridge/bev.py`)

- Gravity-leveled height bands relative to the floor:
  - Trusted ground: `[-0.10, +0.08] m` within `3.0 m`
  - Obstacles: `[+0.14, +1.40] m` within `8.0 m`
  - Drop-offs / cliffs: `[-2.00, -0.15] m` requiring `≥ 2` points in a cell
  - Self-body exclusion box: `|x| ≤ 0.42 m`, `|y| ≤ 0.26 m`
- **Near-body low singleton filter**: Before rasterization and 20 cm inflation, isolated low points along the sides (`|x| ≤ 0.42 m`, `0.26 m < |y| ≤ 0.36 m`, height `0.14–0.18 m`) without a neighbor within 10 cm, an existing confirmed hit, or a repeat within 10 cm in odometry over the previous 2 frames (≤ 200 ms) do not trigger inflation; their cell is reset to unknown (`255`) until a subsequent direct ground return confirms free space. Drop-off detections are never suppressed. `/data` exposes `side_pending` for diagnostics.

### WebSocket Simulator Protocol (`/sim` on `server.js`)

- Client sends UTF-8 command strings (`常速`, `快速`, `停止`, `接管`, `释放`, `锁定`, `解锁`, `点按:<K>`, `定时:<K>`, `按住:<K>`, `续按`, `松开`, `导航:<x>:<y>`, `改目标:<x>:<y>:<id>`, `切换移动物体`, etc.) and `ping` every 100 ms.
- Server replies `pong`, broadcasts JSON state at 20 Hz and raw 3600-byte `Uint8Array` costmap frames at 10 Hz, and disconnects clients exceeding 600 ms without heartbeat.

### Programmatic Simulator Preview API

In simulator mode, `window.simRGBD` exposes a read-only preview interface using normalized image coordinates `[left, top, right, bottom]` in `[0, 1]`:

```js
const frame = window.simRGBD.capture()
if (frame) {
  const result = window.simRGBD.selectRegion(frame.id, [0.46, 0.76, 0.54, 0.84])
  console.log(result.goal, result.reason)
}
```

`selectRegion` never dispatches motion commands; motion is only triggered by an interactive pointer drag or map click.
