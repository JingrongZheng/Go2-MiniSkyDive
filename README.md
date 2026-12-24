# Go2-MiniSkyDive

[![CI](https://github.com/JingrongZheng/Go2-MiniSkyDive/actions/workflows/ci.yml/badge.svg)](https://github.com/JingrongZheng/Go2-MiniSkyDive/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Node.js](https://img.shields.io/badge/Node.js-22%2B-339933.svg)](package.json)

[English](README.md) | [简体中文](README.zh-CN.md)

A unified web console, offline/networked RGB-D & BEV simulator, and Jetson Orin NX real-robot bridge for operating a **Unitree Go2** quadruped robot via human operators or GUI agents ([MiniSkydive](https://github.com/MiG-NJU/MiniSkydive) / Skydive).

![Simulation Console](docs/assets/preview.png)

## Highlights

- **Single Shared Console (`index.html`)**: Uses one frontend UI and shared `core/` control & geometry modules across offline browser simulation, networked WebSocket simulation, and real-robot hardware — while strictly isolating simulator code from the hardware console.
- **RGB-D Ground Region Navigation & Heading-Up BEV**: Click to measure metric distances, drag on the RGB camera feed to select a ground target, or click observed free cells on the 6 m × 6 m heading-up local costmap. Supports live retargeting while moving.
- **Real-Robot Jetson Orin NX Bridge (`robot_bridge/`)**: Native `librealsense2` C++ aligned RGB-D capture (D435/D435i), ROS 2 ground-separated BEV costmap with drop-off & low side-singleton filtering, MPPI local path tracking, exclusive control ownership, heartbeat supervision, and an independent stop-only brake watchdog.
- **Unified GUI Agent Prompts (`prompts/`)**: Single capability-based policy shared by Official Skydive and MiniSkydive (both HTTP and realtime modes) across simulation and real hardware.
- **Zero-Dependency Local Demo**: Open `index.html` directly in a modern browser to test keyboard driving, posture actions, moving obstacles, BEV mapping, and RGB-D region navigation without installing packages.

## System Architecture

```text
                  Human / GUI Agent
                         │
                         ▼
                   GUI Console
                         │
                         ▼
                  ControlManager
                         │
       ┌─────────────────┼─────────────────┐
       ▼                 ▼                 ▼
 DriveExecutor     ActionExecutor    NavigationExecutor
       │                 │                 │
       └─────────────────┼─────────────────┘
                         ▼
                  Robot / Simulator
                         │
       ┌─────────┬───────┴────────┬─────────┐
       ▼         ▼                ▼         ▼
     RGBD      Pose            Costmap    RobotState
    Provider  Provider         Provider   Provider
       │         │                │         │
       └─────────┴────────────────┴─────────┘
                         │
            Unified Perception & Feedback
                         │
                  Back to Core / GUI
```

- **Providers** supply time-stamped observations (`RGB-D`, `Pose`, `Costmap`, `RobotState`).
- **Core (`core/`)** computes targets, validates reachability, and arbitrates exclusive task ownership.
- **Executors** carry out driving, posture/gesture actions, and local navigation without overlapping.

## Quick Start

### 1. Offline Browser Simulator (Zero Dependencies)

Clone or download the repository and open [`index.html`](index.html) directly in Chrome or Edge.

If your browser restricts `file://` access, serve the root directory locally:

```bash
python3 -m http.server 4173 --bind 127.0.0.1
```

Then open `http://127.0.0.1:4173/`.

### 2. Networked WebSocket Simulator (Node.js 22+)

```bash
npm ci
npm test
npm start
```

- **Local browser sim**: `http://127.0.0.1:4173/`
- **WebSocket bridge sim**: `http://127.0.0.1:4173/?bridge` (each WebSocket client gets an isolated simulated robot with 10 Hz lidar costmap frames, 20 Hz state updates, and 600 ms heartbeat supervision)

> **Security**: `server.js` binds to `127.0.0.1` by default and has no authentication or TLS. Do not expose it to public networks. For isolated LAN testing only, run `HOST=0.0.0.0 npm start`.

### 3. Real-Robot Console (Jetson Orin NX)

The hardware stack runs on loopback ports (`4174` camera, `4175` BEV, `4176` console, `4177` control bridge) and is accessed from a desktop browser via SSH port forwarding. See the [Hardware Deployment Guide](docs/hardware-deployment.md) for full setup, preflight checks, and safety procedures.

## Controls & Capabilities

| Feature | Simulator (`4173`) | Hardware Bridge (`4176` / `go2-v4`) |
| --- | --- | --- |
| **Discrete Steps** | `W`/`S` 30 cm, `Q`/`E` 20 cm, `A`/`D` 15°, `↺90°`/`↻90°` 90° | `W`/`S` 30 cm, `Q`/`E` 20 cm, `A`/`D` 15°, `↺90°`/`↻90°` 90° |
| **Timed Motion** | `Shift` + direction (`2.5 s`) | `Shift` + direction (`2.5 s`) |
| **Drive Speed Gears** | Normal `0.25 m/s, 0.30 rad/s` · Fast `0.40 m/s, 0.60 rad/s` | Normal `0.25 m/s, 0.30 rad/s` · Fast `0.40 m/s, 0.60 rad/s` |
| **Posture Actions** | Stand, Sit, Lie Down (`站立`, `坐下`, `趴下`) | Stand, Sit, Lie Down, Rise from Sit (`站立`, `坐下`, `趴下`, `坐姿起身`) |
| **Extended Gestures** | Wave, Nod, Stretch (simulated multi-phase feedback) | Not enabled on hardware |
| **Navigation** | RGB-D drag & BEV click · 4-neighbor BFS + LOS (`≤ 0.30 m/s, 0.50 rad/s`) | RGB-D drag & BEV click · onboard MPPI (`0.35–2.8 m`, `≤ 0.30 m/s, 0.50 rad/s`) |
| **Costmap Inflation** | `30 cm` (6 m × 6 m, 10 cm/cell, 3 s expiry) | `20 cm` (6 m × 6 m, 10 cm/cell, 3 s expiry, ground-separated) |
| **Emergency Stop** | `Space` / Stop button / Simulated RC takeover | `Space` / Stop button / Physical RC takeover + independent brake watchdog |

![Action Library](docs/assets/library.png)

## GUI Agent Integration

A single rule set ([`prompts/go2-common.md`](prompts/go2-common.md)) works for both simulation and real-robot consoles.

- **Official Skydive** (copy prompt to clipboard):
  ```powershell
  python -X utf8 prompts/compose.py | Set-Clipboard
  ```
- **MiniSkydive** (install prompt hooks into your local MiniSkydive checkout):
  ```powershell
  python -X utf8 prompts/install_miniskydive.py "C:\path\to\MiniSkydive-Windows"
  ```

See [GUI Agent Prompts Guide](docs/prompts.md) for details.

## Project Structure

```text
Go2-MiniSkyDive/
├── index.html                   # Shared console entrypoint (offline sim & hardware template)
├── style.css                    # Console UI stylesheet
├── server.js                    # Local HTTP + WebSocket simulator server (port 4173)
├── package.json                 # Node.js package metadata & scripts
├── core/                        # Shared platform-agnostic console & navigation core
│   ├── console.js               # UI mounting, keyboard/click bindings, gear & action controls
│   ├── control.js               # Exclusive task arbitration & remote stop acknowledgement
│   ├── navigation.js            # Costmap validation, arrival-disk checks, NavigationExecutor
│   ├── region.js                # RGB-D pointer drag selection & live preview binding
│   └── rgbd.js                  # Aligned RGB-D back-projection & free-space connectivity
├── sim/                         # Browser & Node.js simulation backend (never loaded on hardware)
│   ├── engine.js                # Warehouse map, 360-ray lidar, rolling costmap, Simulator
│   ├── sim-depth.js             # Synthetic optical-Z depth buffer generator
│   └── sim.js                   # Browser raycaster renderer, HUD, local/WS adapter
├── robot_bridge/                # Jetson Orin NX perception, MPPI navigation & control bridge
│   ├── d435.cpp                 # Native librealsense2 C++ aligned RGB-D capture library
│   ├── front.py / front.html    # D435 HTTP preview & /rgbd binary stream server (port 4174)
│   ├── bev.py / bev.html        # ROS 2 ground-separated BEV costmap server (port 4175)
│   ├── console.py               # Loopback hardware console server (port 4176)
│   ├── trial.py                 # Exclusive go2-v4 WebSocket control & brake watchdog (port 4177)
│   ├── navigation.py            # Onboard MPPI path tracker wrapper & safety checks
│   ├── providers.js             # Hardware BEV, aligned RGB-D & calibration providers
│   ├── hardware.js              # Hardware browser console adapter
│   ├── nx_preflight.sh          # Read-only Jetson Orin NX environment preflight check
│   ├── requirements.txt         # Python dependencies
│   └── test_*.py                # Python unit tests & D435 hardware check
├── prompts/                     # Shared Skydive / MiniSkydive prompt policy & installer
├── tests/                       # Node.js unit test suite
├── scripts/                     # Optional Playwright end-to-end smoke test
└── docs/                        # Technical documentation & UI assets
    ├── architecture.md          # Module interfaces, coordinate frames & wire protocols
    ├── hardware-deployment.md   # Jetson Orin NX setup, preflight, calibration & safety
    ├── prompts.md               # Skydive / MiniSkydive setup instructions
    └── assets/                  # Console screenshots
```

## Testing

```bash
# Node.js unit tests (control arbitration, simulator, RGB-D, hardware providers)
npm test

# Python robot_bridge unit tests (BEV mapping, console isolation, MPPI nav, control gate)
python3 -B -m unittest discover -s robot_bridge -v

# Optional Playwright end-to-end smoke test (requires playwright-core, Edge/Chromium, Python, httpx)
npm run smoke
```

## Safety Notice

- The default entrypoints (`index.html` and `npm start`) operate **only in simulation** and never communicate with robot hardware.
- Hardware control requires explicitly launching `robot_bridge/trial.py --live` on Jetson Orin NX with `go2-rc-guard` active, `go2-dialogue` inactive, and manual arming in the console.
- All hardware services bind strictly to `127.0.0.1` and must only be accessed over trusted SSH tunnels.
- Voice interruption in external agents does **not** automatically trigger an emergency stop; always keep the physical remote controller ready to take over.

## Documentation

- [Architecture & Protocols](docs/architecture.md)
- [Hardware Deployment & Calibration](docs/hardware-deployment.md)
- [GUI Agent Prompts](docs/prompts.md)

## License

This project is licensed under the [MIT License](LICENSE).
