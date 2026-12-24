# Go2-SkyDive

[![CI](https://github.com/JingrongZheng/Go2-SkyDive/actions/workflows/ci.yml/badge.svg)](https://github.com/JingrongZheng/Go2-SkyDive/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Node.js](https://img.shields.io/badge/Node.js-22%2B-339933.svg)](package.json)

[English](README.md) | [简体中文](README.zh-CN.md)

A unified web console, offline/networked RGB-D & BEV simulator, and onboard Jetson Orin NX control bridge for operating a **Unitree Go2** quadruped robot with human operators or full-duplex GUI agents such as [MiniSkydive](https://github.com/MiG-NJU/MiniSkydive) and Skydive.

![Simulation Console](docs/assets/preview.png)

## Highlights

- **One Shared Console (`index.html`)**: Uses the same browser interface and `core/` control & geometry modules for offline simulation, networked WebSocket simulation, and real-robot control — while strictly isolating simulator code from the hardware console.
- **RGB-D Ground Region Navigation & Heading-Up BEV**: Click to measure metric distance, drag on the front RGB camera view to pick a ground target, or click observed free cells on the 6 m × 6 m heading-up local costmap. Supports retargeting while moving.
- **Real-Robot Hardware Bridge (`robot_bridge/`)**: Integrates an Intel RealSense D435/D435i (`librealsense2` C++ aligned RGB-D), ROS 2 ground-separated BEV costmap with drop-off & near-body low-singleton filtering, onboard MPPI tracking, exclusive ownership arbitration, heartbeat supervision, and an independent stop-only brake watchdog.
- **Unified GUI Agent Prompts (`prompts/`)**: Provides one capability-based instruction policy and an automated installer for MiniSkydive (both HTTP and realtime modes) and Official Skydive — no separate prompts needed when switching between simulator and hardware.
- **Zero-Dependency Local Sandbox**: Open `index.html` directly in a modern browser to test driving, postures, moving obstacles, BEV mapping, and RGB-D region navigation with zero installation.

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
- **Core** computes targets, validates reachability, and arbitrates exclusive task ownership.
- **Executors** carry out driving, posture/gesture actions, and local navigation without overlapping.

## Quick Start

### 1. Try the Simulator (No Robot Required)

**Option A — Offline Browser Mode (zero dependencies)**

Clone the repository and open [`index.html`](index.html) directly in Chrome or Edge. If your browser blocks local `file://` scripts, serve the folder over localhost:

```bash
python3 -m http.server 4173 --bind 127.0.0.1
```

Then open `http://127.0.0.1:4173/`.

**Option B — Networked WebSocket Mode (Node.js 22+)**

```bash
npm ci
npm test
npm start
```

- Open `http://127.0.0.1:4173/` for the in-browser simulator.
- Open `http://127.0.0.1:4173/?bridge` for the WebSocket simulator (each browser tab gets an isolated robot with 10 Hz costmap frames, 20 Hz state updates, and 600 ms heartbeat supervision).

> **Security**: `server.js` binds to `127.0.0.1` by default and has no authentication or TLS. Do not expose it to public networks. For isolated LAN testing only, run `HOST=0.0.0.0 npm start`.

### 2. Connect a GUI Agent (MiniSkydive / Skydive)

All consoles share one policy file ([`prompts/go2-common.md`](prompts/go2-common.md)).

- **Using [MiniSkydive](https://github.com/MiG-NJU/MiniSkydive)** — install the prompt hooks into your local MiniSkydive source directory (the folder containing `src/`):
  ```powershell
  python -X utf8 prompts/install_miniskydive.py "C:\path\to\MiniSkydive-Windows"
  ```
  Restart MiniSkydive, open the console in your browser, and instruct the agent (e.g., *"Move forward one step and turn right 15 degrees"* or *"Walk to the open space on the right"*).
- **Using Official Skydive** — copy the generated prompt into **Custom instructions**:
  ```powershell
  python -X utf8 prompts/compose.py | Set-Clipboard
  ```

See [GUI Agent Prompt Setup](docs/prompts.md) for configuration details.

### 3. Configure & Deploy on a Real Unitree Go2

To run the console on a real Unitree Go2, prepare:

1. **Hardware**: Unitree Go2 + onboard companion computer (e.g., Jetson Orin NX connected to Go2 Ethernet) + forward-facing Intel RealSense D435 / D435i over USB 3.0.
2. **Onboard Software**: ROS 2 + Unitree SDK2 ROS interfaces, `librealsense2` + `g++`, Python 3 (`pip install -r robot_bridge/requirements.txt`), and an independent RC takeover guard service.
3. **Calibration & Preflight**: Compile `libgo2_d435.so`, enter your own camera mount offset/tilt in [`robot_bridge/providers.js`](robot_bridge/providers.js), verify sensor streams in read-only preflight mode over SSH port forwarding (`4176` / `4177`), and only then enable `--live` supervised control.

Follow the step-by-step **[Hardware Setup & Calibration Guide](docs/hardware-deployment.md)** to configure your robot from scratch.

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

- Default entrypoints (`index.html` and `npm start`) run **only in simulation** and never communicate with robot hardware.
- Hardware control requires explicitly running `robot_bridge/trial.py --live` on the onboard computer with the RC guard active, conflicting motion services stopped, and manual arming in the console.
- All onboard services bind strictly to `127.0.0.1` and must only be accessed over trusted SSH tunnels.
- Voice interruption in external agents does **not** automatically trigger an emergency stop; always keep the physical remote controller in hand during real-robot operation.

## Documentation

- [Hardware Setup & Calibration Guide](docs/hardware-deployment.md)
- [Architecture & Protocols](docs/architecture.md)
- [GUI Agent Prompt Setup](docs/prompts.md)

## Acknowledgements & Citation

This project integrates with and builds upon **[MiniSkydive](https://github.com/MiG-NJU/MiniSkydive)** by the Multimodal Intelligence Group at Nanjing University (MiG-NJU) for real-time full-duplex GUI agent interaction. If you use MiniSkydive in your work, please cite their paper:

```bibtex
@article{nie2026miniskydive,
  title   = {MiniSkydive: Exploring Open-Source Full-Duplex Agents for Real-Time Computer Use and Interaction},
  author  = {Nie, Chang and Liu, Xiaoyu and Ji, Yuhao and Dong, Shaoqi and Du, Yuxuan and Fu, Chaoyou},
  journal = {arXiv preprint arXiv:2612.35593},
  year    = {2026},
  url     = {https://arxiv.org/pdf/2612.35593}
}
```

## License

This project is licensed under the [MIT License](LICENSE).
