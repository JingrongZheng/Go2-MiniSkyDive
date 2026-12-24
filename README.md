<p align="center">
  <img src="docs/assets/logo.jpg" alt="Go2-SkyDive" width="460">
</p>

<h1 align="center">Go2-SkyDive</h1>

<p align="center">
  <a href="https://github.com/JingrongZheng/Go2-SkyDive/actions/workflows/ci.yml"><img src="https://github.com/JingrongZheng/Go2-SkyDive/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-blue.svg" alt="License: MIT"></a>
  <a href="package.json"><img src="https://img.shields.io/badge/Node.js-22%2B-339933.svg" alt="Node.js"></a>
</p>

<p align="center">
  <a href="README.md">English</a> | <a href="README.zh-CN.md">简体中文</a>
</p>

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

Clone the repository and open [`index.html`](index.html) directly in Chrome or Edge. If your browser restricts local file access, start a simple local server in the repository root and open `http://localhost:4173`:

```bash
python3 -m http.server 4173
```

**Option B — Networked WebSocket Mode (Node.js 22+)**

```bash
npm ci
npm test
npm start
```

- Open `http://localhost:4173` for the in-browser simulator.
- Open `http://localhost:4173/?bridge` for the WebSocket simulator (each browser tab gets an isolated robot with 10 Hz costmap frames, 20 Hz state updates, and 600 ms heartbeat supervision).

> **Note**: The simulator server has no authentication or TLS and is intended for local or isolated LAN testing only (set `HOST=0.0.0.0` only on a trusted private network).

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

1. **Hardware & Wireless Link**: Unitree Go2 + onboard companion computer (e.g., Jetson Orin NX connected to Go2 via Ethernet) + a **USB Wi-Fi adapter** plugged into the companion computer for wireless communication with your operator PC + a forward-facing Intel RealSense D435 / D435i over USB 3.0.
2. **Onboard Software**: ROS 2 + Unitree SDK2 ROS interfaces, `librealsense2` + `g++`, Python 3 (`pip install -r robot_bridge/requirements.txt`), and an independent RC takeover guard service.
3. **Preflight & Launch**: Compile `libgo2_d435.so`, connect from your operator PC over the Wi-Fi link via SSH port forwarding to verify perception in read-only preflight mode, and then enable `--live` supervised control.

Follow the step-by-step **[Hardware Setup Guide](docs/hardware-deployment.md)** to configure your robot from scratch.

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
- Onboard services are accessed exclusively through encrypted SSH tunnels over the robot's Wi-Fi link, rather than exposing raw control ports directly on the network.
- Voice interruption in external agents does **not** automatically trigger an emergency stop; always keep the physical remote controller in hand during real-robot operation.

## Documentation

- [Hardware Setup Guide](docs/hardware-deployment.md)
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
