# Go2-MiniSkyDive

[![CI](https://github.com/JingrongZheng/Go2-MiniSkyDive/actions/workflows/ci.yml/badge.svg)](https://github.com/JingrongZheng/Go2-MiniSkyDive/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Node.js](https://img.shields.io/badge/Node.js-22%2B-339933.svg)](package.json)

[English](README.md) | [简体中文](README.zh-CN.md)

面向人类操作员与 GUI Agent（[MiniSkydive](https://github.com/MiG-NJU/MiniSkydive) / Skydive）的 **Unitree Go2** 统一机器人控制台、离线/网络 RGB-D 与 BEV 模拟器以及 Jetson Orin NX 真机控制桥。

![模拟控制台](docs/assets/preview.png)

## 核心特性

- **单一共享控制台（`index.html`）**：浏览器离线模拟、Node.js 网络模拟与真机控制台共用同一套界面和 `core/` 核心控制/几何模块；真机入口严格隔离模拟器代码。
- **RGB-D 地面框选导航与机头朝上 BEV**：支持前视画面单击测距、拖框选择地面目标以及在 6 m × 6 m 局部代价地图中单击已观测空闲格导航，并支持行进中直接更新目标。
- **Jetson Orin NX 真机控制桥（`robot_bridge/`）**：提供原生 `librealsense2` C++ 对齐 RGB-D 采集（D435/D435i）、基于 ROS 2 的地面/障碍/落差分离 BEV 建图（含近身低矮孤点过滤）、机载 MPPI 局部轨迹跟踪、独占控制权仲裁、心跳监管以及独立停机看门狗。
- **统一 GUI Agent 提示词（`prompts/`）**：官方 Skydive 与 MiniSkydive（普通模式与实时模式）共用同一套基于界面能力的规则，模拟器与真机无需切换提示词。
- **零依赖本地试用**：直接在现代浏览器中打开 `index.html`，即可体验键鼠微调、姿态与动作库、移动障碍、BEV 建图与 RGB-D 框选导航。

## 系统架构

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
                  统一感知与状态反馈
                         │
                  返回 Core / GUI
```

- **Provider** 提供带时间戳的感知与状态观测（`RGB-D`、`Pose`、`Costmap`、`RobotState`）。
- **Core（`core/`）** 负责目标反投影、可达性校验与独占控制权仲裁。
- **Executor** 分别执行驾驶微调、姿态/扩展动作与局部导航，彼此互斥。

## 快速开始

### 1. 浏览器离线模拟（零依赖）

克隆或下载仓库后，直接在 Chrome 或 Edge 中打开 [`index.html`](index.html)。

若浏览器限制本地 `file://` 访问，可在仓库根目录启动静态服务：

```bash
python3 -m http.server 4173 --bind 127.0.0.1
```

随后访问 `http://127.0.0.1:4173/`。

### 2. 网络 WebSocket 模拟（Node.js 22+）

```bash
npm ci
npm test
npm start
```

- **本地浏览器模拟**：`http://127.0.0.1:4173/`
- **WebSocket 网络模拟**：`http://127.0.0.1:4173/?bridge`（每个连接拥有独立模拟机器人，10 Hz 雷达代价地图、20 Hz 状态推送与 600 ms 心跳监管，断线不自动恢复旧动作）

> **安全提示**：`server.js` 默认仅监听 `127.0.0.1`，不含鉴权与 TLS，切勿暴露至公网。如仅在可信隔离局域网测试，可使用 `HOST=0.0.0.0 npm start`。

### 3. Jetson Orin NX 真机控制台

真机服务均监听本机回环端口（`4174` 相机、`4175` BEV、`4176` 控制台、`4177` 控制桥），桌面浏览器通过 SSH 端口转发访问。完整编译、预检、标定与安全操作流程见 [真机部署与标定指南](docs/hardware-deployment.md)。

## 操作与能力对照

| 能力 | 模拟器（`4173`） | Go2 真机控制桥（`4176` / `go2-v4`） |
| --- | --- | --- |
| **微调步进** | `W`/`S` 30 cm、`Q`/`E` 20 cm、`A`/`D` 15°、`↺90°`/`↻90°` 90° | `W`/`S` 30 cm、`Q`/`E` 20 cm、`A`/`D` 15°、`↺90°`/`↻90°` 90° |
| **定时运动** | `Shift` + 方向键（`2.5 s`） | `Shift` + 方向键（`2.5 s`） |
| **驾驶速度档位** | 常速 `0.25 m/s, 0.30 rad/s` · 快速 `0.40 m/s, 0.60 rad/s` | 常速 `0.25 m/s, 0.30 rad/s` · 快速 `0.40 m/s, 0.60 rad/s` |
| **基础姿态动作** | 站立、坐下、趴下 | 站立、坐下、趴下、坐姿起身 |
| **扩展动作库** | 打招呼、点头、伸懒腰（模拟分阶段反馈） | 真机端未启用 |
| **局部导航** | RGB-D 拖框与 BEV 点选 · 四邻域寻路 + 视线追踪（`≤ 0.30 m/s, 0.50 rad/s`） | RGB-D 拖框与 BEV 点选 · 机载 MPPI（`0.35–2.8 m`，`≤ 0.30 m/s, 0.50 rad/s`） |
| **代价地图膨胀** | `30 cm`（6 m × 6 m，10 cm/格，3 s 过期） | `20 cm`（6 m × 6 m，10 cm/格，3 s 过期，地面/障碍分离） |
| **急停与接管** | `Space` / 停止按钮 / 模拟遥控器接管 | `Space` / 停止按钮 / 实体遥控器接管 + 独立停机看门狗 |

![动作库](docs/assets/library.png)

## GUI Agent 接入

模拟器和真机共用同一套规则 [`prompts/go2-common.md`](prompts/go2-common.md)：

- **官方 Skydive**（复制到剪贴板并粘贴至 Custom instructions）：
  ```powershell
  python -X utf8 prompts/compose.py | Set-Clipboard
  ```
- **MiniSkydive**（自动向本机 MiniSkydive 源码目录写入规则挂钩）：
  ```powershell
  python -X utf8 prompts/install_miniskydive.py "C:\path\to\MiniSkydive-Windows"
  ```

详细说明请参阅 [GUI Agent 提示词指南](docs/prompts.md)。

## 目录结构

```text
Go2-MiniSkyDive/
├── index.html                   # 共享控制台入口（离线模拟入口 & 真机页面模板）
├── style.css                    # 控制台样式表
├── server.js                    # 本地 HTTP + WebSocket 模拟服务端（端口 4173）
├── package.json                 # Node.js 项目配置与脚本
├── core/                        # 平台无关的核心控制与几何模块
│   ├── console.js               # 界面挂载、键鼠绑定、档位与动作列表
│   ├── control.js               # 独占控制权仲裁与异步停止确认
│   ├── navigation.js            # 代价地图校验、到达圆检查与 NavigationExecutor
│   ├── region.js                # RGB-D 拖框选区与实时预览交互
│   └── rgbd.js                  # 对齐 RGB-D 反投影与空闲区连通性检查
├── sim/                         # 浏览器与 Node.js 模拟后端（真机页面绝不加载）
│   ├── engine.js                # 仓库地图、360 线雷达、滚动代价地图与 Simulator
│   ├── sim-depth.js             # 模拟光轴深度缓冲区生成
│   └── sim.js                   # 浏览器光线投射渲染、HUD 与本地/网络适配器
├── robot_bridge/                # Jetson Orin NX 感知、MPPI 导航与控制桥
│   ├── d435.cpp                 # 原生 librealsense2 C++ 对齐 RGB-D 采集库
│   ├── front.py / front.html    # D435 HTTP 预览与 /rgbd 二进制流服务（端口 4174）
│   ├── bev.py / bev.html        # ROS 2 地面分离 BEV 代价地图服务（端口 4175）
│   ├── console.py               # 本机回环真机控制台服务（端口 4176）
│   ├── trial.py                 # go2-v4 独占控制桥与独立停机看门狗（端口 4177）
│   ├── navigation.py            # 机载 MPPI 轨迹跟踪封装与安全校验
│   ├── providers.js             # 真机 BEV、对齐 RGB-D 与标定 Provider
│   ├── hardware.js              # 真机浏览器控制台适配器
│   ├── nx_preflight.sh          # Jetson Orin NX 只读环境预检脚本
│   ├── requirements.txt         # Python 依赖清单
│   └── test_*.py                # Python 单元测试与 D435 实机校验脚本
├── prompts/                     # Skydive / MiniSkydive 统一提示词与安装脚本
├── tests/                       # Node.js 单元测试套件
├── scripts/                     # 可选 Playwright 端到端冒烟测试
└── docs/                        # 技术文档与界面截图
    ├── architecture.md          # 架构边界、坐标系、协议与标定说明
    ├── hardware-deployment.md   # Jetson Orin NX 部署、预检、标定与安全规范
    ├── prompts.md               # Skydive / MiniSkydive 接入说明
    └── assets/                  # 控制台截图资源
```

## 运行测试

```bash
# Node.js 单元测试（控制仲裁、模拟器、RGB-D 投影、真机 Provider）
npm test

# Python robot_bridge 单元测试（BEV 建图、控制台隔离、MPPI 导航、控制门禁）
python3 -B -m unittest discover -s robot_bridge -v

# 可选 Playwright 端到端冒烟测试（需要 playwright-core、Edge/Chromium、Python、httpx）
npm run smoke
```

## 安全说明

- 默认入口（`index.html` 与 `npm start`）**仅运行模拟器**，不会向真机下发任何指令。
- 真机运动控制必须显式在 Jetson Orin NX 上以 `--live` 启动 `robot_bridge/trial.py`，满足 `go2-rc-guard` 运行中、`go2-dialogue` 未运行，并在控制台手动点击启用。
- 所有真机服务默认仅监听 `127.0.0.1`，仅允许通过可信 SSH 隧道访问。
- 外部语音 Agent 的语音打断**不会**自动触发机器狗急停；实机测试时请始终保持实体遥控器随时可接管。

## 相关文档

- [系统架构与接口协议](docs/architecture.md)
- [真机部署与标定指南](docs/hardware-deployment.md)
- [GUI Agent 提示词说明](docs/prompts.md)

## 开源协议

本项目基于 [MIT License](LICENSE) 开源。
