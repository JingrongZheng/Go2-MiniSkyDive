# Go2-SkyDive

[![CI](https://github.com/JingrongZheng/Go2-SkyDive/actions/workflows/ci.yml/badge.svg)](https://github.com/JingrongZheng/Go2-SkyDive/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Node.js](https://img.shields.io/badge/Node.js-22%2B-339933.svg)](package.json)

[English](README.md) | [简体中文](README.zh-CN.md)

面向人类操作员与实时全双工 GUI Agent（如 [MiniSkydive](https://github.com/MiG-NJU/MiniSkydive) / Skydive）的 **Unitree Go2** 统一机器人控制台、离线/网络 RGB-D 与 BEV 模拟器，以及 Jetson Orin NX 真机控制桥。

![模拟控制台](docs/assets/preview.png)

## 核心特性

- **单一共享控制台（`index.html`）**：浏览器离线模拟、Node.js 网络模拟与真机控制台共用同一套界面和 `core/` 核心控制/几何模块；真机入口严格隔离模拟器代码。
- **RGB-D 地面框选导航与机头朝上 BEV**：支持前视画面单击测距、拖框选择地面目标以及在 6 m × 6 m 局部代价地图中单击已观测空闲格导航，并支持行进中直接更新目标。
- **真机控制桥（`robot_bridge/`）**：支持接入 Intel RealSense D435/D435i（原生 `librealsense2` C++ 对齐 RGB-D）、基于 ROS 2 的地面/障碍/落差分离 BEV 建图（含近身低矮孤点过滤）、机载 MPPI 轨迹跟踪、独占控制权仲裁、心跳监管以及独立停机看门狗。
- **统一 GUI Agent 提示词（`prompts/`）**：提供一份基于界面能力的统一操作规则以及 MiniSkydive 自动安装脚本（同时支持普通模式与实时模式），在模拟器和真机之间切换无需更换提示词。
- **零依赖本地体验**：无需安装环境，直接用浏览器打开 `index.html` 即可测试驾驶、姿态动作、移动障碍、BEV 建图与 RGB-D 框选导航。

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
- **Core** 负责目标反投影、可达性校验与独占控制权仲裁。
- **Executor** 分别执行驾驶微调、姿态/扩展动作与局部导航，彼此互斥。

## 快速开始

### 1. 快速体验模拟器（无需真机）

**方式 A：浏览器离线模拟（零依赖）**

克隆仓库后，直接在 Chrome 或 Edge 中打开 [`index.html`](index.html)。如浏览器限制本地 `file://` 脚本访问，可在仓库根目录启动本地静态服务：

```bash
python3 -m http.server 4173 --bind 127.0.0.1
```

随后打开 `http://127.0.0.1:4173/`。

**方式 B：网络 WebSocket 模拟（Node.js 22+）**

```bash
npm ci
npm test
npm start
```

- 访问 `http://127.0.0.1:4173/` 使用本地浏览器模拟。
- 访问 `http://127.0.0.1:4173/?bridge` 使用 WebSocket 网络模拟（每个页面连接拥有独立模拟机器人，10 Hz 雷达代价地图、20 Hz 状态推送与 600 ms 心跳监管）。

> **安全提示**：`server.js` 默认仅监听 `127.0.0.1`，不含鉴权与 TLS，切勿暴露至公网。如仅在可信隔离局域网测试，可使用 `HOST=0.0.0.0 npm start`。

### 2. 接入 GUI Agent（MiniSkydive / Skydive）

所有控制台入口共用同一份提示词规则 [`prompts/go2-common.md`](prompts/go2-common.md)：

- **使用 [MiniSkydive](https://github.com/MiG-NJU/MiniSkydive)** —— 运行安装脚本并传入你本机 MiniSkydive 源码目录（包含 `src/` 的目录）：
  ```powershell
  python -X utf8 prompts/install_miniskydive.py "C:\path\to\MiniSkydive-Windows"
  ```
  重启 MiniSkydive 后打开控制台页面，即可通过语音或文字下达指令（例如“向前走一步，再右转 15 度”或“走到右侧空地”）。
- **使用官方 Skydive** —— 生成规则并复制到剪贴板，粘贴至 **Custom instructions**：
  ```powershell
  python -X utf8 prompts/compose.py | Set-Clipboard
  ```

详细配置步骤见 [GUI Agent 提示词配置指南](docs/prompts.md)。

### 3. 在自己的 Unitree Go2 真机上配置与部署

如需接入真实 Unitree Go2 机器狗，按以下三步完成配置：

1. **硬件准备**：Unitree Go2 + 机载伴随计算单元（如通过以太网连接 Go2 主控的 Jetson Orin NX）+ 通过 USB 3.0 刚性前向安装的 Intel RealSense D435 / D435i。
2. **机载环境配置**：在机载端配置 ROS 2 与 Unitree SDK2 ROS 接口、安装 `librealsense2` 与 `g++`、创建 Python 虚拟环境并执行 `pip install -r robot_bridge/requirements.txt`，以及部署独立遥控器接管守护进程。
3. **标定与预检**：编译 `libgo2_d435.so`，按你自己的支架位置修改 [`robot_bridge/providers.js`](robot_bridge/providers.js) 中的相机外参，先通过 SSH 端口转发（`4176` / `4177`）在只读预检模式下完成画面、BEV 与测距验证，再启用 `--live` 受控实机运行。

完整从零配置步骤请参阅 **[真机硬件配置与标定指南](docs/hardware-deployment.md)**。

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
- 真机运动控制必须显式在机载端以 `--live` 启动 `robot_bridge/trial.py`，确保遥控接管守护运行正常、无冲突运动服务运行，并在控制台手动点击启用。
- 所有机载服务默认仅监听 `127.0.0.1`，仅允许通过可信 SSH 隧道访问。
- 外部语音 Agent 的语音打断**不会**自动触发机器狗急停；实机操作期间请始终手持实体遥控器以随时接管。

## 相关文档

- [真机硬件配置与标定指南](docs/hardware-deployment.md)
- [系统架构与接口协议](docs/architecture.md)
- [GUI Agent 提示词配置指南](docs/prompts.md)

## 致谢与引用

本项目的实时全双工 GUI Agent 交互基于南京大学多模态智能研究组（MiG-NJU）开源的 **[MiniSkydive](https://github.com/MiG-NJU/MiniSkydive)** 实现。如果你在研究或项目中使用了 MiniSkydive，请引用其论文：

```bibtex
@article{nie2026miniskydive,
  title   = {MiniSkydive: Exploring Open-Source Full-Duplex Agents for Real-Time Computer Use and Interaction},
  author  = {Nie, Chang and Liu, Xiaoyu and Ji, Yuhao and Dong, Shaoqi and Du, Yuxuan and Fu, Chaoyou},
  journal = {arXiv preprint arXiv:2612.35593},
  year    = {2026},
  url     = {https://arxiv.org/pdf/2612.35593}
}
```

## 开源协议

本项目基于 [MIT License](LICENSE) 开源。
