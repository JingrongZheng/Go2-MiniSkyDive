# Go2-MiniSkyDive / Windows 本地 Agent 交接

2026-12-22，板端报告对应 main 的 ffb0ab8。以下实测来自用户提供的 Jetson Orin NX 报告。Windows 尚未验收。新会话先读本文和 [README](../README.md)，检查当前提交与本地修改，保留未提交工作。若 NX 已部署上述版本，前摄测试无需更新代码。

## 2026-12-23 更新 · 复用机载 LightNav

用户需要在现有控制台调用 Pi Agent 曾经使用的机载视觉语言导航（VLN）。MiniSkydive 负责语音、意图和 GUI 操作，NX 运行专用导航模型和运动控制，不需要启动 Pi Agent 重新理解对话。先做下列只读核查，再用模拟执行器联调。本文不授权真机运动。

**版本区别**：main 在 33de758 时已新增 robot_bridge/console.html、console.py、bev.py、trial.py 和 [真机提示词](MINISKYDIVE_PROMPT.md)。4176 控制台存在真实运动入口，方向按钮和 2.5 秒按钮用于避开键盘焦点冲突。下文“键盘驾驶”和 4173 的行为只适用于模拟器。不要将真机提示词中的启用步骤用于只读验收。

### Windows Agent 通过 SSH 确认的事项

1. 对照板端实际安装的 go2-tool、~/go2-dialogue/shared/agent/go2_tools.py 及同级 shared/lightnav/。交接包有封装，缺 lightnav_runner.py。查找实际 runner，核对 read_lightnav_state、任务标识、终态、取消确认、模型服务、前摄来源、超时与接管退出路径。检查状态读取无副作用后才使用 lightnav-status。不可记录密钥或原始现场数据。
2. 核查 trial.py 的 ownership() 和 NX 服务依赖。当前代码要求 go2-rc-guard 独立 active、go2-dialogue inactive。历史报告显示守护进程曾属于对话服务组。只读检查实际部署，不要停服务、删标志或绕过门禁。另查 LightNav 是否依赖对话服务提供功能。trial 的进程锁不能证明独占外部执行器。
3. 核对后端预览与启动差异。交接版本中 preview_ready 仅表示预检通过，starting_lightnav 仅代表拉起子进程。即使不启用真机，--run-dry-loop 路径也会请求取消已有导航、停止受管模型并清除取消文件。只读阶段不要执行该路径，也不要调用启动或停止工具。

### 接入设计与验收

- 保留短步和定时操作，局部坐标导航使用 nav 系列。跨区域或当前不可见的语义目标使用 LightNav 的 goal，用户明确指定人物跟随时用 follow。示例任务为 “Walk down the corridor to the doorway.” 和 “Follow the person wearing a blue jacket.”。目标丢失或身份不清时停止并询问，不自动改跟其他人。
- 复用 go2-tool 的 lightnav-start（task-kind、简洁英文 task）、lightnav-status、lightnav-stop。用受限参数数组调用，禁止拼接 shell。视觉航点由 LightNav 产生，BEV 与 MPPI 负责局部避障执行。不要另开相对导航追踪同一目标。
- 4176 增加视觉导航入口，提供目标导航、人物跟随、取消和状态。优先用可点击任务预设；自由文本要确认焦点并屏蔽驾驶快捷键。只显示启动中、运行中、取消中、已结束、受阻或状态未知，不画目标点、剩余距离、预测轨迹。同步修改普通和实时两套提示词，未启用功能前不提示模型调用。
- NX 统一仲裁手动、姿态、相对导航和 VLN。切换时先取消旧任务并核实对应进程、运动发布权均已释放。状态过期、取消超时或进程异常时锁定。Space、停止按钮、浏览器断连和物理接管均须覆盖后台任务。接管后不得抢发运动或自动恢复。优先验证已有执行器如何处理取消与失联。
- 离线测试用假执行器覆盖两类任务、重复启动、旧状态、失联、取消超时、遥控接管和控制权切换。记录实际 runner 版本、状态样例和缺失依赖。经用户另行授权后才进入现场真机运动验证。

## 可直接交给本地 Agent 的任务

切换系统后，原板端 Agent 将离线。由你在 Windows 本地执行桌面操作，并通过 PowerShell 的 SSH 和 SCP 兼管 Jetson NX，无需等待另一位 Agent。请在 Windows 上完成 MiniSkydive 的安装检查、模拟控制台键盘测试和 NX 原生前摄只读预览。先检查已安装的程序和 SSH 配置，优先复用。用户自行接入模型，缺少模型时独立完成预览与浏览器测试。仅对模拟页面做键鼠动作测试。按下文记录实测、失败原因与未测项。当前授权限于只读真机联调，后续开发计划不代表授权操作机器人。

**真机禁止下发运动、姿态、表演、导航或解锁指令。** 不删除或修改接管和导航取消文件，不启动 MPPI，不停止现有对话或安全服务，不覆盖系统 OpenCV/ROS，不修改原交互智能项目。仪表盘显示未接管也不等于允许运动。不要将凭据、内网地址、现场图像或原始交接包提交到 Git。

## Windows 兼管 NX

先在 PowerShell 检查 OpenSSH 和本地已有别名。无线地址可能随 DHCP 变化，有线直连时使用板端有线地址。实际地址仅保存在本机。SSH 不通时继续 Windows 安装与模拟器验证，报告具体错误。

```powershell
Get-Command ssh, scp, ssh-keygen
ssh -G go2 | Select-String '^(hostname|user|port) '
```

若没有合适别名，在 `$HOME\.ssh\config` 中合并下列配置，替换占位符。保留已有配置，别名冲突时另选名称。先核对主机指纹，再登录。

```sshconfig
Host go2
    HostName <当前 NX 地址>
    User unitree
    ServerAliveInterval 15
    ServerAliveCountMax 3
```

优先复用当前用户已获授权的密钥和 ssh-agent。若需要新增密钥认证，经用户确认后用 ssh-keygen 创建独立的带口令 Ed25519 密钥，避免覆盖已有文件。只把公钥追加到 NX 对应用户的 authorized_keys，私钥留在 Windows。密码或口令由用户在本机交互输入。不要关闭主机密钥检查。以下只读命令可验证非交互登录和项目状态。

```powershell
ssh -o BatchMode=yes go2 'uname -m && cd ~/Go2-MiniSkyDive && git status -sb && git rev-parse HEAD'
```

### NX 无公网时同步代码

当前前摄验收无需同步。后续需要更新时，在 Windows 仓库根目录先检查两端分支、提交和工作区。两端均为干净 main 时，Windows 执行 `git pull --ff-only origin main`。有改动或分叉时保留现场并报告，不强制覆盖。以下命令逐条执行，任何一步失败即停止同步。

```powershell
$bundle = "go2-$([guid]::NewGuid()).bundle"
git bundle create "$env:TEMP\$bundle" refs/heads/main
scp "$env:TEMP\$bundle" "go2:$bundle"
ssh go2 "cd ~/Go2-MiniSkyDive && git bundle verify ~/$bundle && git fetch ~/$bundle refs/heads/main && git log --oneline HEAD..FETCH_HEAD"
```

复核待更新提交，确认仍在干净的 main 分支，再执行下列命令。核对与 Windows 的 `git rev-parse main` 一致。该方式只传输 Git 已提交的 main 历史，不复制未跟踪文件、环境或凭据文件。不要用目录镜像覆盖 NX 上的 .git。

```powershell
ssh go2 'cd ~/Go2-MiniSkyDive && git merge --ff-only FETCH_HEAD && git rev-parse HEAD'
```

## 三个独立入口

| 入口 | 功能 | 当前边界 |
|---|---|---|
| Windows 打开 index.html | 本地仓库模拟 | 不依赖 NX |
| Windows 可选 Node 22/24，npm ci、npm test、npm start 后访问 http://127.0.0.1:4173/?bridge | WebSocket 模拟 | 每个连接单独的模拟器 |
| 通过 SSH 访问 http://127.0.0.1:4174/ | 真机前摄与遥控器锁存标志 | 只读，没有 BEV 或运动接口 |

### Windows 联调流程

1. 使用 [MiniSkydive 官方 Windows 指南](https://github.com/MiG-NJU/MiniSkydive/blob/main/docs/windows.zh-CN.md) 与 [官方发布页](https://github.com/MiG-NJU/MiniSkydive/releases)。检查安装版本、电脑麦克风、扬声器及屏幕感知。配置模型由用户负责。共享屏幕前关闭含凭据的窗口。真机预览只需要 Edge/Chrome 和 OpenSSH。
2. 在 PowerShell 输入已验证的别名 go2 或用户确认的 SSH 目标。无线 DHCP 地址可能变动。首次连接通过可信渠道核对主机指纹。先确认 4174 未被其他程序占用。

```powershell
$nx = Read-Host 'NX SSH destination (user@host)'
Get-Command ssh
Get-NetTCPConnection -LocalPort 4174 -State Listen -ErrorAction SilentlyContinue
ssh -o ExitOnForwardFailure=yes -L 127.0.0.1:4174:127.0.0.1:4174 $nx
```

3. 在刚登录的 NX shell 中执行。若已有前摄服务，直接验证并复用。只在没有监听时启动一份。

```bash
cd ~/Go2-MiniSkyDive
git status -sb
git rev-parse --short HEAD
ss -ltn 'sport = :4174'
# 确认无监听后运行，保留当前 SSH 窗口
PYTHONPATH="$HOME/go2-lingbot/shared/lingbot:${PYTHONPATH:-}" \
  ~/go2-dialogue/.venv/bin/python3 robot_bridge/front.py --host 127.0.0.1
```

4. 在第二个 Windows PowerShell 中检查服务。

```powershell
Invoke-RestMethod http://127.0.0.1:4174/status
1..5 | ForEach-Object {
  $frame = Invoke-WebRequest -UseBasicParsing http://127.0.0.1:4174/frame.jpg
  $frame.Headers['X-Frame']
  Start-Sleep -Milliseconds 300
}
Start-Process 'http://127.0.0.1:4174/'
```

检查画面持续变化、校正方向、颜色、卡顿与接管提示。HTTP 200 可能重复同一帧，检查 X-Frame 是否递增。503 表示无有效新帧，检查 eth10、组播和 GStreamer。SSH 通而外部直连 4174 失败符合回环监听设计。不要开放公网。结束时只关闭自己启动的预览与隧道。

5. 在前摄页可让模型“只描述眼前场景，不点击、不按键”。切到标明本地模拟的页面后，聚焦页面，让模型“按 W 一次，等动作结束，报告里程，再按 D 一次并报告航向”。从初始状态应累计 0.20 m、航向 15°。分开记录人手浏览器验证与模型实际操作。

## 已定产品行为

唯一决策智能体是 Windows MiniSkydive，使用 PC 音频，目标是能在对话中改意图的视觉闭环。复用 NX 工具，不调用 Pi Agent 二次推理。保留原生 Go2 广角前摄与现有近似等距校正，不用 D435i。上游 Windows 执行器在 d9555039 的 press 是短按，未提供指定时长长按。新版本需复核。语音打断本身不保证机器人已停。

- 不恢复方向九宫格。点按 W/S 前进 20 cm、后退 10 cm，Q/E 横移 20 cm，A/D 左右转 15°。长按持续、松开停，Shift 加方向键位执行 1 秒。两档速度仅为模拟参数。姿态和动作库用鼠标。固件表演发出后可能不可中止，不能把发布成功当作动作完成。
- 机头向上的 BEV 保留历史轨迹。单击有效空地导航，拒绝未知、障碍、膨胀区和过期地图。只显示执行状态，不画目标、剩余距离或预测轨迹。Space 取消，键盘切换需确认导航释放，接管丢弃旧目标。网格寻路只用于模拟。

## NX 实测与后续只读开发

- L4T R35.3.1，ROS 2 Foxy / CycloneDDS，Python 3.8.10，现有 venv 提供 aiohttp 3.10.11、NumPy 1.24.4，继承 OpenCV 4.2.0 / GStreamer 1.16.2。NX 曾无公网 DNS，代码由 PC 中转。ROS 环境另需加载 ~/go2-keyboard-control/ws/install/local_setup.bash 才有 unitree_api。
- robot_bridge/front.py 复用外部 front_rgb.py。1280×720 RTP/H.264 → 640×352 JPEG。板端 91/91 请求成功，36 个唯一帧，约 7.14 fps，末帧年龄 146 ms，CPU 约 0.56 核，RSS 171.5 MB。未测 Windows 端到端延迟。SIGTERM 曾出现 FATAL: exception not rethrown，需检查阻塞读取及线程退出。
- /sportmodestate 220.95 Hz，/utlidar/cloud 15.37 Hz，/lowstate 242.30 Hz，/wirelesscontroller 遥控器开启时 19.60 Hz。go2-rc-guard 已实测锁存，最后报告 takeover=true。既有对话服务仍启用运动且包含守护进程，未来开放控制前需解决全局互斥及独立看门狗。
- 下一开发项为只读感知融合。复用 ~/go2-dialogue/shared/agent/local_bev.py，滑窗 15.40 Hz，120×120 bool，5 cm，机体 +X 前、+Y 左。对齐里程计后转换为 6 m 见方、10 cm、60×60 uint8。未命中不能直接当自由空间，需观测掩码、射线清除、30 cm 膨胀、3 秒过期。趴卧时地面回波混入需提示。详见 engine.js、sim.js、server.js 和 README。真机页面必须清楚标识只读，断流不得回退模拟数据。

## 返回给下一位开发者

记录 Windows 版本、MiniSkydive 版本、仓库提交，SSH 与 HTTP 结果、唯一帧变化、实际画面和音频观察、模拟键盘反馈、接管标志、脱敏错误及未验证项。说明是否改过文件、启动了哪些服务以及是否已退出。
