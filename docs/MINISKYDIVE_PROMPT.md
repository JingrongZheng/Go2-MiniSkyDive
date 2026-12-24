# Go2 操作指令

[统一规则](../prompts/go2-common.md) 由所有控制台共用。根据界面上的环境、授权和可用能力判断操作范围。端口和全屏状态不决定权限。

## 官方 Skydive

在 Custom instructions 粘贴以下命令复制的完整指令。换环境无需更换指令。旧的 simulation、real 和 both 参数仍兼容，输出相同。

```powershell
python -X utf8 prompts/compose.py | Set-Clipboard
```

## MiniSkydive

普通模式和实时模式在启动时加载同一份规则。在仓库根目录运行下方命令，传入包含 src 的 MiniSkydive 安装目录。脚本修改本机两个 Python 入口并写入 go2_rules.py，记录当前 prompts 目录路径。移动仓库或更新 MiniSkydive 后需重新运行。

```powershell
python -X utf8 prompts/install_miniskydive.py "C:\path\to\MiniSkydive-Windows"
```

修改 Markdown 后重新启动 MiniSkydive。若只使用官方 Skydive，无需安装 MiniSkydive。

真机 MPPI 能力由控制桥声明，未启用时仅测量；用户明确下达操控指令且无遥控接管或硬件故障时，AI 可自行先聚焦控制台再启用控制。真机键盘参数对应 go2-v4，部署时需核对前端和控制桥版本。
