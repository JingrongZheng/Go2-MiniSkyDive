# Go2 操作指令

[通用规则](../prompts/go2-common.md) · [模拟器](../prompts/go2-simulation.md) · [真机](../prompts/go2-real.md)

## 官方 Skydive

在 Skydive 设置的 Custom instructions 中粘贴通用规则与当前场景规则。也可在仓库根目录在 PowerShell 7 中任选以下一条命令复制一份完整指令。切换场景时替换原指令。

```powershell
python -X utf8 prompts/compose.py simulation | Set-Clipboard
python -X utf8 prompts/compose.py real | Set-Clipboard
```

## MiniSkydive

普通模式和实时模式在启动时加载同一份规则，按地址区分环境。在仓库根目录运行下方命令，传入包含 src 的 MiniSkydive 安装目录。脚本修改本机两个 Python 入口并写入 go2_rules.py，记录当前 prompts 目录路径。移动仓库或更新 MiniSkydive 后需重新运行。

```powershell
python -X utf8 prompts/install_miniskydive.py "C:\path\to\MiniSkydive-Windows"
```

修改 Markdown 后重新启动 MiniSkydive。若只使用官方 Skydive，无需安装 MiniSkydive。

模拟器的 RGB 框选与动态改目标尚未迁移至真机。真机键盘参数对应 go2-v4，部署时需核对前端和控制桥版本。
