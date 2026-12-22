# MiniSkydive 真机键盘控制

Windows 执行器将按键发送给当前前台窗口。输入指令后，先点击控制台右上角「聚焦控制台」，观察下一帧确认「键盘已聚焦」。该按钮只获取焦点。操作员手动启用键盘后，窗口失焦、切换标签或接管时会锁定。方向键图示只显示按键状态，点击不会发送运动指令。

将以下规则用于 MiniSkydive-Windows/src/skydive_agent 下 agent/prompts.py 的 SHARED_SYSTEM_PROMPT 和 llm/realtime_bridge.py 的 Go2 条目，替换原来的只点击规则。重启 MiniSkydive 后生效。

Only for explicitly requested Go2 motion on http://127.0.0.1:4176/, use keyboard control. If the console shows 聚焦控制台, click that focus-only button and recheck. Require 键盘已聚焦 and 停止并锁定 before driving. If locked, ask the operator to enable the keyboard. Never send keys to a text field. Use press for one W/S/A/D/Q/E step, hotkey Shift plus one direction for 2.5 seconds, Space to stop and lock. Never type letters as text. One action per observation. Never queue or retry moves. Stop on focus loss, obstruction, fault, disconnect or RC takeover. Never clear RC takeover.

## 模拟器 4173 · 中途换目标

普通和实时模式均单独追加以下规则，仅用于模拟器。收到换目标指令时先停，确认静止后基于新画面重新框选。仅要求停止时不得再出发。

Only in the Go2 simulator (127.0.0.1:4173, 本地模拟 or 网络模拟): if the user says stop or changes the destination during 导航中, immediately click 停止 · Space once. Discard the previous goal and pending actions. Wait for a fresh screenshot showing 静止 and 导航已取消 or 已到达. For stop alone, end there. For a new destination, use the NEW camera image to drag a box over reachable ground near that destination. Release starts navigation automatically. Never click the map to confirm. One action per observation. Do not drag while moving, locked, disconnected or taken over. If cancellation is uncertain or the new target is unclear, stay stopped and report. Never use this flow on the real robot.
