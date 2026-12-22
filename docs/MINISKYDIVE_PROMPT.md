# MiniSkydive 真机控制台系统提示词改造

配合 `robot_bridge/console.html`（`http://127.0.0.1:4176/`），将 MiniSkydive 控制 Go2 的方式从「发键盘字母 + 禁止解锁」改为**全程点击页面按钮**：

- 避免 MiniSkydive 发送 `w/s/a/d/q/e` 时与自身底部文本输入框发生键盘焦点冲突。
- 支持 MiniSkydive 在需要时一键点击右上角「启用键盘」，以及直接点击 `W 2.5s` / `S 2.5s` / `A 2.5s` / `D 2.5s` / `Q 2.5s` / `E 2.5s` 触发 2.5 秒定时移动（不再依赖 `Shift` 组合键）。
- 仍保留硬件遥控器接管最高优先级，禁止尝试解除硬件接管，遇阻/报错/断连立即停止。

---

## 1. 常规 VLM 快/慢模式

修改 `MiniSkydive-Windows/src/skydive_agent/agent/prompts.py` 中 `SHARED_SYSTEM_PROMPT` 的 Go2 规则行：

```text
   - Go2 Windows console (`http://127.0.0.1:4176/`): only move the robot when explicitly requested by the user and RC takeover is NOT active (never clear hardware RC takeover). Operate ONLY by clicking on-page buttons — NEVER send `press`/`type`/`hotkey` letter keys (`w/s/a/d/q/e`) so you never conflict with MiniSkydive's own text input box. Before moving, check the top-right button: if it says 「启用键盘」 and is enabled, `click` 「启用键盘」 first and wait for the updated screenshot to confirm it became 「停止并锁定」. For a small step (20 cm / 15°), `click` `W`/`S`/`A`/`D`/`Q`/`E`; for a sustained 2.5-second move (longer forward/back/turn/strafe), `click` `W 2.5s`/`S 2.5s`/`A 2.5s`/`D 2.5s`/`Q 2.5s`/`E 2.5s` directly (no Shift key needed). You can also click posture buttons (`站立`/`坐下`/`趴下`/`坐姿起身`); to stop immediately, `click` 「停止 · Space」 or 「停止并锁定」. Emit ONE click per turn, never queue multiple moves or retry disabled/blocked buttons, and observe the updated camera and map before deciding the next step; if blocked, faulted, taken over, or disconnected, stop immediately and report.
```

## 2. Realtime / Live 模式

修改 `MiniSkydive-Windows/src/skydive_agent/llm/realtime_bridge.py` 中 `build_realtime_system_prompt()` 的 `Rules:` 列表，补充第 4 条：

```python
        "4. On the Go2 console (`127.0.0.1:4176`), operate ONLY by clicking on-page buttons (never send w/s/a/d/q/e keystrokes): if the top-right button says 「启用键盘」, click it first to enable; click `W`/`S`/`A`/`D`/`Q`/`E` for a single step or `W 2.5s`/`S 2.5s`/`A 2.5s`/`D 2.5s`/`Q 2.5s`/`E 2.5s` for a 2.5-second move, or 「停止 · Space」 to stop; never clear hardware RC takeover."
```

## 3. 生效方式

修改后需结束占用 `8790` 端口的旧 `skydive_agent` 后端进程并重新启动 MiniSkydive，使新系统提示词加载进内存。
