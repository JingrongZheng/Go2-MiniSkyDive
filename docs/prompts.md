# GUI Agent Prompt Integration

All consoles (offline simulator, WebSocket simulator, and Jetson Orin NX hardware console) share a single capability-based instruction policy defined in [`prompts/go2-common.md`](../prompts/go2-common.md).

The agent determines permitted actions directly from the visible console status, arming state, and available controls rather than port numbers or window fullscreen state.

## Official Skydive

Generate the prompt text and copy it into Skydive's **Custom instructions**:

```powershell
python -X utf8 prompts/compose.py | Set-Clipboard
```

On macOS / Linux:

```bash
python3 prompts/compose.py
```

Legacy mode arguments (`simulation`, `real`, `both`) remain accepted for backward compatibility and emit the same unified policy.

## MiniSkydive

To load the same rules automatically in both standard (HTTP) and realtime modes, run the installer from the repository root and pass the path to your local MiniSkydive source directory (the folder containing `src/`):

```powershell
python -X utf8 prompts/install_miniskydive.py "C:\path\to\MiniSkydive-Windows"
```

What the installer does:

1. Writes `src/skydive_agent/go2_rules.py` pointing to this repository's `prompts/` directory.
2. Hooks `GO2_RULES` into `agent/prompts.py` and `llm/realtime_bridge.py`.
3. Updates per-frame and reflector reminders in `agent/runtime.py` and `agent/reflector.py` when present.

Notes:

- After editing `prompts/go2-common.md`, restart MiniSkydive to reload the rules.
- If you move this repository or update MiniSkydive, re-run `prompts/install_miniskydive.py`.
- On hardware consoles, MPPI navigation capabilities are declared by the control bridge (`go2-v4`); ensure the frontend and bridge versions match when deploying.
