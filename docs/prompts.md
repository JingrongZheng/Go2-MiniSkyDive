# GUI Agent Prompt Setup

All **Go2-SkyDive** consoles (offline simulator, WebSocket simulator, and real-robot hardware console) share one capability-based instruction policy defined in [`prompts/go2-common.md`](../prompts/go2-common.md).

The agent infers permitted actions directly from the visible console status, arming state, and enabled controls rather than port numbers or fullscreen state.

## Option 1: MiniSkydive

To configure [MiniSkydive](https://github.com/MiG-NJU/MiniSkydive) so both its standard (HTTP) and realtime modes load the Go2 rules automatically:

1. Clone or unpack your local MiniSkydive source directory (the folder containing `src/skydive_agent/`).
2. From the root of this repository, run the installer script:

```powershell
python -X utf8 prompts/install_miniskydive.py "C:\path\to\MiniSkydive-Windows"
```

What the installer configures:

- Writes `src/skydive_agent/go2_rules.py` pointing to this repository's `prompts/` directory.
- Hooks `GO2_RULES` into `agent/prompts.py` and `llm/realtime_bridge.py`.
- Adds Go2 per-frame and reflector reminders to `agent/runtime.py` and `agent/reflector.py` when present.

3. Restart MiniSkydive, open the Go2 console in your browser, and start giving voice or text instructions.

> If you edit `prompts/go2-common.md`, restart MiniSkydive to reload the changes. If you move this repository or update MiniSkydive, re-run `prompts/install_miniskydive.py`.

## Option 2: Official Skydive

Generate the full instruction text and paste it into Skydive's **Custom instructions**:

Windows (PowerShell):

```powershell
python -X utf8 prompts/compose.py | Set-Clipboard
```

macOS / Linux:

```bash
python3 prompts/compose.py
```

Legacy mode arguments (`simulation`, `real`, `both`) remain accepted for backward compatibility and output the same unified policy.

## Hardware Compatibility Note

On real-robot consoles (`127.0.0.1:4176`), MPPI navigation capabilities are announced dynamically by the onboard `go2-v4` control bridge. Always keep your browser console and onboard `robot_bridge/trial.py` on the same repository revision.
