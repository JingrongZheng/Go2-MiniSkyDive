"""Install the Go2 prompt hooks in a MiniSkydive Windows source tree."""
import argparse
import ast
from pathlib import Path


def install(root):
    src = root / "src" / "skydive_agent"
    changes = {}
    for name in ("agent/prompts.py", "llm/realtime_bridge.py"):
        path = src / name
        text = path.read_text(encoding="utf-8")
        if "from ..go2_rules import GO2_RULES" in text:
            continue
        lines = [line for line in text.splitlines(keepends=True)
                 if not any(key in line for key in ("Only in the Go2 simulator (127.0.0.1:4173",
                                                     "Only for explicitly requested Go2 motion on http://127.0.0.1:4176/"))]
        text = "".join(lines)
        if name.startswith("agent"):
            if 'SHARED_SYSTEM_PROMPT = """' not in text:
                raise ValueError("Unsupported HTTP prompt layout")
            text += '\nfrom ..go2_rules import GO2_RULES\nSHARED_SYSTEM_PROMPT += "\\n" + GO2_RULES\n'
        else:
            fn = next(n for n in ast.parse(text).body if isinstance(n, ast.FunctionDef)
                      and n.name == "build_realtime_system_prompt")
            ret, = [n for n in fn.body if isinstance(n, ast.Return)]
            lines = text.splitlines(keepends=True)
            lines[ret.end_lineno-1] = lines[ret.end_lineno-1].rstrip() + ' + "\\n" + GO2_RULES\n'
            lines.insert(fn.lineno-1, 'from ..go2_rules import GO2_RULES\n\n')
            text = "".join(lines)
        ast.parse(text)
        changes[path] = text
    # Keep the mode check next to each screenshot, including after reflection.
    runtime = src / "agent" / "runtime.py"
    if runtime.exists():
        text = runtime.read_text(encoding="utf-8")
        marker = "                latest_attached = attach_extra_frames[-1] if attach_extra_frames else attach_frame"
        if marker in text:
            reminder = r"""                # Go2 per-frame mode: use the visible console, never infer authorization.
                if not (early_partial or proactive_watch) and (attach_frame or attach_extra_frames):
                    fast_user_text += (
                        "\nGo2 only: if the user asked you to control Go2 and there is no RC takeover/fault, click 「聚焦控制台」 first if unfocused, then click top-right 「启用驾驶与导航」/「启用键盘」 yourself instead of asking the user. "
                        "Use RGB to verify target/semantics and right radar blue-gray space (or RGB ground drag) to move; "
                        "never emit done or done \"watching\" while navigating or during an ongoing follow task (emit wait 400 if target is still)."
                    )
"""
            if "# Go2 per-frame mode" in text:
                start_i = text.index("                # Go2 per-frame mode:")
                end_i = text.index(marker, start_i)
                text = text[:start_i] + reminder + text[end_i:]
            else:
                text = text.replace(marker, reminder + marker, 1)
            ast.parse(text)
            changes[runtime] = text
    reflector = src / "agent" / "reflector.py"
    if reflector.exists():
        text = reflector.read_text(encoding="utf-8")
        ref_marker = '            "Return strict JSON with exact keys: task_completed, should_continue, next_action_plan."'
        ref_tag = "            # Go2 reflector rule"
        ref_block = (
            '            # Go2 reflector rule\n'
            '            " Go2 console rule: verify both the RGB view and console status; never set task_completed=true while status shows MPPI 导航/导航中/停车中, "\n'
            '            "or after a single waypoint during an ongoing follow task (keep should_continue=true unless the user stopped, safety/takeover halted, or the target is lost). "\n'
        )
        if ref_marker in text:
            if ref_tag in text:
                s_i = text.index(ref_tag)
                e_i = text.index(ref_marker, s_i)
                text = text[:s_i] + ref_block + text[e_i:]
            else:
                text = text.replace(ref_marker, ref_block + ref_marker, 1)
            ast.parse(text)
            changes[reflector] = text
    loader = src / "go2_rules.py"
    if loader.exists() and not loader.read_text(encoding="utf-8").startswith("# Go2 prompt loader"):
        raise ValueError("Refusing to overwrite unrelated go2_rules.py")
    loader.write_text(f'''# Go2 prompt loader
from pathlib import Path

root = Path({str(Path(__file__).resolve().parent)!r})
GO2_RULES = (root / "go2-common.md").read_text(encoding="utf-8").strip()
if not GO2_RULES:
    raise ValueError("Empty Go2 instructions")
''', encoding="utf-8")
    for path, text in changes.items():
        path.write_text(text, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    install(parser.parse_args().root)
