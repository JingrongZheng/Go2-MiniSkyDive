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
    loader = src / "go2_rules.py"
    if loader.exists() and not loader.read_text(encoding="utf-8").startswith("# Go2 prompt loader"):
        raise ValueError("Refusing to overwrite unrelated go2_rules.py")
    loader.write_text(f'''# Go2 prompt loader
from pathlib import Path

root = Path({str(Path(__file__).resolve().parent)!r})
GO2_RULES = "\\n\\n".join((root / ("go2-" + name + ".md")).read_text(encoding="utf-8").strip()
                       for name in ("common", "simulation", "real"))
''', encoding="utf-8")
    for path, text in changes.items():
        path.write_text(text, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    install(parser.parse_args().root)
