"""Compose GUI agent instructions from the same UTF-8 sources."""
from pathlib import Path
import argparse


def compose(mode):
    scenes = {"simulation": ("simulation",), "real": ("real",),
              "both": ("simulation", "real")}[mode]
    parts = []
    for name in ("common", *scenes):
        text = Path(__file__).with_name(f"go2-{name}.md").read_text(encoding="utf-8").strip()
        if not text:
            raise ValueError(f"Empty Go2 instructions: {name}")
        parts.append(text)
    return "\n\n".join(parts)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("simulation", "real", "both"))
    print(compose(parser.parse_args().mode))
