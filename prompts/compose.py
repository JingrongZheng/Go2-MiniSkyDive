"""One capability-based GUI policy. Legacy mode arguments produce identical output."""
from pathlib import Path
import argparse


def compose(mode="both"):
    if mode not in ("simulation", "real", "both"):
        raise ValueError("Unknown mode")
    rules = Path(__file__).with_name("go2-common.md").read_text(encoding="utf-8").strip()
    if not rules:
        raise ValueError("Empty Go2 instructions")
    return rules


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", nargs="?", default="both", choices=("simulation", "real", "both"))
    print(compose(parser.parse_args().mode))
