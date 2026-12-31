import sys
import tomllib
from pathlib import Path

import stm32g4


def generate(cfg):
    if cfg["target"]["backend"] != "stm32g4":
        raise ValueError("target.backend: only stm32g4 is implemented")
    return stm32g4.generate(cfg)


def main():
    if len(sys.argv) != 3:
        raise SystemExit("usage: gen_config.py config.toml config.h")
    src, out = map(Path, sys.argv[1:])
    if src.resolve() == out.resolve():
        raise SystemExit("input and output must be different files")
    try:
        with src.open("rb") as source:
            header = generate(tomllib.load(source))
    except (ValueError, KeyError, TypeError) as error:
        raise SystemExit(f"configuration error: {error}") from error
    out.write_text(header, encoding="utf-8")


if __name__ == "__main__":
    main()
