"""Provision one local board/host key before compiling. Never print the key."""
from pathlib import Path
import secrets

KEY = Path(__file__).resolve().parents[1] / ".codex-local" / "clip_key.h"

if __name__ == "__main__":
    KEY.parent.mkdir(exist_ok=True)
    with KEY.open("x", encoding="ascii") as f:
        f.write(",".join(str(b) for b in secrets.token_bytes(32)) + "\n")
