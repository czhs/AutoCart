#!/usr/bin/env python3
"""Print -DGIT_HASH=0x<first 8 hex digits> for the HELLO frame (0 when not in a git checkout)."""
import subprocess

try:
    h = subprocess.check_output(["git", "rev-parse", "--short=8", "HEAD"], stderr=subprocess.DEVNULL, text=True).strip()
    int(h, 16)
except Exception:
    h = "0"
print(f"-DGIT_HASH=0x{h}u")
