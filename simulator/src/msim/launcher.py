"""macOS viewer launch: the MuJoCo passive viewer must run under `mjpython`.

`ensure_mjpython()` re-executes the current command under `mjpython` when needed, and repairs the
`libpython3.13.dylib` link that uv's standalone Python lacks, so `uv run msim serve ...` just works.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

GUARD_ENV = "MSIM_UNDER_MJPYTHON"


def under_mjpython() -> bool:
    if os.environ.get(GUARD_ENV):
        return True
    try:
        import mujoco.viewer as v
        return isinstance(v._MJPYTHON, v._MjPythonBase)
    except Exception:
        return False


def needs_relaunch(platform: str, headless: bool, already: bool) -> bool:
    return platform == "darwin" and not headless and not already


def libpython_link(prefix: Path, base_prefix: Path, version: str) -> tuple[Path, Path] | None:
    """(link, target) to create in the venv when `.venv/lib` lacks libpython, else None."""
    name = f"libpython{version}.dylib"
    link, target = prefix / "lib" / name, base_prefix / "lib" / name
    if link.exists() or not target.exists():
        return None
    return link, target


def ensure_mjpython(headless: bool) -> None:
    if not needs_relaunch(sys.platform, headless, under_mjpython()):
        return
    mjpython = Path(sys.prefix) / "bin" / "mjpython"
    if not mjpython.exists():
        sys.exit(f"msim: the viewer needs mjpython on macOS, not found at {mjpython}; run `uv sync` in simulator/")
    fix = libpython_link(Path(sys.prefix), Path(sys.base_prefix), f"{sys.version_info.major}.{sys.version_info.minor}")
    if fix:
        fix[0].parent.mkdir(parents=True, exist_ok=True)
        fix[0].symlink_to(fix[1])
        print(f"msim: linked {fix[0]} -> {fix[1]} (needed by mjpython)", flush=True)
    os.environ[GUARD_ENV] = "1"
    sys.stdout.flush()
    os.execv(str(mjpython), [str(mjpython), "-m", "msim", *sys.argv[1:]])
