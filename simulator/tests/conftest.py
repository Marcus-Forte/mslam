from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="session")
def single_room():
    from msim.scene import load_scene
    return load_scene(ROOT / "scenes" / "single_room.yaml")


@pytest.fixture(scope="session")
def two_rooms():
    from msim.scene import load_scene
    return load_scene(ROOT / "scenes" / "two_rooms.yaml")


@pytest.fixture(autouse=True)
def no_mjpython_relaunch(monkeypatch):
    """On macOS `serve` re-executes itself under mjpython, which in a test would replace pytest and end the run
    early with status 0."""
    from msim.launcher import GUARD_ENV
    monkeypatch.setenv(GUARD_ENV, "1")
