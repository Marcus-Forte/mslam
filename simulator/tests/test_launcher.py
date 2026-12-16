from msim.launcher import libpython_link, needs_relaunch


def test_needs_relaunch():
    assert needs_relaunch("darwin", False, False)
    assert not needs_relaunch("darwin", True, False)
    assert not needs_relaunch("darwin", False, True)
    assert not needs_relaunch("linux", False, False)


def test_libpython_link(tmp_path):
    venv, base = tmp_path / "venv", tmp_path / "base"
    (base / "lib").mkdir(parents=True)
    (venv / "lib").mkdir(parents=True)
    assert libpython_link(venv, base, "3.13") is None          # no target
    (base / "lib" / "libpython3.13.dylib").touch()
    link, target = libpython_link(venv, base, "3.13")
    assert link == venv / "lib" / "libpython3.13.dylib" and target.exists()
    link.symlink_to(target)
    assert libpython_link(venv, base, "3.13") is None          # already linked
