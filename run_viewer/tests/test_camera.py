from pathlib import Path

import numpy as np
import pytest
from conftest import CAMERA
from PIL import Image

from run_viewer.camera import CameraError, check_image_sizes, load_camera

REPOSITORY = Path(__file__).parents[2]


@pytest.fixture
def camera_file(tmp_path: Path) -> Path:
    path = tmp_path / "camera.jsonc"
    path.write_text(CAMERA)
    return path


def test_reads_every_value(camera_file: Path) -> None:
    camera = load_camera(camera_file)
    assert (camera.name, camera.width, camera.height) == ("camera.jsonc", 640, 480)
    assert (camera.fx, camera.fy, camera.cx, camera.cy) == (415.5, 416.5, 319.5, 239.5)
    assert (camera.translation, camera.rotation) == ([0.05, -0.03, 0.1], [0.1, 0.2, 0.3])
    assert camera.time_offset_ns() == -7_500_000


def test_the_placeholder_of_the_repository_is_valid() -> None:
    camera = load_camera(REPOSITORY / "config" / "camera_placeholder.jsonc")
    assert (camera.width, camera.height) == (1536, 864)


def test_the_mounting_rotation_is_that_of_mslam(camera_file: Path) -> None:
    # R = Rx * Ry * Rz, so the angles come back as in rotationToEuler() (src/slam/Transform.cc).
    r = load_camera(camera_file).mounting_rotation()
    angles = [np.arctan2(-r[1, 2], r[2, 2]), np.arcsin(r[0, 2]), np.arctan2(-r[0, 1], r[0, 0])]
    np.testing.assert_allclose(angles, [0.1, 0.2, 0.3])
    np.testing.assert_allclose(r @ r.T, np.eye(3), atol=1e-12)


def test_only_comments_are_taken_out(camera_file: Path) -> None:
    camera_file.write_text(CAMERA.replace('"fx"', '/* "fx": 1,\n // */ "fx"'))
    assert load_camera(camera_file).fx == 415.5
    # The "//" in a string is none: the key arrives whole.
    camera_file.write_text(CAMERA.replace('"fx"', '"see http://x": 1, "fx"'))
    with pytest.raises(CameraError, match="unknown key 'see http://x'"):
        load_camera(camera_file)


# As in test/test_camera_config.cc: mslam and this program take the same files.
@pytest.mark.parametrize(
    ("old", "new", "message"),
    [
        ('"width": 640, ', "", "'width' is missing"),
        (',\n  "time_offset_ms": -7.5', "", "'time_offset_ms' is missing"),
        ('"fx"', '"distortion": [0.1], "fx"', "unknown key 'distortion'"),
        ("640", "0", "'width' must"),
        ("640", "640.5", "'width' must"),
        ("480", "-480", "'height' must"),
        ("480", "true", "'height' must"),
        ("415.5", "0", "'fx' must"),
        ("416.5", '"416.5"', "'fy' must"),
        ("319.5", "[319.5]", "'cx' must"),
        ("239.5", "NaN", "'cy' must"),
        ("[0.05, -0.03, 0.1]", "[50, -30, 100]", "'translation' must"),  # mm
        ("[0.1, 0.2, 0.3]", "[0.1, 0.2]", "'rotation' must"),
        ("-7.5", "-7500", "'time_offset_ms' must"),  # us
        (CAMERA, "[]", "the top level must be an object"),
        (CAMERA, "{", "camera.jsonc: Expecting"),
    ],
)
def test_refuses_a_bad_file(camera_file: Path, old: str, new: str, message: str) -> None:
    assert old in CAMERA
    camera_file.write_text(CAMERA.replace(old, new))
    with pytest.raises(CameraError, match=message):
        load_camera(camera_file)


def test_names_a_missing_file(tmp_path: Path) -> None:
    with pytest.raises(CameraError, match="nowhere.jsonc"):
        load_camera(tmp_path / "nowhere.jsonc")


def test_refuses_images_of_another_size(camera_file: Path, tmp_path: Path) -> None:
    camera = load_camera(camera_file)
    right, wrong, broken = (tmp_path / f"{name}.jpg" for name in ("right", "wrong", "broken"))
    Image.new("RGB", (640, 480)).save(right)
    Image.new("RGB", (480, 640)).save(wrong)
    broken.write_bytes(b"not an image")
    check_image_sizes(camera, [right, broken])
    with pytest.raises(CameraError, match="camera.jsonc is for images of 640x480, .*wrong.jpg has 480x640"):
        check_image_sizes(camera, [right, wrong])
