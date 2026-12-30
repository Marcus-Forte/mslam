from pathlib import Path

import numpy as np
import pytest
from conftest import CONFIG
from PIL import Image

from run_viewer.camera import CameraError, check_image_sizes, read_camera

REPOSITORY = Path(__file__).parents[2]


@pytest.fixture
def config(tmp_path: Path) -> Path:
    path = tmp_path / "config.jsonc"
    path.write_text(CONFIG)
    return path


def test_reads_every_value(config: Path) -> None:
    camera = read_camera(config)
    assert camera is not None
    assert (camera.width, camera.height) == (640, 480)
    assert (camera.fx, camera.fy, camera.cx, camera.cy) == (415.5, 416.5, 319.5, 239.5)
    assert (camera.translation.tolist(), camera.rotation.tolist()) == ([0.05, -0.03, 0.1], [0.1, 0.2, 0.3])
    assert camera.time_offset_ns() == -7_500_000


def test_reads_the_configuration_of_the_deployment() -> None:
    camera = read_camera(REPOSITORY / "deployment" / "config" / "mslam.jsonc")
    assert camera is not None
    assert (camera.width, camera.height) == (1536, 864)


@pytest.mark.parametrize("text", ['{ "camera": true }', '{ "camera_calibration": null }'])
def test_a_configuration_without_a_calibration(config: Path, text: str) -> None:
    config.write_text(text)
    assert read_camera(config) is None


def test_the_mounting_rotation_is_that_of_mslam(config: Path) -> None:
    # R = Rx * Ry * Rz, so the angles come back as in rotationToEuler() (src/slam/Transform.cc).
    camera = read_camera(config)
    assert camera is not None
    r = camera.mounting_rotation()
    angles = [np.arctan2(-r[1, 2], r[2, 2]), np.arcsin(r[0, 2]), np.arctan2(-r[0, 1], r[0, 0])]
    np.testing.assert_allclose(angles, [0.1, 0.2, 0.3])
    np.testing.assert_allclose(r @ r.T, np.eye(3), atol=1e-12)


@pytest.mark.parametrize(
    ("old", "new", "message"),
    [
        ('"width": 640, ', "", "KeyError: 'width'"),
        ("415.5", '"wide"', "ValueError"),
        ("[0.05, -0.03, 0.1]", "[0.05, -0.03]", "ValueError"),
        ("319.5", "null", "TypeError"),
        (CONFIG, '{ "camera_calibration": [] }', "TypeError"),
        (CONFIG, "[]", "AttributeError"),
        (CONFIG, "{", "JSONDecodeError"),
    ],
)
def test_names_the_file_it_cannot_use(config: Path, old: str, new: str, message: str) -> None:
    assert old in CONFIG
    config.write_text(CONFIG.replace(old, new))
    with pytest.raises(CameraError, match=f"config.jsonc: {message}"):
        read_camera(config)


def test_names_a_missing_file(tmp_path: Path) -> None:
    with pytest.raises(CameraError, match="config.jsonc: FileNotFoundError"):
        read_camera(tmp_path / "config.jsonc")


def test_refuses_images_of_another_size(config: Path, tmp_path: Path) -> None:
    camera = read_camera(config)
    assert camera is not None
    right, wrong, broken = (tmp_path / f"{name}.jpg" for name in ("right", "wrong", "broken"))
    Image.new("RGB", (640, 480)).save(right)
    Image.new("RGB", (480, 640)).save(wrong)
    broken.write_bytes(b"not an image")
    check_image_sizes(camera, [right, broken])
    with pytest.raises(CameraError, match="for images of 640x480, wrong.jpg has 480x640"):
        check_image_sizes(camera, [right, wrong])
