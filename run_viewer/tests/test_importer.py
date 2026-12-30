"""Through Rerun itself: `rerun <run>/run.json` finds the importer on the PATH, and the file it saves is read back."""

import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pyarrow as pa
import pytest
import rerun as rr
from conftest import (
    CAMERA,
    IMAGE_DELAY_NS,
    JPEG,
    KEYFRAME_SCANS,
    SCAN_NS,
    SCANS,
    edit_info,
    point_of_keyframe,
    stamp_ns,
    write_ply,
)
from PIL import Image
from rerun.chunk import RrdReader

from run_viewer.log_run import intensity_colors

BIN = Path(sys.executable).parent


def run_program(name: str, *args: object) -> subprocess.CompletedProcess:
    env = os.environ | {"PATH": f"{BIN}{os.pathsep}{os.environ['PATH']}"}
    return subprocess.run([BIN / name, *map(str, args)], check=False, env=env, capture_output=True, timeout=60)


def open_in_rerun(run_json: Path) -> dict[str, list[dict]]:
    """The rows of each entity in time order, each a dict of its columns."""
    saved = run_json.parent.parent / "saved.rrd"
    # `--port auto`: without it, saving fails while a viewer is open on this machine.
    result = run_program("rerun", run_json, "--save", saved, "--port", "auto")
    assert result.returncode == 0, result.stderr.decode()
    rows: dict[str, list[dict]] = {}
    for chunk in RrdReader(saved).stream().to_chunks():
        batch = chunk.to_record_batch()
        columns = [
            # Python's own times have no nanoseconds.
            column.cast(pa.int64()) if pa.types.is_temporal(column.type) else column
            for column in batch.columns
        ]
        table = pa.table(columns, names=batch.schema.names)
        rows.setdefault(str(chunk.entity_path), []).extend(table.to_pylist())
    for entity in rows.values():
        entity.sort(key=lambda row: row.get("stamp") or 0)
    return rows


def hidden_by_the_layout(run_json: Path) -> list[str]:
    """The entities that the layout saved by open_in_rerun() does not show."""
    saved = RrdReader(run_json.parent.parent / "saved.rrd")
    hidden = []
    for blueprint in saved.blueprints():
        for chunk in saved.stream(store=blueprint).to_chunks():
            batch = chunk.to_record_batch()
            # This column alone: Python's own times have no nanoseconds, which the clock of Linux has.
            if (
                "EntityBehavior:visible" in batch.schema.names
                and [False] in batch["EntityBehavior:visible"].to_pylist()
            ):
                hidden.append(str(chunk.entity_path).partition("/overrides")[2].removesuffix("/visualizers"))
    return hidden


def tracked_by_the_camera(run_json: Path) -> list[str]:
    """The entity that the 3D view of the layout saved by open_in_rerun() follows."""
    saved = RrdReader(run_json.parent.parent / "saved.rrd")
    column = "EyeControls3D:tracking_entity"
    tracked = []
    for blueprint in saved.blueprints():
        for chunk in saved.stream(store=blueprint).to_chunks():
            batch = chunk.to_record_batch()
            if column in batch.schema.names:
                tracked += [entity for row in batch[column].to_pylist() for entity in row or []]
    return tracked


def values(rows: list[dict], component: str) -> list:
    return [row.get(component) for row in rows]


def test_rerun_shows_the_run(run_folder: Path) -> None:
    rows = open_in_rerun(run_folder / "run.json")
    assert {
        "/run",
        "/world/map",
        "/world/trajectory",
        "/world/sensor",
        "/world/keyframes",
        "/world/edges/odometry",
        "/world/edges/loops",
        "/world/keyframe/cloud",
        "/image",
        "/position/x",
    } <= rows.keys()
    assert not [entity for entity in rows if "garden" in entity]  # nothing from Rerun's own importers

    [tracked] = tracked_by_the_camera(run_folder / "run.json")
    assert tracked.startswith("world/sensor/")
    assert f"/{tracked}" in rows

    [whole] = rows["/world/map"]
    assert len(whole["Points3D:positions"]) == 5
    assert whole.get("stamp") is None  # static
    sensor = [row for row in rows["/world/sensor"] if row.get("stamp") is not None]
    assert values(sensor, "stamp") == [stamp_ns(scan) for scan in range(SCANS)]
    assert values(sensor, "run_time") == [stamp_ns(scan) - stamp_ns(0) for scan in range(SCANS)]

    keyframes = rows["/world/keyframe"]
    np.testing.assert_allclose(keyframes[1]["Transform3D:translation"], [[KEYFRAME_SCANS[1] + 0.5, 0, 1]])
    np.testing.assert_allclose(keyframes[1]["Transform3D:quaternion"], [[0, 0, 0.707106781, 0.707106781]], atol=1e-6)
    # The keyframes' clouds and images, then none at the stretch of localization.
    clouds = values(rows["/world/keyframe/cloud"], "Points3D:positions")
    assert [cloud and len(cloud) for cloud in clouds] == [1, 2, 3, None]
    images = values(rows["/image"], "EncodedImage:blob")
    # Empty and not absent: that is what takes the image before it away.
    assert [image and bytes(image[0]) for image in images] == [JPEG + b"0", [], JPEG + b"2", []]


def test_with_a_calibration_the_images_are_in_the_3d_view(run_folder: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    (run_folder.parent / "camera.jsonc").write_text(CAMERA)
    monkeypatch.chdir(run_folder.parent)
    monkeypatch.setenv("MSLAM_CAMERA", "camera.jsonc")

    rows = open_in_rerun(run_folder / "run.json")

    assert "/image" not in rows  # the image is there once
    [pinhole, *images] = rows["/world/image_sensor/camera/image"]
    assert values(images, "stamp") == [stamp_ns(scan) for scan in (*KEYFRAME_SCANS, 5)]
    blobs = values(images, "EncodedImage:blob")
    assert [blob and bytes(blob[0]) for blob in blobs] == [JPEG + b"0", [], JPEG + b"2", []]
    assert pinhole.get("stamp") is None  # static
    # Column by column. The centre of the first pixel is 0 in the file and 0.5 in Rerun.
    np.testing.assert_allclose(pinhole["Pinhole:image_from_camera"], [[415.5, 0, 0, 0, 416.5, 0, 320, 240, 1]])
    np.testing.assert_allclose(pinhole["Pinhole:resolution"], [[640, 480]])

    [mounting] = rows["/world/image_sensor/camera"]
    assert mounting.get("stamp") is None  # static
    np.testing.assert_allclose(mounting["Transform3D:translation"], [[0.05, -0.03, 0.1]], atol=1e-6)
    # Where the sensor was when the image was taken: the scan at stamp_ns(n) is at x = n + 0.5.
    sensor = rows["/world/image_sensor"]
    assert values(sensor, "stamp") == [stamp_ns(0), stamp_ns(4)]
    after = (IMAGE_DELAY_NS - 7_500_000) / SCAN_NS
    assert after > 1
    np.testing.assert_allclose(sensor[0]["Transform3D:translation"], [[0.5 + after, 0, 1]], atol=1e-6)
    np.testing.assert_allclose(sensor[1]["Transform3D:translation"], [[5.5, 0, 1]], atol=1e-6)  # after the last scan


def test_the_growing_map_has_one_piece_for_each_keyframe(run_folder: Path) -> None:
    seen = [point_of_keyframe(id) for id in range(3)]
    write_ply(run_folder / "map.ply", np.array([[*point, 0.0] for point in (seen[0], seen[1], seen[1], seen[2])]))
    edit_info(run_folder, counts={"map_points": 4})

    rows = open_in_rerun(run_folder / "run.json")

    pieces = rows["/world/map_growing"]
    stamps = [stamp_ns(scan) for scan in KEYFRAME_SCANS]
    assert values(pieces, "stamp") == stamps
    assert values(pieces, "run_time") == [stamp - stamp_ns(0) for stamp in stamps]
    assert values(pieces, "keyframe") == [0, 1, 2]
    assert [len(piece["Points3D:positions"]) for piece in pieces] == [1, 2, 1]
    [whole] = rows["/world/map"]
    for component in ("Points3D:positions", "Points3D:colors"):
        assert [value for piece in pieces for value in piece[component]] == whole[component]
    assert hidden_by_the_layout(run_folder / "run.json") == ["/world/map"]


@pytest.mark.parametrize("case", ["without keyframes", "started in localization"])
def test_a_map_that_cannot_grow_is_only_shown_whole(run_folder: Path, case: str) -> None:
    if case == "without keyframes":
        edit_info(run_folder, counts={"keyframes": 0, "images": 0, "odometry_edges": 0, "loop_closures": 0})
    else:
        modes = [
            {"mode": mode, "first_scan_ns": stamp_ns(scan)} for scan, mode in enumerate(("localization", "mapping"))
        ]
        edit_info(run_folder, modes=modes)

    rows = open_in_rerun(run_folder / "run.json")

    assert "/world/map_growing" not in rows
    assert len(rows["/world/map"][0]["Points3D:positions"]) == 5
    assert hidden_by_the_layout(run_folder / "run.json") == []


def test_a_run_without_images_has_no_image_stream(run_folder: Path) -> None:
    csv = run_folder / "keyframes.csv"
    lines = [
        line.partition(",images/")[0] + ",," if ",images/" in line else line for line in csv.read_text().split("\n")
    ]
    csv.write_text("\n".join(lines))
    edit_info(run_folder, counts={"images": 0})
    assert "/image" not in open_in_rerun(run_folder / "run.json")


@pytest.mark.parametrize("path", [".", "map.ply", "config.jsonc"])
def test_leaves_everything_but_run_json_to_rerun(run_folder: Path, path: str) -> None:
    result = run_program("rerun-importer-mslam", run_folder / path)
    assert (result.returncode, result.stdout) == (rr.EXTERNAL_IMPORTER_INCOMPATIBLE_EXIT_CODE, b"")


def test_says_why_it_refuses_a_run(run_folder: Path) -> None:
    edit_info(run_folder, format_version=3)
    result = run_program("rerun-importer-mslam", run_folder / "run.json")
    assert (result.returncode, result.stdout) == (1, b"")
    assert b"format version 3, this program reads 1 and 2" in result.stderr


def test_says_why_it_refuses_a_calibration(run_folder: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    camera = run_folder.parent / "camera.jsonc"
    monkeypatch.setenv("MSLAM_CAMERA", str(camera))
    result = run_program("rerun-importer-mslam", run_folder / "run.json")
    assert (result.returncode, result.stdout) == (1, b"")
    assert b"rerun-importer-mslam: camera calibration" in result.stderr
    assert b"No such file" in result.stderr

    camera.write_text(CAMERA)
    Image.new("RGB", (64, 48)).save(run_folder / "images" / "0002.jpg")
    result = run_program("rerun-importer-mslam", run_folder / "run.json")
    assert (result.returncode, result.stdout) == (1, b"")
    assert b"camera.jsonc is for images of 640x480" in result.stderr


def test_a_calibration_does_not_claim_the_files_of_others(run_folder: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("MSLAM_CAMERA", "nowhere.jsonc")
    result = run_program("rerun-importer-mslam", run_folder / "map.ply")
    assert result.returncode == rr.EXTERNAL_IMPORTER_INCOMPATIBLE_EXIT_CODE


def test_intensity_has_the_colours_of_the_live_viewer() -> None:
    # client/points.py intensity_to_colors(): 1 - intensity / 255 through the rainbow of msensor.
    colors = intensity_colors(np.array([0.0, 51.0, 127.5, 204.0, 255.0, 300.0]))
    np.testing.assert_allclose(
        colors, [[255, 0, 0], [255, 255, 0], [0, 255, 127], [0, 0, 255], [255, 0, 255], [255, 0, 255]], atol=1
    )
