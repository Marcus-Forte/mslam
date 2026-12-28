import shutil
from pathlib import Path

import numpy as np
import pytest
from conftest import KEYFRAME_SCANS, SCANS, edit_info, stamp_ns, write_ply

from run_viewer.run_folder import Edge, Run, RunError, read_cloud, read_info, read_run


def read(folder: Path) -> Run:
    info = read_info(folder / "run.json")
    assert info is not None
    return read_run(folder, info)


def test_reads_a_run(run_folder: Path) -> None:
    run = read(run_folder)
    assert run.stamps_ns.tolist() == [stamp_ns(scan) for scan in range(SCANS)]  # to the nanosecond
    np.testing.assert_array_equal(run.poses[2], [2.5, 0, 1, 0, 0, 0.707106781, 0.707106781])
    assert [keyframe.stamp_ns for keyframe in run.keyframes] == [stamp_ns(scan) for scan in KEYFRAME_SCANS]
    assert [keyframe.image and keyframe.image.name for keyframe in run.keyframes] == ["0000.jpg", None, "0002.jpg"]
    assert run.edges == [Edge(0, 1, False), Edge(1, 2, False), Edge(0, 2, True)]
    assert run.localization_starts_ns() == [stamp_ns(5)]


def test_an_odometry_run_has_no_keyframes(run_folder: Path) -> None:
    for name in ("keyframes", "images"):
        shutil.rmtree(run_folder / name)
    for name in ("keyframes.csv", "edges.csv"):
        (run_folder / name).unlink()
    edit_info(run_folder, counts={"keyframes": 0, "odometry_edges": 0, "loop_closures": 0, "images": 0})
    run = read(run_folder)
    assert (run.keyframes, run.edges, run.has_images()) == ([], [], False)


def test_a_localization_run_has_no_map(run_folder: Path) -> None:
    (run_folder / "map.ply").unlink()
    edit_info(run_folder, counts={"map_points": 0})
    assert read(run_folder).map is None


def test_refuses_another_format_version(run_folder: Path) -> None:
    edit_info(run_folder, format_version=3)
    with pytest.raises(RunError, match="format version 3, this program reads 1 and 2"):
        read(run_folder)


def test_reads_a_version_1_run_without_normals(run_folder: Path) -> None:
    write_ply(run_folder / "map.ply", np.arange(20).reshape(5, 4))
    edit_info(run_folder, format_version=1)
    path = read(run_folder).map
    assert path is not None
    np.testing.assert_array_equal(read_cloud(path).intensity, [3, 7, 11, 15, 19])


def test_leaves_the_run_json_of_other_programs(tmp_path: Path) -> None:
    (tmp_path / "run.json").write_text('{"format_version": 1}')
    assert read_info(tmp_path / "run.json") is None


def test_refuses_files_that_do_not_match_run_json(run_folder: Path) -> None:
    edit_info(run_folder, counts={"poses": SCANS + 1})
    with pytest.raises(RunError, match="6 poses in the files, 7 in run.json"):
        read(run_folder)


def test_names_a_missing_file(run_folder: Path) -> None:
    (run_folder / "edges.csv").unlink()
    with pytest.raises(RunError, match="edges.csv"):
        read(run_folder)


def test_reads_a_cloud(run_folder: Path) -> None:
    cloud = read_cloud(run_folder / "map.ply")
    np.testing.assert_array_equal(cloud.points[1], [4, 5, 6])
    np.testing.assert_array_equal(cloud.intensity, [3, 7, 11, 15, 19])


def test_refuses_a_cut_or_foreign_cloud(run_folder: Path) -> None:
    path = run_folder / "map.ply"
    data = path.read_bytes()
    path.write_bytes(data[:-1])
    with pytest.raises(RunError, match="139 bytes of points, 140 expected"):
        read_cloud(path)
    for changed in (
        data.replace(b"float intensity", b"double intensity"),
        data.replace(b"property float nz\n", b""),
    ):
        path.write_bytes(changed)
        with pytest.raises(RunError, match="not a cloud written by mslam"):
            read_cloud(path)
