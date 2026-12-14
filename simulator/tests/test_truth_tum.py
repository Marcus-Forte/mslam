"""Ground truth as a TUM trajectory (`msim gt-to-tum`) and `msim compare` with TUM estimates and frames."""

import math

import numpy as np
import pytest

from msim.cli import main
from msim.compare import (CSV_OFFSET_NS, Errors, Estimate, Trajectory, compare, gt_in_slam_frame, gt_to_tum, leading_identical_rows,
                          load_estimate, load_gt, reference_frame)
from msim.geometry import quat_from_rot, rot_from_yaw_pitch, rot_z, rpy_from_rot
from msim.tum import format_stamp, parse_stamp, read_tum, write_tum

SCAN_NS = 48_000_000
T0 = 1_000_047_995_000      # first gt stamp of the simulator: start 1e12 ns + 47.995 ms


def make_gt(path, n=6, start=(-1.0, -1.5, 1.2), yaw0=math.radians(75.0)):
    """A --gt-log file: the sensor drives along its heading, turning a little, with a pitch on the last rows."""
    rows = ["timestamp_ns,seq,x,y,z,qw,qx,qy,qz,roll,pitch,yaw"]
    p = np.array(start, float)
    for k in range(n):
        yaw = yaw0 + 0.05 * k
        pitch = 0.02 * max(k - 3, 0)
        R = rot_from_yaw_pitch(yaw, pitch)
        w, x, y, z = quat_from_rot(R)
        roll_, pitch_, yaw_ = rpy_from_rot(R)
        rows.append(f"{T0 + k * SCAN_NS},{k},{p[0]:.9f},{p[1]:.9f},{p[2]:.9f},{w:.9f},{x:.9f},{y:.9f},{z:.9f},"
                    f"{roll_:.9f},{pitch_:.9f},{yaw_:.9f}")
        p = p + 0.1 * R[:, 0]
    path.write_text("\n".join(rows) + "\n")
    return path


# ---------------- stamps ------------------------------------------------------------------------

def test_stamp_format_is_exact_integer_ns():
    assert format_stamp(T0) == "1000.047995000"
    assert format_stamp(0) == "0.000000000"
    assert format_stamp(1) == "0.000000001"
    # 2**53 + 1 ns is not representable as a double: the string must still be exact
    assert format_stamp(2 ** 53 + 1) == "9007199.254740993"
    with pytest.raises(ValueError):
        format_stamp(-1)


def test_stamp_round_trip_and_mslam_rounding():
    for t in (0, 1, 999_999_999, 1_000_000_000, T0, 2 ** 53 + 1, 4_000_000_000_123_456_789):
        assert parse_stamp(format_stamp(t)) == t
    assert parse_stamp("5") == 5_000_000_000 and parse_stamp("5.5") == 5_500_000_000
    assert parse_stamp("1.0000000004") == 1_000_000_000 and parse_stamp("1.0000000005") == 1_000_000_001
    for bad in ("", "-1.0", "1.2.3", "1e3", "abc", ".5"):
        with pytest.raises(ValueError):
            parse_stamp(bad)


# ---------------- gt-to-tum ---------------------------------------------------------------------

def test_gt_to_tum_round_trip_world(tmp_path):
    gt_csv = make_gt(tmp_path / "gt.csv")
    out = tmp_path / "gt.tum"
    assert gt_to_tum(str(gt_csv), str(out), "world") == 6
    gt = load_gt(str(gt_csv))
    tum = read_tum(out)
    assert np.array_equal(tum.t_ns, gt.t_ns)                       # integer stamps, bit for bit
    assert np.abs(tum.p - gt.p).max() < 1e-9
    assert np.abs(tum.R - gt.R).max() < 2e-9
    # the file text: 8 fields per row, increasing stamps, unit quaternion with w >= 0
    rows = [ln.split() for ln in out.read_text().splitlines() if ln and not ln.startswith("#")]
    assert all(len(r) == 8 for r in rows)
    assert rows[0][0] == "1000.047995000"
    for r in rows:
        q = np.array([float(v) for v in r[4:]])
        assert abs(np.linalg.norm(q) - 1.0) < 1e-8 and q[3] >= 0


def test_gt_to_tum_header_says_translation_deskew_and_names_frame_and_source(tmp_path):
    gt_csv = make_gt(tmp_path / "gt.csv")
    out = tmp_path / "gt.tum"
    gt_to_tum(str(gt_csv), str(out), "world")
    header = [ln for ln in out.read_text().splitlines() if ln.startswith("#")]
    # dense_cloud reads the token between `# deskew =` and the next ':' or blank
    deskew = [ln for ln in header if ln[1:].strip().startswith("deskew =")]
    assert len(deskew) == 1 and deskew[0][1:].strip()[len("deskew ="):].strip().split(":")[0].split()[0] == "translation"
    assert any(ln.startswith("# frame = world") for ln in header)
    assert any(ln == "# source = gt.csv" for ln in header)
    assert any("last point" in ln for ln in header)
    # not a mapping or localization estimate: the init-window heuristic of compare must not fire on it
    assert not any(ln.startswith("# frame = map (localized") for ln in header)


def test_gt_to_tum_frame_first_reanchors_to_the_first_pose(tmp_path):
    gt_csv = make_gt(tmp_path / "gt.csv")
    world, first = tmp_path / "w.tum", tmp_path / "f.tum"
    gt_to_tum(str(gt_csv), str(world), "world")
    gt_to_tum(str(gt_csv), str(first), "first")
    w, f = read_tum(world), read_tum(first)
    assert np.abs(f.p[0]).max() < 1e-9 and np.abs(f.R[0] - np.eye(3)).max() < 1e-9
    _, _, yaw0 = rpy_from_rot(w.R[0])
    A = rot_z(-yaw0)
    assert np.abs(f.p - (w.p - w.p[0]) @ A.T).max() < 1e-8
    assert np.abs(f.R - np.einsum("ij,njk->nik", A, w.R)).max() < 1e-8
    assert np.array_equal(w.t_ns, f.t_ns)
    # the same pose as msim compare uses
    ref = gt_in_slam_frame(load_gt(str(gt_csv)))
    assert np.abs(f.p - ref.p).max() < 1e-9


def test_gt_to_tum_cli(tmp_path, capsys):
    gt_csv = make_gt(tmp_path / "gt.csv")
    out = tmp_path / "out.tum"
    assert main(["gt-to-tum", str(gt_csv), "-o", str(out)]) == 0           # default frame: world
    assert "frame world" in capsys.readouterr().out
    assert read_tum(out).p[0] == pytest.approx([-1.0, -1.5, 1.2], abs=1e-9)
    assert main(["gt-to-tum", str(gt_csv), "-o", str(out), "--frame", "first"]) == 0
    assert read_tum(out).p[0] == pytest.approx([0, 0, 0], abs=1e-9)


# ---------------- compare: formats, offsets ------------------------------------------------------

def write_csv_estimate(path, traj, offset_ns):
    """A bench_slam --trajectory file: stamped with the scan's FIRST point, mslam's Euler angles (Rx Ry Rz)."""
    rows = ["timestamp_ns,x,y,z,roll,pitch,yaw,vx,vy,vz"]
    for t, p, R in zip(traj.t_ns, traj.p, traj.R):
        # R = Rx(r) Ry(p) Rz(y)
        pitch = math.asin(max(-1.0, min(1.0, R[0, 2])))
        roll = math.atan2(-R[1, 2], R[2, 2])
        yaw = math.atan2(-R[0, 1], R[0, 0])
        rows.append(f"{int(t) - offset_ns},{p[0]:.9f},{p[1]:.9f},{p[2]:.9f},{roll:.9f},{pitch:.9f},{yaw:.9f},0,0,0")
    path.write_text("\n".join(rows) + "\n")


def test_compare_reads_tum_with_offset_zero_and_csv_with_the_scan_duration(tmp_path):
    gt_csv = make_gt(tmp_path / "gt.csv")
    gt = load_gt(str(gt_csv))
    ref = gt_in_slam_frame(gt)
    tum = tmp_path / "est.tum"
    gt_to_tum(str(gt_csv), str(tum), "first")
    est = load_estimate(str(tum))
    assert est.kind == "tum" and est.offset_ns == 0
    err = compare(gt, est)
    assert err.n == 6 and err.n_unmatched == 0 and err.pos_err.max() < 1e-8 and err.rot_err.max() < 1e-8

    csv = tmp_path / "est.csv"
    write_csv_estimate(csv, ref, CSV_OFFSET_NS)
    est = load_estimate(str(csv))
    assert est.kind == "csv" and est.offset_ns == CSV_OFFSET_NS == 47_995_000
    err = compare(gt, est)
    assert err.n == 6 and err.pos_err.max() < 1e-8 and err.rot_err.max() < 1e-7
    # a TUM file read with the CSV's offset matches nothing
    with pytest.raises(ValueError, match="no timestamps"):
        compare(gt, load_estimate(str(tum)), CSV_OFFSET_NS)


def test_compare_counts_estimate_rows_without_a_ground_truth_match(tmp_path):
    gt_csv = make_gt(tmp_path / "gt.csv")
    gt = load_gt(str(gt_csv))
    ref = gt_in_slam_frame(gt)
    t = np.concatenate([ref.t_ns, ref.t_ns[-1:] + SCAN_NS, ref.t_ns[-1:] + 2 * SCAN_NS])
    p = np.concatenate([ref.p, ref.p[-1:], ref.p[-1:]])
    R = np.concatenate([ref.R, ref.R[-1:], ref.R[-1:]])
    err = compare(gt, Trajectory(t, p, R), 0)
    assert (err.n, err.n_estimate, err.n_unmatched) == (6, 8, 2)
    assert "2 of 8 estimate rows without a ground-truth match" in err.summary()


# ---------------- compare: frames ----------------------------------------------------------------

def test_frames_world_first_and_frame_of(tmp_path):
    other_csv = make_gt(tmp_path / "other.csv", start=(-2.5, 0.0, 1.2), yaw0=0.0)
    gt_csv = make_gt(tmp_path / "gt.csv")                       # start (-1, -1.5, 1.2), heading 75 deg
    gt, other = load_gt(str(gt_csv)), load_gt(str(other_csv))

    # world: the ground truth is not touched
    assert reference_frame(gt, "world") is gt
    assert compare(gt, Trajectory(gt.t_ns, gt.p, gt.R), 0, "world").pos_err.max() == 0.0
    # an estimate in the world frame is wrong in the default (first) frame
    assert compare(gt, Trajectory(gt.t_ns, gt.p, gt.R), 0, "first").pos_err.max() > 1.0

    # frame_of: the loop's frame has its origin at (-2.5, 0, 1.2), heading 0: the relocalize start is (1.5, -1.5, 0)
    ref = reference_frame(gt, "first", other)
    assert ref.p[0] == pytest.approx([1.5, -1.5, 0.0], abs=1e-9)
    assert rpy_from_rot(ref.R[0])[2] == pytest.approx(math.radians(75.0), abs=1e-9)
    err = compare(gt, Trajectory(ref.t_ns, ref.p, ref.R), 0, "first", other)
    assert err.pos_err.max() < 1e-12 and err.rot_err.max() < 1e-12
    # frame_of its own log is the default first-pose frame
    own = reference_frame(gt, "first", gt)
    assert np.abs(own.p - gt_in_slam_frame(gt).p).max() == 0

    # a heading anchor: another log that starts rotated by 90 deg turns the frame
    rot_csv = make_gt(tmp_path / "rot.csv", start=(0.0, 0.0, 0.0), yaw0=math.pi / 2)
    ref90 = reference_frame(gt, "first", load_gt(str(rot_csv)))
    # origin (0,0,0) heading 90 deg: world (x, y) -> (y, -x)
    assert ref90.p[0] == pytest.approx([-1.5, 1.0, 1.2], abs=1e-9)


def test_cli_compare_frame_options(tmp_path, capsys):
    other_csv = make_gt(tmp_path / "other.csv", start=(-2.5, 0.0, 1.2), yaw0=0.0)
    gt_csv = make_gt(tmp_path / "gt.csv")
    tum = tmp_path / "w.tum"
    gt_to_tum(str(gt_csv), str(tum), "world")
    assert main(["compare", str(gt_csv), str(tum), "--frame", "world"]) == 0
    out = capsys.readouterr().out
    assert "6 poses matched" in out and "mean 0.0000" in out and "0 of 6 estimate rows without" in out
    # a run in the first-pose frame of another log
    ref = reference_frame(load_gt(str(gt_csv)), "first", load_gt(str(other_csv)))
    est = tmp_path / "e.tum"
    write_tum(est, ref.t_ns, ref.p, ref.R, ["frame = map (loop)"])
    assert main(["compare", str(gt_csv), str(est), "--frame-of", str(other_csv)]) == 0
    assert "mean 0.0000" in capsys.readouterr().out
    # the two options exclude each other
    with pytest.raises(SystemExit):
        main(["compare", str(gt_csv), str(est), "--frame", "world", "--frame-of", str(other_csv)])


# ---------------- compare: the init window --------------------------------------------------------

def localization_estimate(gt_csv, n_init, header_line="frame = map (localized against m.ply, frozen)"):
    gt = load_gt(str(gt_csv))
    p, R = gt.p.copy(), gt.R.copy()
    p[:n_init] = p[0]                    # the init window rows all carry the accepted pose
    R[:n_init] = R[0]
    p[n_init:, 0] += 0.01                # tracked rows: 10 mm off in x
    return Trajectory(gt.t_ns, p, R), [header_line]


def test_init_rows_are_found_from_the_repeated_pose_and_reported_separately(tmp_path):
    gt_csv = make_gt(tmp_path / "gt.csv", n=12)
    traj, header = localization_estimate(gt_csv, 4)
    assert leading_identical_rows(traj) == 4
    err = compare(load_gt(str(gt_csv)), Estimate(traj, "tum", 0, header), frame="world")
    assert err.init_rows == 4
    assert err.stats("init")["n"] == 4 and err.stats("after")["n"] == 8
    assert err.stats("after")["pos_mean"] == pytest.approx(0.01, abs=1e-9)
    assert err.stats("init")["pos_max"] > 0.0   # this toy sensor moves, so the repeated pose is off from row 1 on
    text = err.summary()
    assert "init rows" in text and "after init: 8 matched" in text
    # explicit split wins, 0 switches it off
    err = compare(load_gt(str(gt_csv)), Estimate(traj, "tum", 0, header), frame="world", after_init=6)
    assert err.init_rows == 6 and err.stats("after")["n"] == 6
    err = compare(load_gt(str(gt_csv)), Estimate(traj, "tum", 0, header), frame="world", after_init=0)
    assert err.init_rows == 0 and "after init" not in err.summary()
    # a mapping estimate (no localization line) is never split
    err = compare(load_gt(str(gt_csv)), Estimate(traj, "tum", 0, ["frame = odom"]), frame="world")
    assert err.init_rows == 0


def test_summary_without_matches_is_reported_not_raised_for_the_after_init_part():
    err_rows = np.zeros(3)
    e = Errors(3, err_rows, err_rows, 1.0, 3, np.arange(3), init_rows=3, init_rule="given")
    text = e.summary()
    assert "after init: 0 matched" in text


def test_mapping_tum_seed_rows_are_the_rows_before_initialization(tmp_path):
    gt_csv = make_gt(tmp_path / "gt.csv", n=12)
    gt = load_gt(str(gt_csv))
    ref = gt_in_slam_frame(gt)
    p = ref.p.copy()
    p[3:, 0] += 0.002                  # registered rows: 2 mm off
    header = ["frame = odom (odometry strategy: no loop correction)", "seed rows = 3 (identity, not registered)"]
    err = compare(gt, Estimate(Trajectory(ref.t_ns, p, ref.R), "tum", 0, header))
    assert err.init_rows == 3 and "seed scans" in err.init_rule
    assert err.stats("after")["n"] == 9 and err.stats("after")["pos_max"] == pytest.approx(0.002, abs=1e-9)
    err = compare(gt, Estimate(Trajectory(ref.t_ns, p, ref.R), "tum", 0, ["seed rows = 0 (x)"]))
    assert err.init_rows == 0
