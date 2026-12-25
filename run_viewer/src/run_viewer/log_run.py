"""Logs a run to Rerun: what is where in the entity tree, on which timeline, and how the viewer lays it out."""

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from run_viewer.run_folder import Run, read_cloud

# Time since the first scan (it lines up runs of different recordings), the stamp as the files have it, and the
# keyframe's id, which steps from one keyframe to the next.
RUN_TIME = "run_time"
STAMP = "stamp"
KEYFRAME = "keyframe"

TRAJECTORY_COLOR = (255, 160, 0)
KEYFRAME_COLOR = (255, 220, 150)
# White: the one colour the map's rainbow does not have.
KEYFRAME_CLOUD_COLOR = (255, 255, 255)
ODOMETRY_COLOR = (130, 130, 130)
LOOP_COLOR = (255, 40, 40)
# The colours of the axes drawn at the sensor.
AXIS_COLORS = {"x": (255, 60, 60), "y": (60, 220, 60), "z": (80, 120, 255)}


def intensity_colors(intensity: np.ndarray) -> np.ndarray:
    """The rainbow of the live viewer (`client/points.py`): intensity 0 to 255, from red to violet."""
    value = 1.0 - np.clip(intensity / 255.0, 0.0, 1.0)
    knots = np.linspace(0.0, 1.0, 6)
    channels = ([1, 0, 0, 0, 1, 1], [0, 0, 1, 1, 1, 0], [1, 1, 1, 0, 0, 0])
    return np.stack([np.interp(value, knots, channel) * 255.0 for channel in channels], axis=1).astype(np.uint8)


def blueprint(run: Run) -> rrb.Blueprint:
    side = [
        rrb.TimeSeriesView(origin="/position", name="Position (m)"),
        rrb.TextDocumentView(origin="/run", name="run.json"),
    ]
    if run.has_images():
        side.insert(0, rrb.Spatial2DView(origin="/image", name="Keyframe image"))
    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Spatial3DView(origin="/world", name="Run"),
            rrb.Vertical(*side),
            column_shares=[3, 1],
        ),
        rrb.TimePanel(timeline=RUN_TIME),
    )


def log_run(run: Run) -> None:
    """Sends the whole run to the current recording."""
    rr.send_recording_name(run.folder.resolve().name)
    rr.send_blueprint(blueprint(run))
    rr.log("run", rr.TextDocument((run.folder / "run.json").read_text()), static=True)
    rr.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    if run.map is not None:
        cloud = read_cloud(run.map)
        rr.log(
            "world/map", rr.Points3D(cloud.points, colors=intensity_colors(cloud.intensity), radii=0.01), static=True
        )
    _log_trajectory(run)
    if run.keyframes:
        _log_graph(run)
        _log_keyframes(run)


def _log_trajectory(run: Run) -> None:
    positions = run.poses[:, :3]
    rr.log(
        "world/trajectory",
        rr.LineStrips3D([positions], colors=TRAJECTORY_COLOR, radii=rr.Radius.ui_points(1.5)),
        static=True,
    )
    times = [
        rr.TimeColumn(RUN_TIME, duration=(run.stamps_ns - run.stamps_ns[0]).astype("timedelta64[ns]")),
        rr.TimeColumn(STAMP, timestamp=run.stamps_ns.astype("datetime64[ns]")),
    ]
    rr.log("world/sensor", rr.TransformAxes3D(0.5), static=True)
    rr.send_columns("world/sensor", times, rr.Transform3D.columns(translation=positions, quaternion=run.poses[:, 3:]))
    for axis, (name, color) in enumerate(AXIS_COLORS.items()):
        rr.log(f"position/{name}", rr.SeriesLines(colors=color, names=name), static=True)
        rr.send_columns(f"position/{name}", times, rr.Scalars.columns(scalars=positions[:, axis]))


def _log_graph(run: Run) -> None:
    positions = {keyframe.id: keyframe.pose[:3] for keyframe in run.keyframes}
    rr.log(
        "world/keyframes",
        rr.Points3D(list(positions.values()), colors=KEYFRAME_COLOR, radii=rr.Radius.ui_points(3.0)),
        static=True,
    )
    for name, loop, color in (("odometry", False, ODOMETRY_COLOR), ("loops", True, LOOP_COLOR)):
        lines = [(positions[edge.start], positions[edge.end]) for edge in run.edges if edge.loop == loop]
        if lines:
            rr.log(
                f"world/edges/{name}",
                rr.LineStrips3D(lines, colors=color, radii=rr.Radius.ui_points(1.0)),
                static=True,
            )


def _set_time(run: Run, stamp_ns: int) -> None:
    rr.set_time(RUN_TIME, duration=np.timedelta64(stamp_ns - int(run.stamps_ns[0]), "ns"))
    rr.set_time(STAMP, timestamp=np.datetime64(stamp_ns, "ns"))


def _log_keyframes(run: Run) -> None:
    """One entity whose value changes with time, not one per keyframe: the time cursor then selects the keyframe."""
    for keyframe in run.keyframes:
        _set_time(run, keyframe.stamp_ns)
        rr.set_time(KEYFRAME, sequence=keyframe.id)
        rr.log("world/keyframe", rr.Transform3D(translation=keyframe.pose[:3], quaternion=keyframe.pose[3:]))
        rr.log(
            "world/keyframe/cloud",
            rr.Points3D(read_cloud(keyframe.cloud).points, colors=KEYFRAME_CLOUD_COLOR, radii=0.015),
        )
        if run.has_images():
            # At the keyframe's stamp and not the image's own, so that cloud and image change together. Without the
            # Clear a keyframe that has no image would show the one before it.
            rr.log("image", rr.EncodedImage(path=keyframe.image) if keyframe.image else rr.Clear(recursive=False))
    rr.reset_time()
    for stamp_ns in run.localization_starts_ns():
        _set_time(run, stamp_ns)
        rr.log("world/keyframe/cloud", rr.Clear(recursive=False))
        if run.has_images():
            rr.log("image", rr.Clear(recursive=False))
