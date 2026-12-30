"""Logs a run to Rerun: what is where in the entity tree, on which timeline, and how the viewer lays it out."""

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from run_viewer.camera import Camera
from run_viewer.run_folder import Cloud, Keyframe, Run, map_keyframes, read_cloud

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
# The camera follows the sensor from here, relative to it (m, map frame).
CAMERA_OFFSET = np.array([-6.0, -6.0, 6.0])
CAMERA_TARGET = "world/sensor/camera_target"
# The camera that took the images, if the run has its calibration: the sensor when it took the image, the camera mounted
# on it, and the image. Without one the image is outside `world`, which has no place for it.
IMAGE_SENSOR = "world/image_sensor"
IMAGE_CAMERA = f"{IMAGE_SENSOR}/camera"
IMAGE_IN_WORLD = f"{IMAGE_CAMERA}/image"
IMAGE_ALONE = "image"
IMAGE_DISTANCE = 1.0  # m, from the camera to where its image is drawn
CAMERA_PROBLEM = "camera_problem"  # why the images are not in the 3D view although there is a calibration


def intensity_colors(intensity: np.ndarray) -> np.ndarray:
    """The rainbow of the live viewer (`client/points.py`): intensity 0 to 255, from red to violet."""
    value = 1.0 - np.clip(intensity / 255.0, 0.0, 1.0)
    knots = np.linspace(0.0, 1.0, 6)
    channels = ([1, 0, 0, 0, 1, 1], [0, 0, 1, 1, 1, 0], [1, 1, 1, 0, 0, 0])
    return np.stack([np.interp(value, knots, channel) * 255.0 for channel in channels], axis=1).astype(np.uint8)


def _image_entity(camera: Camera | None) -> str:
    return IMAGE_IN_WORLD if camera else IMAGE_ALONE


def blueprint(run: Run, camera: Camera | None, camera_problem: str | None) -> rrb.Blueprint:
    side = [
        rrb.TimeSeriesView(origin="/position", name="Position (m)"),
        rrb.TextDocumentView(origin="/run", name="run.json"),
    ]
    if run.has_images():
        side.insert(0, rrb.Spatial2DView(origin=_image_entity(camera), name="Keyframe image"))
    if camera_problem:
        side.insert(1, rrb.TextDocumentView(origin=CAMERA_PROBLEM, name="Camera calibration"))
    # The growing map shows all its pieces up to the time cursor; everything else shows its latest value. It opens with
    # the whole map hidden, which would cover it.
    up_to_cursor = rrb.VisibleTimeRanges(
        [
            rrb.VisibleTimeRange(
                timeline, start=rrb.TimeRangeBoundary.infinite(), end=rrb.TimeRangeBoundary.cursor_relative()
            )
            for timeline in (RUN_TIME, STAMP, KEYFRAME)
        ]
    )
    overrides = {}
    if run.map_grows():
        overrides = {"world/map_growing": up_to_cursor, "world/map": rrb.EntityBehavior(visible=False)}
    start = run.poses[0, :3]
    follow_sensor = rrb.EyeControls3D(tracking_entity=CAMERA_TARGET, position=start + CAMERA_OFFSET, look_target=start)
    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Spatial3DView(origin="/world", name="Run", overrides=overrides, eye_controls=follow_sensor),
            rrb.Vertical(*side),
            column_shares=[3, 1],
        ),
        rrb.TimePanel(timeline=RUN_TIME),
        rrb.SelectionPanel(state="collapsed"),
    )


def log_run(run: Run, camera: Camera | None, camera_problem: str | None) -> None:
    """Sends the whole run to the current recording. With a `camera` the images are in the 3D view too."""
    rr.send_recording_name(run.folder.resolve().name)
    rr.send_blueprint(blueprint(run, camera, camera_problem))
    rr.log("run", rr.TextDocument((run.folder / "run.json").read_text()), static=True)
    if camera_problem:
        rr.log(CAMERA_PROBLEM, rr.TextDocument(f"The images are not in the 3D view: {camera_problem}"), static=True)
    rr.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    if run.map is not None:
        cloud = read_cloud(run.map)
        rr.log("world/map", _map_points(cloud.points, cloud.intensity), static=True)
        if run.map_grows():
            _log_growing_map(run, cloud)
    _log_trajectory(run)
    if run.keyframes:
        _log_graph(run)
        _log_keyframes(run, camera)


def _map_points(points: np.ndarray, intensity: np.ndarray) -> rr.Points3D:
    return rr.Points3D(points, colors=intensity_colors(intensity), radii=0.01)


def _log_growing_map(run: Run, cloud: Cloud) -> None:
    """The map once more, in one piece for each keyframe at its time. A second entity, so that the viewer can show the
    growing map or, with the eye of `world/map`, the whole one."""
    owners = map_keyframes(run, cloud.points)  # never decreasing: each keyframe's points are one slice
    bounds = np.searchsorted(owners, np.arange(len(run.keyframes) + 1))
    for keyframe, start, end in zip(run.keyframes, bounds[:-1], bounds[1:], strict=True):
        _set_keyframe_time(run, keyframe)
        rr.log("world/map_growing", _map_points(cloud.points[start:end], cloud.intensity[start:end]))
    rr.reset_time()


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
    # Two invisible points. If the run is there before the view opens (--web-viewer), Rerun ignores the camera position
    # of the layout and takes 1.5 times the size of what it follows as the distance: this size gives the same one.
    size = np.linalg.norm(CAMERA_OFFSET) / 1.5
    rr.log(CAMERA_TARGET, rr.Points3D([[0, 0, -size / 2], [0, 0, size / 2]], radii=0), static=True)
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


def _set_keyframe_time(run: Run, keyframe: Keyframe) -> None:
    _set_time(run, keyframe.stamp_ns)
    rr.set_time(KEYFRAME, sequence=keyframe.id)


def _log_keyframes(run: Run, camera: Camera | None) -> None:
    """One entity whose value changes with time, not one per keyframe: the time cursor then selects the keyframe."""
    if run.has_images() and camera:
        _log_camera(camera)
    for keyframe in run.keyframes:
        _set_keyframe_time(run, keyframe)
        rr.log("world/keyframe", rr.Transform3D(translation=keyframe.pose[:3], quaternion=keyframe.pose[3:]))
        rr.log(
            "world/keyframe/cloud",
            rr.Points3D(read_cloud(keyframe.cloud).points, colors=KEYFRAME_CLOUD_COLOR, radii=0.015),
        )
        if run.has_images():
            # At the keyframe's stamp and not the image's own, so that cloud and image change together.
            _log_image(run, keyframe, camera)
    rr.reset_time()
    for stamp_ns in run.localization_starts_ns():
        _set_time(run, stamp_ns)
        rr.log("world/keyframe/cloud", rr.Clear(recursive=False))
        if run.has_images():
            rr.log(_image_entity(camera), rr.EncodedImage.cleared())


def _log_camera(camera: Camera) -> None:
    """All of the camera that is the same for every image."""
    rr.log(
        IMAGE_CAMERA,
        rr.Transform3D(translation=camera.translation, mat3x3=camera.mounting_rotation()),
        static=True,
    )
    rr.log(
        IMAGE_IN_WORLD,
        rr.Pinhole(
            focal_length=[camera.fx, camera.fy],
            # The centre of the first pixel is 0 in the configuration, 0.5 in Rerun.
            principal_point=[camera.cx + 0.5, camera.cy + 0.5],
            width=camera.width,
            height=camera.height,
            camera_xyz=rr.ViewCoordinates.FLU,  # as Camera.mounting_rotation()
            image_plane_distance=IMAGE_DISTANCE,
        ),
        static=True,
    )


def _log_image(run: Run, keyframe: Keyframe, camera: Camera | None) -> None:
    if keyframe.image is None:
        # Without it the image before it would stay. Not a Clear, after which Rerun 0.47.0 still shows the image.
        rr.log(_image_entity(camera), rr.EncodedImage.cleared())
        return
    if camera:
        # The keyframe's own pose would be wrong: the sensor can have moved on by as much as the keyframes are apart.
        pose = run.pose_at(keyframe.image_stamp_ns + camera.time_offset_ns())
        rr.log(IMAGE_SENSOR, rr.Transform3D(translation=pose[:3], quaternion=pose[3:]))
    rr.log(_image_entity(camera), rr.EncodedImage(path=keyframe.image))
