"""The viewer's localization controls: the mode switch, the mode and state rows, and the set-pose tool.

Everything here is hidden while the status carries no localization part: without a run, and against a server from
before localization. The requests and their outcomes are `localization_control.py`'s; the geometry of the preview is
`placement.py`'s. This module is the viser glue and has no logic of its own worth a unit test beyond those.

Set-pose tool: tick "Place", click a point in the scene (it lands on the horizontal plane at the sensor's height),
set the heading with the slider (degrees), and the latest scan is drawn moved to that pose, in orange: look for the
walls of the map. "Send" asks the server (`SetPose`, z left out so the server keeps its current height). The scan the
server publishes is drawn at the pose of the pose stream (the prior, frozen while Initializing or Waiting for pose),
so the preview undoes that pose and applies the candidate.
"""

import logging
import math
import threading
from collections.abc import Callable
from typing import Any

import numpy as np

from geometry import Transform, matrix_heading, wxyz_to_matrix
from led import outcome_html
from localization_control import (
    DEFAULT_HEADING_SIGMA_RAD,
    DEFAULT_POSITION_SIGMA_M,
    Outcome,
    PoseHint,
    Progress,
    RequestKind,
    Result,
    await_outcome,
    send_set_mode,
    send_set_pose,
)
from localization_status import LocalizationView, alignment_html, mode_html
from placement import candidate_transform, click_to_map_point, move_scan, wrap_angle

logger = logging.getLogger(__name__)

CANDIDATE_COLOR = np.array([255, 150, 0], dtype=np.uint8)
MODE_OPTIONS = ("Mapping", "Localization")
MAPPING_HINT = "Set pose needs the localization mode: switch the mode above first."
OUTCOME_TIMEOUT_SEC = 45.0


class LocalizationPanel:
    def __init__(
        self,
        viser_server: Any,
        stub: Any,
        node_prefix: str,
        get_prior: Callable[[], Transform],
        get_root: Callable[[], Transform],
        point_size: float,
    ) -> None:
        self._stub = stub
        self._get_prior = get_prior
        self._get_root = get_root
        self._lock = threading.Lock()
        self._request_token = 0
        self._view = LocalizationView()
        self._scan: np.ndarray | None = None
        self._placing = False
        gui = viser_server.gui

        self._mode_row = gui.add_html("", visible=False)
        self._alignment_row = gui.add_html("", visible=False)
        self._mode_buttons = gui.add_button_group("Mode", MODE_OPTIONS, visible=False)
        self._mode_outcome = gui.add_html("", visible=False)
        self._pose_folder = gui.add_folder("Set pose", visible=False)
        with self._pose_folder:
            self._hint_row = gui.add_html(outcome_html(MAPPING_HINT, None))
            self._place_checkbox = gui.add_checkbox(
                "Place",
                initial_value=False,
                hint="Click a point in the scene for the position, then set the heading.",
            )
            self._x = gui.add_number("x (m)", 0.0, step=0.05)
            self._y = gui.add_number("y (m)", 0.0, step=0.05)
            self._heading = gui.add_slider("Heading (deg)", min=-180.0, max=180.0, step=1.0, initial_value=0.0)
            self._position_sigma = gui.add_number(
                "Position sigma (m)", DEFAULT_POSITION_SIGMA_M, min=0.01, max=20.0, step=0.05
            )
            self._heading_sigma = gui.add_number(
                "Heading sigma (deg)", round(math.degrees(DEFAULT_HEADING_SIGMA_RAD), 1), min=0.5, max=180.0, step=1.0
            )
            self._send_button = gui.add_button("Send", hint="SetPose with this position, heading and sigmas.")
            self._pose_outcome = gui.add_html("")

        scene = viser_server.scene
        self._candidate_cloud = scene.add_point_cloud(
            name=f"{node_prefix}/candidate",
            points=np.empty((0, 3), dtype=np.float32),
            colors=np.empty((0, 3), dtype=np.uint8),
            point_size=point_size,
            point_shape="rounded",
            visible=False,
        )
        self._candidate_frame = scene.add_frame(
            name=f"{node_prefix}/candidate_pose",
            axes_length=0.4,
            axes_radius=0.02,
            origin_radius=0.04,
            visible=False,
        )

        @self._mode_buttons.on_click
        def _on_mode(_: Any) -> None:
            self._start_request(
                f"SetMode {self._mode_buttons.value.lower()}", self._run_set_mode, self._mode_buttons.value.lower()
            )

        @self._place_checkbox.on_update
        def _on_place(_: Any) -> None:
            self._set_placing(self._place_checkbox.value)

        for handle in (self._x, self._y, self._heading):

            @handle.on_update
            def _on_candidate(_: Any) -> None:
                self._redraw_candidate()

        @self._send_button.on_click
        def _on_send(_: Any) -> None:
            hint = PoseHint(
                x=float(self._x.value),
                y=float(self._y.value),
                heading_rad=math.radians(float(self._heading.value)),
                position_sigma_m=float(self._position_sigma.value),
                heading_sigma_rad=math.radians(float(self._heading_sigma.value)),
            )
            self._start_request("SetPose", self._run_set_pose, hint)

        @scene.on_click()
        def _on_scene_click(event: Any) -> None:
            self._on_scene_click(event)

    # --- status ---------------------------------------------------------------------------------------------------

    def show_status(self, view: LocalizationView) -> None:
        """Called from the status polling thread when the localization part of the status changes."""
        with self._lock:
            self._view = view
        present = view.present
        self._mode_row.content = mode_html(view)
        self._alignment_row.content = alignment_html(view)
        for handle in (self._mode_row, self._alignment_row, self._mode_buttons, self._pose_folder):
            handle.visible = present
        self._mode_outcome.visible = present
        if not present:
            # Request ids start again with the next run: an older request still being followed must stay silent.
            with self._lock:
                self._request_token += 1
                self._mode_outcome.content = ""
                self._pose_outcome.content = ""
        enabled = present and view.localization
        for handle in (
            self._place_checkbox,
            self._x,
            self._y,
            self._heading,
            self._position_sigma,
            self._heading_sigma,
            self._send_button,
        ):
            handle.disabled = not enabled
        self._hint_row.visible = present and not view.localization
        if not enabled and self._place_checkbox.value:
            self._place_checkbox.value = False

    # --- requests -------------------------------------------------------------------------------------------------

    def _start_request(self, label: str, target: Callable[..., None], arg: Any) -> None:
        with self._lock:
            self._request_token += 1
            token = self._request_token
        threading.Thread(target=target, args=(token, label, arg), daemon=True).start()

    def _is_current(self, token: int) -> bool:
        with self._lock:
            return token == self._request_token

    def _show_outcome(self, row: Any, token: int, text: str, ok: bool | None) -> None:
        # A newer request owns the rows, and the end of a run empties them: an older request finishing late must not
        # write. Under the lock, so that it cannot slip in between.
        with self._lock:
            if token == self._request_token:
                row.content = outcome_html(text, ok)

    def _run_set_mode(self, token: int, label: str, mode: str) -> None:
        self._follow_request(
            token, label, self._mode_outcome, RequestKind.SET_MODE, lambda: send_set_mode(self._stub, mode)
        )

    def _run_set_pose(self, token: int, label: str, hint: PoseHint) -> None:
        outcome = self._follow_request(
            token,
            label,
            self._pose_outcome,
            RequestKind.SET_POSE,
            lambda: send_set_pose(self._stub, hint),
            show_progress=True,
        )
        if outcome is not None and outcome.result is Result.ACCEPTED and self._is_current(token):
            self._place_checkbox.value = False

    def _follow_request(
        self,
        token: int,
        label: str,
        row: Any,
        kind: RequestKind,
        send: Callable[[], int | Outcome],
        show_progress: bool = False,
    ) -> Outcome | None:
        """Send a request and show in `row` how it goes; its outcome, or None when it could not be sent."""
        self._show_outcome(row, token, f"{label}: sending", None)
        sent = send()
        if isinstance(sent, Outcome):
            self._show_outcome(row, token, sent.reason, False)
            return None
        self._show_outcome(row, token, f"{label}: request {sent} pending", None)

        def progress(p: Progress) -> None:
            self._show_outcome(row, token, f"{label}: request {sent} pending, {p.text()}", None)

        outcome = await_outcome(
            self._stub, kind, sent, timeout=OUTCOME_TIMEOUT_SEC, on_progress=progress if show_progress else None
        )
        self._show_outcome(row, token, f"{label}: {outcome.text()}", outcome.result.success)
        return outcome

    # --- the placement preview ------------------------------------------------------------------------------------

    def on_scan(self, points: np.ndarray) -> None:
        """The latest transformed scan (map frame, N x 3), from the scan stream thread."""
        with self._lock:
            self._scan = points
            placing = self._placing
        if placing:
            self._redraw_candidate()

    def _set_placing(self, placing: bool) -> None:
        with self._lock:
            self._placing = placing
        if placing:
            # Start from the pose being shown, so the preview first coincides with the scan on screen.
            wxyz, position = self._get_prior()
            heading = matrix_heading(wxyz_to_matrix(wxyz))
            self._x.value = round(float(position[0]), 3)
            self._y.value = round(float(position[1]), 3)
            self._heading.value = round(math.degrees(heading if heading is not None else 0.0), 1)
            self._redraw_candidate()
        else:
            self._candidate_cloud.visible = False
            self._candidate_frame.visible = False

    def _on_scene_click(self, event: Any) -> None:
        with self._lock:
            placing = self._placing
        if not placing:
            return
        prior = self._get_prior()
        hit = click_to_map_point(
            np.asarray(event.ray_origin), np.asarray(event.ray_direction), self._get_root(), float(prior[1][2])
        )
        if hit is None:
            return
        self._x.value = round(float(hit[0]), 3)
        self._y.value = round(float(hit[1]), 3)
        self._redraw_candidate()

    def _redraw_candidate(self) -> None:
        with self._lock:
            placing, scan = self._placing, self._scan
        if not placing:
            return
        try:
            prior = self._get_prior()
            candidate = candidate_transform(
                prior,
                float(self._x.value),
                float(self._y.value),
                wrap_angle(math.radians(float(self._heading.value))),
            )
            self._candidate_frame.wxyz = candidate[0]
            self._candidate_frame.position = candidate[1]
            self._candidate_frame.visible = True
            if scan is not None and len(scan):
                moved = move_scan(scan, prior, candidate).astype(np.float32)
                self._candidate_cloud.points = moved
                self._candidate_cloud.colors = np.tile(CANDIDATE_COLOR, (len(moved), 1))
                self._candidate_cloud.visible = True
        except Exception:
            logger.exception("Drawing the candidate pose failed")
