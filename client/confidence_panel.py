"""The viewer's Confidence folder and the covariance ellipsoid (viser glue; the logic is `confidence_status.py`).

Everything here is hidden until the status carries a confidence, so a server from before the confidence looks as it
did. The folder shows an LED (red: the latest scan is invalid or degenerate; amber: the last window's localizability
is below the start alignment's gates; green otherwise) with the reason, the latest scan's sigmas, sigma0 and c_L, the
"pose determined by" bar, the localizability, the last window and a plot of the last two minutes.

The ellipsoid is the 3-sigma ellipsoid of the position block of the sensor covariance, a child of the pose axes node:
it follows the pose at the pose redraw rate while its shape changes once a second with the status. Its sigmas are
about a millimetre, so it is drawn exaggerated (default x100, a slider).
"""

import logging
import threading
import time
from typing import Any

import numpy as np

from confidence_status import (
    ELLIPSOID_SIGMAS,
    HISTORY_SECONDS,
    LIDAR_COLOR,
    ConfidenceHistory,
    ConfidenceView,
    bar_html,
    ellipsoid_for,
    led_html,
    localizability_html,
    numbers_html,
    window_html,
)
from led import ORANGE

logger = logging.getLogger(__name__)

DEFAULT_EXAGGERATION = 100.0
ELLIPSOID_COLOR = (255, 170, 30)
ELLIPSOID_OPACITY = 0.35


class ConfidencePanel:
    def __init__(self, viser_server: Any, pose_node: str) -> None:
        """`pose_node`: the name of the pose axes frame; the ellipsoid is created as its child."""
        from viser import uplot

        self._lock = threading.Lock()
        self._view = ConfidenceView()
        self._history = ConfidenceHistory()
        gui = viser_server.gui

        self._folder = gui.add_folder("Confidence", visible=False)
        with self._folder:
            self._led = gui.add_html("")
            self._numbers = gui.add_html("")
            self._bar = gui.add_html("")
            self._localizability = gui.add_html("")
            self._window = gui.add_html("")
            empty = np.zeros(0, dtype=np.float64)
            self._plot = gui.add_uplot(
                data=(empty, empty.copy(), empty.copy()),
                series=(
                    uplot.Series(label="s"),
                    uplot.Series(label="window max σ (mm)", stroke=ORANGE, width=2, scale="mm"),
                    uplot.Series(label="window min LiDAR pose share", stroke=LIDAR_COLOR, width=2, scale="share"),
                ),
                scales={
                    "x": uplot.Scale(time=False, auto=False, range=(-HISTORY_SECONDS, 0.0)),
                    "mm": uplot.Scale(auto=True),
                    "share": uplot.Scale(auto=False, range=(0.0, 6.0)),
                },
                axes=(
                    uplot.Axis(label="s"),
                    uplot.Axis(scale="mm", label="mm"),
                    uplot.Axis(scale="share", side=1, label="share"),
                ),
                aspect=2.0,
            )
            self._ellipsoid_checkbox = gui.add_checkbox(
                "Covariance ellipsoid",
                initial_value=True,
                hint=f"The {ELLIPSOID_SIGMAS:.0f}-sigma ellipsoid of the sensor position (scan-to-map, not "
                "calibrated), at the pose, exaggerated by the factor below.",
            )
            self._exaggeration = gui.add_slider(
                "Ellipsoid scale (x)",
                min=1.0,
                max=1000.0,
                step=1.0,
                initial_value=DEFAULT_EXAGGERATION,
                hint="The ellipsoid's radii are 3 sigma times this factor (sigma is about a millimetre).",
            )

        self._ellipsoid = viser_server.scene.add_icosphere(
            name=f"{pose_node}/confidence_ellipsoid",
            radius=1.0,
            color=ELLIPSOID_COLOR,
            subdivisions=3,
            opacity=ELLIPSOID_OPACITY,
            cast_shadow=False,
            receive_shadow=False,
            visible=False,
        )

        @self._ellipsoid_checkbox.on_update
        def _on_ellipsoid_toggled(_: Any) -> None:
            self._draw_ellipsoid()

        @self._exaggeration.on_update
        def _on_exaggeration(_: Any) -> None:
            self._draw_ellipsoid()

    def show_status(self, view: ConfidenceView) -> None:
        """Called from the status polling thread, once a second while the status changes."""
        now = time.monotonic()
        with self._lock:
            self._view = view
            if view.present:
                self._history.add(now, view)
            else:
                self._history.clear()
        self._folder.visible = view.present
        if view.present:
            self._led.content = led_html(view)
            self._numbers.content = numbers_html(view)
            self._bar.content = bar_html(view)
            self._localizability.content = localizability_html(view)
            self._window.content = window_html(view)
            with self._lock:
                seconds, sigma, share = self._history.arrays(now)
            self._plot.data = (seconds, sigma, share)
        self._draw_ellipsoid()

    def _draw_ellipsoid(self) -> None:
        with self._lock:
            view = self._view
        # Hidden for a degenerate scan: its covariance is finite but flat along the free direction.
        ellipsoid = ellipsoid_for(view, float(self._exaggeration.value))
        if ellipsoid is None or not self._ellipsoid_checkbox.value:
            self._ellipsoid.visible = False
            return
        self._ellipsoid.scale = tuple(float(r) for r in ellipsoid.radii)
        self._ellipsoid.wxyz = ellipsoid.wxyz
        self._ellipsoid.visible = True
