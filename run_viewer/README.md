# Run viewer

Opens a run saved with `--save-run` (readme, "Saving a run") in the
[Rerun](https://rerun.io) viewer: map, trajectory, keyframes with their clouds
and images, and loop closures, on one timeline. It is a Rerun importer, a small
program that Rerun calls for the files it opens; the viewer itself is Rerun's.

From the repository root, on the machine with the screen (not in the dev
container):

```bash
uv run run_viewer runs/garden/run.json
```

**Open `run.json`, not the folder.** For a folder Rerun also loads every file by
itself: all keyframe clouds at the origin, and an error for each file it does
not know. Another run can be dropped on the open window, again as its
`run.json`, if Rerun was started as above.

| On screen | What it is |
| --- | --- |
| Coloured points | `map.ply`, by intensity with the colours of the live viewer. Twice: growing with the time cursor (`world/map_growing`), and whole (`world/map`, opens hidden) |
| Orange line, axes | The trajectory, and the sensor at the time cursor |
| Light dots, grey and red lines | Keyframes, odometry edges and loop closures |
| White points, image | The cloud and the image of the keyframe that is open at the time cursor |
| Plot, text | The position over time, and `run.json` |

**The map grows with the time cursor:** play or drag it. For the whole map, click
the eye of `world/map` in the view's tree; the run opens with it hidden. The
other parts of the run are there from the start.

- It grows by one piece for each keyframe.
- Which keyframe added a point is estimated, because a run does not store it. On
  a run with 137 keyframes, 97 % of the points appear within two keyframes of
  the right one.
- The pieces appear at their final, loop-corrected place: a run has only the
  final poses.
- There is no `world/map_growing` for a run without keyframes (`odometry`), one
  that started in a loaded map, or one that went back to mapping. `world/map` is
  then shown, unless a growing run was opened in the same window afterwards: the
  runs share the layout, so click its eye.

**The camera follows the sensor** at the time cursor, from behind and above. Drag
to turn it and scroll to zoom.

**Images in the 3D view:** give the calibration of the camera in the environment
variable `MSLAM_CAMERA`:

```bash
MSLAM_CAMERA=config/camera_placeholder.jsonc uv run run_viewer runs/garden/run.json
```

The image of the open keyframe is then also drawn on the camera's frustum, 1 m in
front of it, where the camera was when it took the image; the second set of axes
is the camera's. The file is the one of
`dense_cloud --color` (readme, "Colours from the camera"); the one in the
repository is a placeholder, good enough to look at and not to measure with. The
title of the image's panel names the file.

- It counts for every run opened in that window. A run whose images have another
  size than the file says is refused, like one with a bad or missing file.
- An empty frustum: the open keyframe has no image. It stays where the last one
  was taken.
- It is a variable because `run_viewer` is Rerun's own command: that one refuses
  options it does not know.

Timelines (the menu next to the play button): `run_time` counts from the first
scan, `stamp` is the time in the run's files, and `keyframe` steps from one
keyframe to the next.

- An `odometry` run has no keyframes. A localization run has no map of its own:
  `run.json` names the one it used, which is not loaded.
- An image appears with its keyframe, at the keyframe's stamp. It was taken a
  little later: `keyframes.csv` has its own stamp. It is in the 3D view only with
  `MSLAM_CAMERA`, because a run has no camera intrinsics or mounting pose.
- During a stretch of localization no keyframe is open, so no cloud or image is
  shown.
- A run that cannot be read (an unknown `format_version`, files that do not match
  the counts of `run.json`) is refused. Rerun then says `No importer support`;
  the reason is in the terminal, after `rerun-importer-mslam:`.
- `uv run run_viewer runs/garden/run.json --save garden.rrd` makes one file that
  any Rerun of this version or later opens without this program. It holds the
  images, and the calibration if one was given.
- Rerun sends anonymous usage data unless `uv run run_viewer analytics disable`
  was called once.

`run_viewer` is Rerun's own `rerun` command under another name, defined in the
root `pyproject.toml`; it takes the same options.

For measuring, and for clouds of many million points, use `viewer/`.

## Development

```bash
cd run_viewer
uv run pytest
uv run ruff check . && uv run ruff format --check .
```

`run_folder.py` reads the folder and knows nothing of Rerun, `log_run.py` sends
it to Rerun and sets the layout, `importer.py` is the program Rerun calls. The
tests write a small run and open it through Rerun itself, without a window.

Rerun is pinned in `pyproject.toml`, because it releases every week or two and
changes its API. To update it, change the version there, run `uv lock` here and
in the root, run the tests, and look at a run.
