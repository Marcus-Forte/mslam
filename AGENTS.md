# mslam

C++20 LiDAR/IMU SLAM (Eigen, jsoncpp, gRPC). Entrypoint `src/main.cc`; libs in `src/{slam,map,config}`, headers in `include/mslam/`; proto in `grpc/slam.proto`.

Layering: `Slam` (estimator, no I/O) <- `SlamPipeline` (per-scan sequence, publishes to an `ISlamOutput`) <- `SlamRunner` (live loop of one run, over `SensorInput`) <- `LiveRuns` (`slam_live`, `mslam/slam/live/`: waits for Start, makes all of these anew for each run and has it saved at Stop; the `ISlamControl`). `SlamServer` is the gRPC `ISlamOutput` and also serves the camera of `CameraRelay` (config `camera`), which is outside the SLAM layers; `src/main.cc` wires them and owns the signal handlers. `slam_run` (`mslam/slam/run/`) saves a run as one folder and reads it back; `SensorRecording` (`slam_live`) passes the raw sensor data on to msensor's `ScanRecorder`, which puts it into that folder, if asked for.

**Keep this file short.** It holds rules, commands and current references only. Dated measurements, design history and rationale go to `docs/engineering_notes.md`.

## Where to look
- `docs/engineering_notes.md`: the detail behind every rule here (files, tests, measurements, history). Search it by topic before changing that area; do not read it whole.
- `docs/arch.md`: architecture (time convention, deskew, IMU fusion modes, trust, pose graph, localization, switching modes).
- `readme.md`: user guide (config keys, tools and their options, localization, RPC streams, benchmarks).
- `backlog.md`: open issues and plans. `requirements.md`: requirements. `docs/localization_history.md`: localization design and measurements. `docs/study_manual.md`: onboarding manual, not kept in step.

## Build & test
- The toolchain exists only in the dev container (`mdnf1992/cpp-dev`: GCC 16, aarch64). Check `docker ps` for one already running; otherwise, from the repo root: `docker run -d --name mslam-claude -v "$PWD":/workspaces/mslam -v mslam-build-claude:/workspaces/mslam/build -w /workspaces/mslam mdnf1992/cpp-dev sleep infinity`. Run commands with `docker exec <container> bash -lc 'cd /workspaces/mslam && ...'`. `build/` is a docker volume, not visible on the host.
- Build: `cmake --preset gcc && cmake --build --preset build-gcc` (Ninja, output in `build/gcc/`). The default build runs `format-mslam` (`clang-format -i` on mslam's sources), so expect formatting diffs; a single-target build does not.
- Test: `ctest --preset gcc` (unit tests, about 40 s), `ctest --preset gcc-integration` (recording replays, about 90 s), `ctest --preset gcc-all`. Or one GTest binary with `--gtest_filter=...`. Integration suites skip when their recording is missing.
- clang-tidy is off in the presets by the owner's choice; enable it with `cmake --preset gcc -DMSLAM_CLANG_TIDY=ON`. Build once with it on after adding code only GCC has compiled: clang rejects some code GCC accepts.
- CPU target: `MSLAM_CPU` (default `native`; `cortex-a76` for the Pi 5, `cortex-a78ae` for the Jetson Orin). It must stay global (Eigen ABI across TUs), never per target. `deployment/Dockerfile` and the compose file build `gcc` by default; pass `PRESET=pi5` or `PRESET=jetson-orin-nano` for those machines.
- `-DMSLAM_MOPTIM_SOURCE_DIR=<dir>` builds against another moptim tree.
- Profiling (`gprof`), ASan/UBSan and out-of-tree build recipes: engineering notes, "Profiling, sanitizers and trying a change". Run `bench_slam` under ASan with `ASAN_OPTIONS=detect_container_overflow=0`. TSan does not run in this container.

## Tools (in `build/gcc/` unless noted; options in the readme)
- `test/bench_slam <config> <recording> [repeats]`: deterministic replay through `SlamPipeline`, the regression check. Prints timings and the final pose. Main options: `--threads`, `--strategy`, `--imu-fusion`, `--metric`, `--deskew-translation on|off`, `--trajectory <csv>`, `--tum <file>`, `--save-map <ply>`, `--save-run <new folder>`, `--map <ply or run folder> --initial-pose x,y,z,heading`, `--switch`.
- `test/bench_threads.py`: compares builds and thread counts; exits 1 if a pose changes.
- `test/bench_runs.py`: stress-tests saving runs with raw data (Linux, usage in its docstring); keep the recording off the disk under test.
- `register_scans`: registers whole clouds point-to-plane. It exits 0 on a wrong convergence too, so read the matched % and RMS. No deskew: `.pbscan` inputs must be static.
- `dense_cloud <run folder> [<recording>] -o <ply>`: dense cloud of a saved run (give the recording for a live run without raw data, or a replay whose recording moved). Without a folder: `-c`, `-t` and the recording, with the config and deskew mode of the trajectory's run; mixing modes is the largest error. `--color` colours it from the camera frames, with the config's `camera_calibration` (the values in the repository are a placeholder).
- `playback_publisher -f <file>.pbscan [-s speed] [-p port] [--autoplay]` (target `replay-server`) and `remote_recorder -a <host:port>` (target `remote-recorder`): msensor tools, wired in `cmake/msensor_tools.cmake`.
- `mslam -c config/mslam.jsonc`: the live program. It waits for Start (`client/`); `--save-run <new folder>` starts at once and saves at Ctrl-C. `remote_scanner` is `"local"` for the on-board Mid360 or the `host:port` of a sensor server. The owner edits `config/mslam.jsonc` for live runs; do not gate on its contents.
- `bench_align`, `bench_coverage`, `test/localization_{align,basin,truth}.py`: localization. Run `test/localization_truth.py --check` (host) after any change to localization or to the simulator's conventions.

## Rules to keep
- **Same results:** a refactor must keep `bench_slam` poses equal to the last digit, against a baseline binary of the same toolchain (compiler, flags and CPU change the last digits). After a change near `IcpWorkspace`, `VoxelHashMap`, `SlamPipeline` or the output interface, check odometry, pose graph and `register_scans`. Compare timings as minima over interleaved runs; the host is noisy.
- **Threads:** results are bit-identical at any thread count (`slam.num_threads`, `--threads` 1, 4, 0). A parallel body writes only its own index's slot; compaction, storing normals and assembly stay sequential in the original order. A pose that differs is a bug, not noise. `IMap` lookups must stay safe for concurrent readers. TBB headers only in `src/utils/Parallel.cc`.
- **Live = replay:** the live loop must equal the synchronous replay bit for bit; nothing may depend on the wall clock. Pose-graph replays use `synchronous: true`.
- **Clients never alter the algorithm:** connecting, disconnecting or a slow client may not change a result or hold up the SLAM thread; only the explicit commands Start, Stop, SetPose and SetMode act on it. The camera relay follows it: started by the config, its own thread and connection; the SLAM thread only polls a subscription of its own, and only in a run that is saved.
- **Runs:** nothing carries over from one run to the next: a run gets new objects, nothing is reset. The state is set to saved or failed last, when everything is clean again. Without a run `GetStatus.strategy` is that of the next one, because a viewer chooses its map stream once, when it connects (a localization start is `ODOMETRY`: its map goes out on `StreamMap` only).
- **Pose graph:** the front end stays in the odom frame and `T_map_odom` is applied on the output side only. `ISlamOutput` is called from the SLAM thread only. `clearMap()` re-sends the map; `reset()`, at the end of a run, clears map and keyframes and bumps the keyframe epoch. The loop policy is left as it is by the owner's choice.
- **Localization:** the frozen map is never written (`freeze()`; a registration only adds surface normals). The map frame must be z up. A map extended by a switch is fixed background (no loop closure against it). A switch does not end the run, and the next run starts in the configured mode again.
- **Surface normals** live in the map with their points (`IMap::storeNormal()`): computed once, when a scan first matches the point, and stored only if it has 5 neighbours. No statistics, caps or invalidation: updating them was measured and is slower and less accurate. A stored normal changes no search, so a frozen map takes it too. A map file's normals are used only if `mapNormalsFit()` (same settings and `NormalEstimator::kVersion`, points and normals unchanged), and must then equal the computed ones bit for bit.
- **Trust is read-only:** the trust numbers are computed after the solve, from the scan match alone, and may change nothing in it. Keep them few and plain (owner, 2026-12-23): two sigmas and one flag, no per-sensor breakdown. Adding a sensor: `docs/arch.md`, "Trust in the pose".
- **IMU extrinsic:** samples are converted where they enter (`pushImu`), and the state stays in the LiDAR frame. Without the `imu_extrinsic` key they stay untouched, bit-identical. It is not set in the `test/integration/` configs, on purpose.
- **Translation deskew** (`preprocessor.deskew_translation`) is on by default in a config file when `deskew`, `imu` and `points_per_second` are on; the struct default stays false.
- **`SlamServer`:** keep the SLAM-thread calls (`updateMapIncrement`, `reset`, ...) O(1), and never hold a stream's mutex (`MapStream`, `KeyframeStream`, `LatestValue`) while concatenating or writing. `StreamMap` offsets are absolute within an epoch.
- **Saved runs:** two replays give the same folder byte for byte, so nothing about the time, the host or the machine goes into it. `run.json` is written last, and readers refuse a folder without it (`openRun()`). A program that writes a file asks `refuseToOverwriteRunFile()` first, and one that changes a setting records it as a `ConfigOverride`. Storing the raw data (`recording.pbscan`) changes nothing in a run and never waits for the disk, and what was stored is never deleted. Another file layout needs a new `kRunFormatVersion`. Never commit a run: its images show people and rooms.
- **TUM and CSV stamps:** a TUM row is keyed by the scan end, a `--trajectory` CSV row by the header stamp. Stamps are integer ns, never through a double. Record a changed convention in the TUM header (`tumHeaderLines()`).
- Config parsing rejects removed keys (`slam.backend`, `sycl`) and unknown `pose_graph` keys.

## Estimator conventions and pitfalls
- Time: a scan is registered at its last point's time. IMU samples are paired with scans by timestamp, never by arrival.
- Never bind `.linear()`, `.translation()` or any block of a temporary Eigen transform with `auto`: it dangles. Copy into `Eigen::Matrix3d` / `Eigen::Vector3d`.
- Increments are LEFT, `T <- se3Exp(d) * T`, in `[rho, omega]` order, in the registrations and the pose graph. A right-increment Jacobian is silently wrong. An optimizer and all its costs must share the same manifold object (that assert is compiled out in Release).
- Euler angles in poses and pose files are roll, pitch, yaw with `R = Rx*Ry*Rz` (the simulator's logs use `Rz*Ry*Rx`).
- `VoxelHashMap` guarantees the true nearest neighbour only within `map.search_radius * map.resolution` (0.1 m by default), less than the 0.3 m gate of the test config.
- The first 10 scans (`SlamPipeline::kInitScans`) only seed the map: range-filtered, not downsampled, deskewed or moved.
- Preintegration covariance: `kImuWeight` is 0.003. With the corrected noise model, 0.01 breaks `living_room_garden`, because the white-noise covariance is overconfident for the real IMU.
- IMU fusion mode (`slam.imu_fusion`): `preintegration_factor` is the default. `dead_reckoning` is for illustration, not gated, and diverges on `full-house` and `full-house-fast`.
- The accelerometer reports g, hence `imu_acceleration_scale: 9.80665`.

## Recordings and correctness gates
- `test/data/*.pbscan` (Git LFS; Mid360: 9600 points per scan, a scan every 48 ms, IMU about every 5 ms). Mind the spellings `neighboorhood` and `outdside2`. `rooms` and `living-room-with-camera` were removed; their figures are history.
- Gate: `living_room_garden` returns to its start, so the final position must be within 0.1 m of the origin. `neighboorhood` tests a long loop closure; its true end pose is not settled.
- More closed loops, good test cases too, both with camera frames (the owner brought the sensor back to its start): mslam ends 3.1 mm from the origin on `living-room-camera_2026-12-31_12-35-58` (43 m) and 2.0 mm on `full-house-camera_2026-12-31_12-37-17` (90 m). The second is the harder one: it goes up a staircase and down again. 105 scans have too little structure, most of them there, and five match nothing. `full-house` should also end near the origin. None of these has a test of its final position yet.
- Judge a change by the final pose, the mean first-round correction and the final RMS against the references below, not only by the integration tests. A large first-round correction means the IMU prediction and the scan disagree in time or frame.

### Current references
2026-12-31, dev container aarch64, GCC 16, `bench_slam <config> <recording> 1`. Other recordings, timings, counters, localization and `register_scans` figures: engineering notes, "References and measurements" and the topic's section.

| Recording, config in `test/integration/` | Final pose (x y z roll pitch yaw) |
|---|---|
| `living_room_garden`, `mslam.jsonc` | `0.043911793 -0.000542393 -0.000557286 -0.003633519 0.002253967 0.487193604` |
| same, `mslam_pose_graph.jsonc`, map frame (odom = the row above) | `0.044349088 -0.000016140 0.000086828 -0.003332945 0.002803357 0.487098708` |
| `living-room-camera_2026-12-31_12-35-58`, `mslam.jsonc` | `0.001088711 0.002731423 0.001089886 0.001201472 -0.004738389 -0.025192459` |
| `full-house-camera_2026-12-31_12-37-17`, `mslam.jsonc` | `0.000002798 0.001938940 -0.000348205 -0.000345966 -0.000560444 -0.016735299` |
| `full-house`, `mslam.jsonc` | `0.009174197 0.010559847 -0.000353747 0.000532364 -0.001980584 0.043008861` |
| `neighboorhood`, `mslam_neighborhood.jsonc`, map frame | `-0.292246639 0.831975234 -0.159476000 0.063362762 0.145434278 1.264165732` |

`living_room_garden` with `mslam.jsonc`: first-round correction 4.452 mm / 1.071 mrad, final RMS 12.805 mm, 1119 IMU-path scans, 0 LiDAR-only. Loops accepted: 32 of 32 with `mslam_pose_graph.jsonc`, 24 of 35 on `neighboorhood` (rounding decides between about 24 and 33).

## Simulator (`simulator/`)
- `msim` is a MuJoCo Mid360 + IMU simulator (uv, Python 3.13) serving the msensor gRPC protocol; user docs in `simulator/readme.md`. It runs on the macOS host only: `cd simulator && uv sync && uv run pytest`.
- From the dev container mslam reaches it at `host.docker.internal:50051`. The viewer needs `uv run mjpython -m msim serve ...`.
- The default `measured` scan pattern is built from `living_room_garden.pbscan`, which must be pulled from Git LFS.
- `scenes/office.yaml` has people walking through it; `msim serve --no-people` starts with them hidden (the static scene), P in the viewer switches.
- Use the `test/integration/mslam_sim*.jsonc` configs (`min_intensity` 0) for localization runs on it, not the Mid360 ones.

## Known open issues
Details and shares of the run time: engineering notes, "Known open issues"; more in `backlog.md`.
- Tilted start (from the code, untested): seed scans enter the map in the raw sensor frame while roll and pitch come from a single accelerometer sample.
- `SlamState` stores Euler angles (singular at ±90° pitch).
- A scan is inserted into the map even when registration found no correspondences. There is no robust loss and no planarity check on the normals.
- LiDAR residuals have unit weight; `kImuWeight` is hard-coded and the IMU noise parameters are not in the config.
- The map history of `MapStream` grows without bound during a run.
- `main.cc` requests a remote scan queue of 5, but its comment says `SensorInput` keeps only the newest scan (owner to decide).
- Untuned: the pose-graph loop settings and the localization Lost / recover thresholds.
- Not verified: the `pi5` preset, the Docker image on a Pi 5, the `jetson-orin-nano` preset on a Jetson, `GetTransformedScan` and `GetMapIncrements`.

## Repo layout gotchas
- Use msensor's `msensor::` names, in C++ and for CMake targets; it has no others.
- `third_party/` are submodules and show as modified in git status. `msensor` is maintained in-house; `moptim` and `robin-map` are external.
- `slam_io` (gRPC/protobuf: `SlamServer.cc`, `src/slam/server/`, `Conversion.cc`, `PlyIO.cc`, `PbscanIO.cc`, `PointCloudIO.cc`) does not link moptim; link it where those are used.
- `client/` is the live Python viewer (uv, `uv run pytest`); from the repo root, `uv run slam_client`. After a `.proto` change regenerate only `slam_pb2*`, with the command in `client/README.md`.
- `run_viewer/` opens a saved run in the Rerun viewer (uv, `uv run pytest`), on a machine with a screen: `uv run run_viewer <run>/run.json` from the repo root. The images are in the 3D view if the run's `config.jsonc` has a `camera_calibration`. A change to the run folder's files or `format_version` needs `run_folder.py` there changed too, and one to `camera_calibration` (`src/config/CameraConfig.cc`) needs `camera.py`. The Rerun version is pinned on purpose.
- The root `pyproject.toml` only defines those two commands. After a dependency change in `client/` or `run_viewer/`, run `uv lock` there and in the root.
- `viewer/` is the TypeScript browser PLY viewer. Run `npm ci`, `npm run build` and `npm test` in the dev container: `node_modules/` is installed for Linux.
- Docker: `deployment/Dockerfile` (SLAM; its runtime stage needs `libtbb12`) and `deployment/DockerfileViewer`. `deployment/docker-compose.yml` with `deployment/config/` is the whole stack on the Pi (PTP master, msensor from the submodule, mslam, viewer).
- Root `*.ply` and `*_out.pbscan` files are generated outputs.
