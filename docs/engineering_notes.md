# mslam engineering notes

Detailed notes, design history and dated measurements behind the short rules in
`AGENTS.md`. Moved here from that file, word for word, on 2026-12-22; only the
`###` headings were added. So "this file", "above" and "below" in the text mean
the old `AGENTS.md`, whose order is kept, and an older entry can be superseded by
a later one: check the date. Two statements were already stale when moved: the
recordings in `test/data/` are tracked with Git LFS, not untracked, and
`improvement_tbb.md` was removed in 9c6fffa (read it with
`git show 9c6fffa^:improvement_tbb.md`). Search this file by topic; do not read it whole.
Add new measurements and design notes here, under the matching heading, and only
the resulting rule or current reference to `AGENTS.md`.

## Cleanup of 2026-12-23

A repository-wide cleanup: dead code and documentation out, long functions and
classes split, and the confidence subsystem replaced by three trust numbers. Every
pose, map and trajectory of the reference runs is the same to the last digit; of
the printed figures only the confidence ones changed. Older entries of this file
and `docs/localization_history.md` keep the names of their time; this section
says where things are now.

**Removed**

| What | Instead |
|---|---|
| `register_scans2d`, `PointToPointRegistration`, `Point2Distance`, `Point3Distance`, `Pose2D`, the `Affine2d` helpers | `register_scans` (point-to-plane) |
| RPC `GetCorrespondences` and the viewer's lines for it | nothing: no code had filled the stream |
| Interfaces `ISlam`, `IConfig`, `IRegistration`, `NullSlamOutput` | the one class that implemented each |
| `IMap::getClosestNNeighbors()` | `IMap::findClosestNeighbors()` |
| `deskew()` (twist-based, and the overload returning a scan) | `deskewInto()`, `deskewSelected()` |
| `downsample()`, `filterByIntensity()` | `VoxelFilter` (the sequence it fuses is in `test_preprocessor.cc`) |
| `toGravityCompensatedWorldAcceleration()` | `gravityCompensatedWorldAcceleration()` |
| `test/draft.cc`, `cmake/generate_proto.cmake`, the unused branches of `cmake/findGRPC.cmake` | |
| `studies/preint.md` | `docs/study_manual.md`, section 7 |

**Moved or renamed**

| Was | Is |
|---|---|
| `RegistrationConfidence`, `ConfidenceMonitor`, `ConfidenceStatus`, `SlamStatus.confidence` and `confidence_window` | `ScanTrust`, `TrustMonitor`, `PoseTrust`, `SlamStatus.trust` ("Confidence" below) |
| `config/IConfig.hh` | `config/Options.hh` (enums and their spellings), `config/Configuration.hh` (parameter structs), `src/config/Configuration.cc` (`operator<<`) |
| `PreProcessor` | `PreprocessorParameters` |
| `imu_detail::expSO3()` and the other SO(3) maps, `skew()`, `skewSymmetric()` | `slam/SO3.hh`: `expSO3()`, ..., `hat()` |
| `ImuScanSynchronizer::scanEndTimestamp()`, `pointOffsetNs()` (`Deskew.hh`), `registrationTimeNs()` | `slam/ScanTiming.hh` |
| `SearchRadius`, `searchRadiusForGate()` (`InitialAligner.hh`) | `map/VoxelHashMap.hh` |
| the deskew mode as text | `enum class DeskewMode` (`slam/Deskew.hh`) |
| `OptimizerObserver.hh` | `slam/registration/OptimizerObserver.hh` |
| `SlamRunner::kMaxImuWait` | `mslam::kMaxImuWait` |
| in `SlamServer`: `map_history_`, `map_epoch_`, `map_increment_mutex_`; `keyframe_epoch_`; the message conversions | in `slam/server/`: `MapStream`, `KeyframeStream`, `StreamCursor`, `LatestValue`; `StatusConversion` |
| option parsing and printing in `bench_slam.cc`, `bench_align.cc` | `test/bench_slam_options.hh`, `bench_slam_report.hh`, `bench_align_options.hh`, `bench_align_report.hh`; shared: `utils/CommandLine.hh` |
| the synchronous replay loop, once per suite and bench | `test/PipelineReplay.hh` (`mslam::replay`) |
| `JsonConfig(path)`, `load()`, `getConfig()` | `loadConfig(path)`; one parser per section over `config/JsonSection.hh` (`register_scans`' config shares it) |
| `validateLocalization()`, `validateDeskewTranslation()`, `applyLocalizationOverrides()`, `parseInitialPose()` | `config/ConfigChecks.hh` (`JsonConfig.hh` includes it) |
| enum `MapType`, field `map_type` | gone; the key `map_type` is still required and checked |
| `PointCloudIO.hh`, all of it | `slam/PlyIO.hh`, `slam/PbscanIO.hh`; `PointCloudIO.hh` keeps `readPointCloud()` and includes both |
| `Trajectory`, its CSV and TUM parsing, `trajectoryModeWarning()` (`DenseCloud.hh`) | `slam/Trajectory.hh` |
| in `SlamPipeline`: `backend_`, `T_map_odom_`, `corrected_`, `applyBackendResult()`'s work, `resendMap()`, what was sent, the background keyframes | `slam/posegraph/PoseGraphPublisher.hh` |
| in `SlamPipeline.cc`: the mode switch, set-pose, the request history and the status | `src/slam/SlamPipelineModes.cc` (still `SlamPipeline`), `slam/StatusReport.hh` |
| `SlamPipeline::consolidate()` | `map/ConsolidateClouds.hh` |
| `since(start)` around each stage | `slam/StageTimer.hh` |
| the two queues inside `SensorInput` | `slam/SensorQueue.hh` |
| in `PoseGraphBackend`: `logKeyframe()`, `logOptimization()` | `slam/posegraph/PoseGraphLog.hh` |
| the verdict at the end of `InitialAligner::align()` | `slam/localization/AlignmentDecision.hh` |
| the round loop, once in each registration; `isNegligibleRoundStep()` | `runIcpRounds()` in `slam/registration/IcpRounds.hh` |
| three separate members for what an `Align()` reported | `RegistrationReport`, `lastReport()` |
| `pointToPlaneInformation()` of the aligner | `IcpWorkspace::informationAfter()`; the figures per constraint: `informationPerConstraint()` (`ScanTrust.hh`) |
| `SE3PointState` | `Point3PlaneDistance`, its only user |
| `normalFromPoints()` (`NormalMath.hh`) | `NormalEstimator::fromNeighbors()` |
| the three branches of `Slam::Update()` | `updateWithPreintegration()`, `updateWithDeadReckoning()`, `updateWithLidarOnly()` |
| `add_executable` + `gtest_discover_tests` per test | `mslam_add_test()` in `test/CMakeLists.txt` |

## Registration metric

### Point-to-point as an option (2026-12-23)

`slam.registration_metric` (`point_to_plane`, default, or `point_to_point`).
`|t - q|^2 = sum_a (e_a . (t - q))^2`, so a point correspondence is three
point-to-plane constraints with the coordinate axes as normals
(`IcpWorkspace::findPlaneConstraints()`): no new cost model, and no normal
estimation. `RegistrationFit` counts points (rows / 3) and their 3D RMS;
`PlaneInformation::count` counts rows. A consequence for trust: the translation
block of H is N I over 3 N rows, so the translation structure is always 1/3 and
its gate never fires.

Measured with a prototype (dev container aarch64, GCC 16, 1 thread,
`preintegration_factor`, 3 rounds). Distance of the final position from the
origin, then the mean / max distance between the two trajectories:

| Recording | plane | point | between the paths |
|---|---|---|---|
| `living_room_garden` | 0.045 m | 0.039 m | 0.02 / 0.06 m |
| `living-room-v2` | 0.018 m | 0.014 m | 0.01 / 0.06 m |
| `full-house` | 0.013 m | 0.363 m | 0.19 / 0.84 m |
| `full-house-fast` | 0.042 m | 0.277 m | 0.23 / 0.67 m |
| `neighboorhood` (its own config, odometry only; true end pose not settled) | 1.354 m | 1.471 m | 0.21 / 0.37 m |

- `full-house`, point, by registration rounds: 3 -> 0.363 m, 10 -> 0.014 m (but
  up to 0.46 m off the plane path midway), 30 -> 1.109 m. The paths separate at
  about scan 1048, on the stairs, in a poorly constrained stretch.
- `full-house`, point, `kImuWeight` 0.004 / 0.006: 0.018 / 0.019 m, still
  0.33 / 0.24 m off midway.
- Time, `living_room_garden`, best of 3: total 1980 -> 1391 ms (normals 768 ->
  0 ms, solve 164 -> 368 ms).

## Build & test

### Build, parallelism and the compute path

- Build and parallelism: plain C++ built by GCC (`gcc` preset, GCC 16 in the repo's image, and `pi5`). oneTBB is the parallel path (details below, "Threads"; CMake option `MSLAM_WITH_TBB`, default ON, `find_package(TBB QUIET)` before moptim's subdirectory, which also gets `MOPTIM_WITH_TBB` from it). The compute path is the CPU code: `VoxelHashMap` with the `CorrespondenceFinder` search and `NormalEstimator::fillMissing` (parallel on a `ParallelExecutor` when `num_threads` != 1, otherwise the original loops), `Preprocessor` with `deskewInto()` and `VoxelFilter`, and `moptim::LevenbergMarquardt` on the fused costs. `Slam` and `ScanSequenceRegistration` create one `moptim::ExecutionContext` for their costs (`setThreads(num_threads)`, so one knob per program; moptim goes wide only for large costs, from 6 partitions per linear system or 12 per cost-only evaluation, so mainly the big `register_scans` clouds, while the per-scan SLAM costs are one partition and run inline; results stay bit-identical at any thread count) next to the executor and hand both to the registrations (`IcpWorkspace`). `-DMSLAM_MOPTIM_SOURCE_DIR=<dir>` builds against another moptim tree than the submodule (e.g. the devcontainer's `/moptim` bind mount, or `/workspaces/moptim`). Compare builds and thread counts with `test/bench_threads.py` (readme, "Comparing thread counts and builds"): interleaved runs, minima, pose distances, and exit status 1 if a pose changes between rounds or thread counts. The registrations keep their moptim costs and optimizer from one round and scan to the next (`Solver` in `ImuRegistration.cc` / `PointToPlaneRegistration.cc`: `setData()`/`setModel()` each round), the IMU registration fuses the point-to-plane cost and the IMU factor into one `moptim::FusedCost`, and speculative linear systems are on (`MOPTIM_SPECULATIVE=0` turns them off for a comparison; `IcpWorkspace.cc`); all three are bitwise neutral. `ImuPreintegrationFactor` holds a `PreintegratedImu` copy and calls the inline `preintegrationResidual()` (`ImuPreintegration.hh`), and has an analytical jacobian (`jacobian()`, the derivation in its comment; `AnalyticalJacobianMatchesCentralDifferences` checks it against central differences to 1e-6) used through `moptim::AnalyticalCost`: one residual and jacobian per linear system instead of 49 residuals. `rotationIncrement`/`RotationIncrementMemo` (`DeskewMath.hh`) are the shared inline math of the deskew. `se3Plus()` (`SE3Manifold.hh`) is the manifold's step. `SlamServer.cc`, `src/slam/server/`, `Conversion.cc` and `PointCloudIO.cc` form `slam_io` (gRPC/protobuf), which does not link moptim: link `slam_io` where they are used.

### References and measurements

  - References (2026-11-24, rotation-only deskew, before the 2026-12-08 default flip; `bench_slam`, integration config, dev container x86-64 GCC 14 `-march=native`, identical at `--threads` 1, 4 and 0 and equal to the pre-removal host path to the last digit): `living_room_garden` `0.043457833 -0.000875784 0.001151580 -0.003644898 0.002009334 0.487220719`, `rooms` `-0.013691910 -0.114092207 -0.000975852 0.002277880 -0.001382640 -0.031582374`; with `mslam_pose_graph.jsonc` the odom poses are the same and the map poses `0.043896231 -0.000961076 0.000993221 -0.003777745 0.002079945 0.487258450` and `-0.013626901 -0.116623840 0.000022887 0.002590809 -0.001979296 -0.032793532` (32 of 32 and 19 of 38 loops accepted). `register_scans` on `test/data/registration` (with `config/registration.jsonc`, at `num_threads` 1 and 0): b `0.099918781 -0.060205183 0.040661824 0.009873454 -0.014944194 0.029961491`, c `1.499890522 -0.800187543 0.200344269 -0.000075495 0.000017205 0.499978114`. The last digits depend on the compiler, flags and CPU (GCC 16 aarch64 gave `living_room_garden` `0.043684327 -0.000851051 0.001199693 -0.003658588 0.002039034 0.487323628` and `rooms` `-0.013751344 -0.114037880 -0.000841872 0.002364010 -0.001376313 -0.031595173` on 2026-11-22); compare a build against a binary of the same toolchain, to the last digit. Pose-graph loop verification runs single-threaded by design (`verificationParameters().num_threads = 1`).
  - Current references (2026-12-28, surface normals kept in the map; the rest as for the 2026-12-08 ones below: dev container aarch64, GCC 16, `bench_slam test/integration/mslam.jsonc test/data/<recording>.pbscan 1`; first round = mean correction in mm / mrad, then the final mean RMS in mm):
    - `living_room_garden` `0.043911793 -0.000542393 -0.000557286 -0.003633519 0.002253967 0.487193604` (4.452 / 1.071, 12.805); `living-room-v2` `0.016070421 0.008126480 0.003236911 0.001156522 0.001745506 -0.070136697` (5.345 / 1.643, 9.820); `full-house` `0.009174197 0.010559847 -0.000353747 0.000532364 -0.001980584 0.043008861` (5.481 / 1.496, 9.901); `full-house-fast` `0.037455899 0.018390498 0.000959293 -0.001328792 0.003737217 -0.096208706` (9.436 / 2.732, 11.924); `outside` `-1.154932131 -0.086023786 0.087490617 -0.493562060 -0.332761670 2.246872692` (4.641 / 0.983, 16.308); `outdside2` `-0.028049633 -0.055892128 -0.002867034 0.105715450 0.013929729 -0.049873963` (4.546 / 0.977, 11.552); `neighboorhood` `-3.734209620 0.147282732 -0.381039022 0.037725265 0.125062559 1.210424147` (3.376 / 0.790, 19.544). All seven: 0 LiDAR-only scans, 0 velocity clamps, 1 rotation-only scan. The first six moved by 0.3 to 3.1 mm against 2026-12-08, `neighboorhood` (metres of drift without loop closing) by 0.20 m.
    - `mslam_pose_graph.jsonc` on `living_room_garden`: map pose `0.044349088 -0.000016140 0.000086828 -0.003332945 0.002803357 0.487098708`, 75 keyframes, 32 of 32 loops accepted, gaps 18 / 48 / 73, RMS 9.3 / 12.6 / 35.6 mm, matched 71.1 / 92.2 / 100.0 %, odom-to-map 0.9 mm, 0.0443 m from the origin (odom 0.0439 m), published 90108 points in 37290 voxels of 0.1 m (2.122 per voxel, keyframe overlap 1.139, views 289985 points), seams (74) 0.239 / 1.270 / 20.777 mm and 0.103 / 0.611 / 10.895 mrad.
    - `neighboorhood` with `mslam_neighborhood.jsonc`: the `NeighborhoodLoopClosure` bullet below. Localization: "Localization" below.
    - `mslam_rotation_only_deskew.jsonc` on `living_room_garden`: `0.043635006 -0.000614737 0.001149646 -0.003769194 0.002025238 0.487240033` (9.200 / 1.213, 13.221).
    - `register_scans` on `test/data/registration`: b as before, c `1.499873608 -0.800198044 0.200376217 -0.000066118 0.000021448 0.499974426` (RMS 4.221 mm), 0.04 mm from the earlier one.
    - Threads: trajectory files byte-identical at `--threads` 1, 4 and 0 for the odometry, `config/mslam.jsonc`, the self-localization and the switch run.
    - Times, old and new, on the Pi 5, the Jetson and the Mac: "Surface normals kept in the map".
    - Tests: `ctest --preset gcc` 960 tests, 45 s; `ctest --preset gcc-integration` 7 suites, 76 s.
  - References (2026-12-08, translation deskew on by default; dev container aarch64, GCC 16, `bench_slam test/integration/mslam.jsonc test/data/<recording>.pbscan 1` with no flag; every pose equals the earlier explicit `--deskew-translation on` result to the last digit; first round = mean correction in mm / mrad, then the final mean RMS in mm; every other figure in this file dated before 2026-12-08 was measured with the rotation-only deskew unless it says otherwise):
    - `living_room_garden` `0.044527819 -0.000733203 0.001518596 -0.003633488 0.002219126 0.487132320` (4.466 / 1.047, 13.183; 1118 scans translated, 1 rotation-only, no clamps); `living-room-v2` `0.015533286 0.008274945 0.003267083 0.001244582 0.001702024 -0.070181225` (5.374 / 1.610, 10.155); `full-house` `0.008291452 0.010357633 0.000080501 0.000338002 -0.002058389 0.042986231` (5.482 / 1.472, 10.238); `full-house-fast` `0.037611926 0.018431959 0.000655232 -0.001320263 0.003795177 -0.096173262` (9.354 / 2.663, 12.354); `outside` `-1.156981426 -0.088116405 0.086572307 -0.494658753 -0.332116773 2.246304895` (4.674 / 0.981, 16.859); `outdside2` `-0.028118629 -0.055542767 -0.003349869 0.106127631 0.014356251 -0.050230002` (4.538 / 0.967, 11.921); `neighboorhood` `-3.878783331 0.014116712 -0.351010490 0.044485771 0.124900953 1.204029599` (3.315 / 0.759, 19.997). All seven: 0 LiDAR-only scans, 0 velocity clamps, 1 rotation-only scan (the first after the seeds). `--deskew-translation off` gives the old `living_room_garden` pose `0.043684327 -0.000851051 0.001199693 -0.003658588 0.002039034 0.487323628` again.
    - `living_room_garden` timings, minima of 3 runs (1 thread): translation 1759 ms total (preprocess 315 with deskew 218 and filter 96.5, register 1342 with search 466, normals 688, assembly 9.5, solve 155, other 20.8; map insert 13.8, predict 12.7); `--deskew-translation off` 1788 ms (preprocess 260 with deskew 156 and filter 104, register 1441 with search 489, normals 778, assembly 9.7, solve 143, other 21.7). The translation runs were one 3-repeat invocation and the `off` runs were interleaved with the pose-graph runs, so the 1.6 % difference in the total is within the noise of this host.
    - `mslam_pose_graph.jsonc` on `living_room_garden` (`--tum`): odom pose = the odometry pose above, map pose `0.044370475 -0.000735907 0.002387255 -0.003666853 0.003040790 0.486976127`, 75 keyframes, 74 odometry edges, 31 of 31 loops accepted (31 optimizations and map re-sends), gaps 19 / 47 / 73, RMS 9.2 / 12.5 / 35.5 mm, matched 71.2 / 92.5 / 100.0 %, odom-to-map 0.9 mm, 0.0444 m from the origin (odom 0.0446 m), published 90311 points in 38234 voxels of 0.1 m (2.145 per voxel, keyframe overlap 1.101, largest keyframe cloud 31323 points, views 287868 points), seams (74) 0.327 / 1.123 / 9.918 mm and 0.097 / 0.662 / 10.993 mrad, 1129 TUM rows whose last row is the map pose; total 2403 ms (minimum of 5 runs, back end 645 ms, optimizer 72 ms).
    - `neighboorhood` with `mslam_neighborhood.jsonc` (default 0.05 gate): see the `NeighborhoodLoopClosure` bullet; `bench_slam` total 31.8 s here (35.1 s in an earlier run: the host is noisy), 5954 TUM rows, last row = the printed map pose (translation to 9 digits; its quaternion converted to `Rx*Ry*Rz` angles gives the printed rotation to about 1e-9), seams (410) 0.092 / 0.097 / 29.494 mm and 0.046 / 0.077 / 10.393 mrad.
    - Threads: `python3 test/bench_threads.py --run new=build/gcc/test/bench_slam --threads 1 4 0 --rounds 3 test/data/living_room_garden.pbscan` exits 0, the pose identical across rounds and at 1, 4 and 0 threads (totals 1755 / 970 / 1144 ms).
    - `dense_cloud` with the default config (translation on): `living_room_garden` with the `--trajectory` CSV and `mslam.jsonc`, 1119 of 1129 scans used (no seed rows), 1118 translated, 1 rotation-only, 0 clamps, 10742400 read, 3623947 kept, 58.0 MB, 0.3 s; with the pose-graph TUM file and `mslam_pose_graph.jsonc`, 1129 of 1129 exact, 1128 translated, 1 rotation-only, 10838400 read, 3674892 kept, 58.8 MB, 0.3 s (the counts equal the rotation-only ones: the minimum distance is tested on the raw points in both).
    - Tests (2026-12-14, with the localization mode): `ctest --preset gcc` 762 tests, 34.1 s; `ctest --preset gcc-integration` 6 suites, 73.3 s: `SlamIntegration` 6.8 s, `SlamIntegrationNeighborhood` 32.4 s, `SlamIntegrationRotationOnlyDeskew` 6.6 s, `SlamLocalization` 7.6 s, `SlamLocalizationSwitch` 12.7 s, `SlamLocalizationCrossSession` 7.2 s (the 2026-12-08 figures were 452 tests, 24.5 s and the first three suites at 7.2 / 32.4 / 6.6 s).
    - `register_scans` does not deskew (a `.pbscan` argument is concatenated raw), so its references above are unaffected.

### Presets, format target and clang-tidy

- Configure/build via presets: `cmake --preset gcc && cmake --build --preset build-gcc` (Ninja, toolchain `/opt/toolchain/gcc.cmake`, output `build/gcc/`). The readme's `build/default/` paths are stale; use `build/gcc/`.
- The default build runs a `format-mslam` target (`clang-format -i` on all non-third_party `.cc/.hh`), so builds rewrite source files. Expect formatting diffs.
- clang-tidy while compiling (2026-12-15; readme "Static analysis (clang-tidy)"): CMake option `MSLAM_CLANG_TIDY` (`cmake/clang_tidy.cmake`), default OFF, and the owner keeps it OFF in the `gcc` preset (decided 2026-12-15; `pi5`, the Docker image and the hand-configured profiling / sanitizer builds leave it at the default). Enable it with `cmake --preset gcc -DMSLAM_CLANG_TIDY=ON`, repeated at every preset configure since the preset passes OFF again (`cmake --build` alone keeps the cached value). ON, it sets `CMAKE_CXX_CLANG_TIDY` after `third_party/` and `grpc/`, so only mslam's own 84 sources are checked, never the submodules or the generated protobuf code. Findings are warnings, never errors, and Ninja shows a file's warnings only when it recompiles it (`run-clang-tidy -p build/gcc -quiet '^/workspaces/mslam/(src|test)/'` lists them all). Config: `.clang-tidy` (bug and performance checks only; the style families gave about 7300 findings; `clang-analyzer-*` left out: no findings and 128 s against g++'s 12.7 s on `test_slam_pipeline.cc`) and `test/.clang-tidy` (no `bugprone-unchecked-optional-access`: it does not see gtest's `ASSERT_TRUE(x.has_value())`, about 230 false positives). A clean `cmake --build --preset build-gcc` took 362 s with it ON against 172 s OFF (dev container aarch64, 11 threads); at introduction it reported 100 distinct warnings (19 narrowing conversions, 14 by-value parameters, 11 missing `reserve`, 10 uninitialised members, 4 public non-virtual destructors, ...), none fixed. A clang error does fail the compile step: clang rejects some code GCC 16 accepts (`EXPECT_THROW(T(std::numeric_limits<float>::infinity()), ...)` is a declaration to clang, hence braces in `test_dense_cloud.cc`), so build once with it ON after adding code that only GCC has compiled. Checked ON on 2026-12-15 after the confidence groups (401c920): the build passes with no clang error and `ctest --preset gcc` passes 786 tests.

### Unit and integration tests

- Tests are GTest in `test/` (`test_slam`, `test_preprocessor`, `test/map`): run `ctest --preset gcc` (all but the integration tests), or a single binary with `--gtest_filter=...`.
- Integration tests replay recordings through the full pipeline from `test/integration/` (skipped if the untracked recording is absent). The test replays `living_room_garden` in-process: synchronously through `SlamPipeline` (as `bench_slam` does), synchronously again with `slam.num_threads` 4 (its pose must equal the first bit for bit, `FourThreadsMatchTheSynchronousReplay`; skipped in a build without oneTBB), and through the live loop, with a `msensor::RecordingSensorDriver` handed to `SlamRunner::run` (no gRPC replay server or remote client). The live run is deterministic: `SlamRunnerOptions` selects `SensorOverflow::Block` (the sensor input holds the playback thread back instead of dropping) and a 30 s IMU wait, the playback is unpaced, and the run starts when the loop has registered its callbacks and stops when every emitted scan was processed, so nothing depends on the wall clock. It asserts no dropped scan, no IMU-wait timeout, and a final pose equal to the synchronous replay bit for bit (so also equal to `bench_slam`'s), besides the 0.1 m gate. If the live pose ever differs from the synchronous one, the live loop paired or ordered the data differently: that is a bug, not noise. Each suite is one CTest entry, because its tests share the replays (`--gtest_filter` per entry): `SlamIntegration` (the `living_room_garden` tests with `mslam.jsonc` and `mslam_pose_graph.jsonc`, 7.2 s on 2026-12-08 with the 4-thread replay; neither config has a `deskew_translation` key, so they run the translation deskew, the default of a config file, and `TheDefaultConfigTranslatesEveryScanWithAnEstimate` asserts it: no LiDAR-only scan, no deskew without IMU, no clamp, 1 rotation-only scan, `registered - 1` translated, `points_deskewed == points_selected`), `SlamIntegrationNeighborhood` (below, 32.4 s) and `SlamIntegrationRotationOnlyDeskew` (6.6 s; `test/integration/mslam_rotation_only_deskew.jsonc` is `mslam.jsonc` plus `"deskew_translation": false`, so the old rotation-only path stays covered: the 0.1 m gate, the live loop and the 4-thread replay equal to the synchronous replay bit for bit, nothing lost, no scan translated, and a comparison with the default config's replay: the translation deskew's mean first-round translation below 0.8 times the rotation-only one and its final RMS not higher). It is not a benchmark.
  - `NeighborhoodLoopClosure` (added 2026-11-26) replays `test/data/neighboorhood.pbscan` (spelled so; 5954 scans, 286 s, a 214 m outdoor walk that passes the start at about 183 s and then stands still about 1 m from it for 90 s) synchronously with `test/integration/mslam_neighborhood.jsonc`: a pinned copy of the owner's `config/mslam.jsonc` of that day (0.05 m preprocessing voxel, `search_radius` 2, 5 x 5 iterations, 0.2 m gate, 4 threads, `pose_graph`) plus `synchronous: true`; since 2026-12-28 with `keyframe_distance` 1.5 and `loop_max_rms` 0.06 ("Loops on `neighboorhood`" has its current figures; those below are for 0.5 and 0.05); from 2026-12-08 it ran the default `loop_max_rms` 0.05 (spelled out in the file's pose-graph block) and the translation deskew (no `deskew_translation` key). With the rotation-only deskew every verification of the return to the start failed at 0.05 (54 to 74 mm RMS outdoors) and nothing was corrected, so the file carried `loop_max_rms` 0.08 (0.065 and 0.08 gave the same map pose to 1e-9); with the translation deskew 45 of 48 verifications are accepted at 0.05 (RMS 21.9 / 29.9 / 49.4 mm, matched 63.0 / 88.5 / 97.4 %). The integration config (`mslam_pose_graph.jsonc`) did not close it at any gate tried with the rotation-only deskew (2026-11-26; its verifications matched only 5 to 38 %); not re-tried with the translation deskew. It asserts at least one loop edge spanning 100 or more keyframes, the first one after 80 % of the keyframes, a map-odom correction above 0.5 m, and the map pose within 0.1 m / 0.02 rad of the reference. Reference (dev container, aarch64, GCC 16, 2026-12-28, surface normals kept in the map; `bench_slam` gives the same): odom `-0.723755012 0.691775331 -0.934219403 0.070991031 0.144041223 1.290823955`, map `-0.278249207 0.836006420 -0.156348351 0.066274980 0.144619213 1.257174988` (correction 0.908 m), 407 keyframes, 21 of 46 loops accepted (25 rejected), gaps 383 / 395 / 406, RMS 22.3 / 28.7 / 46.3 mm, first revisit at keyframe 386; which loops close depends on rounding ("Surface normals kept in the map"). Reference before (2026-12-08): odom `-0.737045071 0.696935434 -0.896609998 0.074298688 0.138573725 1.289207348`, map `-0.280246542 0.839715010 -0.148251595 0.073334800 0.140536577 1.265739075` (correction 0.888 m, so the 0.5 m threshold keeps its margin), 411 keyframes, 45 of 48 loops accepted (3 rejected), gaps 344 / 385 / 410 (min / median / max), first revisit at keyframe 366 (the test needs a gap of 100 or more keyframes and a first revisit after 80 % of the keyframes, i.e. after 328). Old reference (rotation-only deskew, `loop_max_rms` 0.08, 2026-11-26), 7.9 mm and 0.009 rad from the new one: odom `-0.753209113 0.705919493 -0.909361517 0.073733852 0.141882456 1.288137914`, map `-0.285243254 0.836434214 -0.153361548 0.064470101 0.144025910 1.268837232` (correction 0.90 m), 410 keyframes, 48 of 48 loops accepted, gaps 341 / 382 / 409, first revisit at keyframe 362. There is no ground truth: the owner's live run through `playback_publisher` (real time, which can drop scans, so not reproducible) ended near `-0.835 0.679 -0.656 0.071 0.148 1.259`, the same rotation within 0.01 rad but 0.5 m from the reference in x and z; which one is nearer the truth is not settled. The `gcc` configure preset builds and registers them (`MSLAM_INTEGRATION_TESTS` ON; the option itself defaults to OFF), labelled `integration`, and the test presets choose what runs: `ctest --preset gcc` runs everything except them (762 tests, 34.1 s in the aarch64 container on 2026-12-14, mostly the pose-graph `SlamPipeline` cases at about 1 s each and the initial-aligner tests; 452 tests and 24.5 s on 2026-12-08, 357 tests and 18 s on 2026-12-05), `ctest --preset gcc-integration` only them (six suites in two executables, `test_slam_integration` and `test_slam_localization`, about 73 s), `ctest --preset gcc-all` both. A plain `ctest --test-dir build/gcc` runs all of them, since CTest cannot exclude a label by default (`-LE integration` / `-L integration` do the same as the presets by hand). Without CTest: `cmake --build --preset build-gcc --target integration-test` (all suites), or `build/gcc/test/integration/test_slam_integration --gtest_filter=SlamIntegration.*` (or `NeighborhoodLoopClosure.*`, `SlamIntegrationRotationOnlyDeskew.*`) for one suite; the localization suites are in `build/gcc/test/integration/test_slam_localization` (`SlamLocalization.*`, `SlamLocalizationSwitch.*`, `SlamLocalizationCrossSession.*`), and `--target integration-test` runs both executables.

### Localization

- Localization (mode beside the strategy, built 2026-12-13 to 2026-12-14; user guide in the readme "Localization", design in `docs/arch.md` "Localization" / "Switching modes", history and every measurement in `docs/localization_history.md`). Files: `include/mslam/slam/localization/{InitialAligner,Localizer}.hh` with `src/slam/localization/` (`InitialAligner` pure, `Localizer` the state machine, both in `slam`), `include/mslam/map/LocalizationMap.hh` (in `maps`: the frozen fine and coarse `VoxelHashMap`, `forStartup` / `forSwitch` / `releaseForMapping`), `LocalizationStatus.hh`, `MapProvenance.hh`, `LocalizationMapLoader.hh/.cc` (library `slam_loader`, linked by `mslam`, `bench_slam` and the loader test: PLY load, provenance and floor-normal warnings, FNV-1a 64 hash; `slam` itself does no I/O), `SlamPipeline::setMode()` / `setPose()` with the early dispatch in `processSyncedScan`, `Slam::resetTo()` / `changeFrame()` / `setMap()`, `VoxelHashMap::freeze()`, the `SetPose` / `SetMode` RPCs and `SlamRunner::requestSetPose` / `requestSetMode`, and `client/tools/{set_pose,set_mode}.py`.
  - Tests (2026-12-14, dev container aarch64, GCC 16): `ctest --preset gcc` 762 tests, 34.1 s; `ctest --preset gcc-integration` 6 suites, 73.3 s in all. Localization unit binaries: `test_localizer` (86 tests), `test_initial_aligner`, `test_localization_map` and `test_voxel_hash` (`test/map/`), `test_localization_map_loader`, `test_map_provenance`, `test_normal_estimator`, and cases in `test_slam` / `test_imu_math` (`resetTo`, `changeFrame`), `test_slam_pipeline` (`SlamPipelineLocalization`, `SlamPipelineSwitch`, `SlamPipelineSetPose`, `SlamPipelineStatus`, `SlamRunnerRequests`), `test_slam_server` (`SlamServerControl`, status), `test_json_config`. Integration (`test/integration/test_slam_localization.cc`, own executable, helpers in `ReplayHarness.hh`; each suite skips when a recording is missing): `SlamLocalization` 7.6 s (`living_room_garden` in its own pose-graph map, perturbed hints, the live loop, a `SetPose` recovering a run), `SlamLocalizationSwitch` 12.7 s (`800=localization,1000=mapping`, odometry and pose graph, 1 and 4 threads, the live loop equal to the replay), `SlamLocalizationCrossSession` 7.2 s (`living-room-v2` and `full-house-fast` in the `full-house` map).
  - Tools: `bench_align` (the initial alignment offline, `--grid` for hint-error grids; driven by `test/localization_align.py`), `bench_coverage` (fraction of each scan on a map), `test/localization_basin.py` (Step 0a basin probe over `register_scans`), `test/localization_truth.py` (host, drives the container; run `--check` after any change to localization or the simulator's conventions).
  - Rules to keep: the frozen map is never written (`freeze()` makes the four writers throw; a registration still stores surface normals in it, which changes no search); odometry, pose-graph and `register_scans` outputs stay bit-identical (check `bench_slam` poses and `register_scans` against a baseline binary of the same toolchain after any change near `IcpWorkspace`, `VoxelHashMap`, `SlamPipeline` or the output interface); results are bit-identical at any thread count (`--threads` 1, 4, 0); the live loop equals the synchronous replay (`SlamRunnerOptions::before_scan` is the seam for requests); MSLAM-REQ-005 is read for Tracking only (Initializing, WaitingForPose, the Lost timeout and the synchronous frozen-map build at a switch are exempt, MSLAM-REQ-010 in `requirements.md` is the requirement itself, worded by the owner on 2026-12-14); `slam.strategy` is ignored while localizing and used again after a switch to mapping; a loaded map extended by a switch is a fixed background (no loop closure against it); the map frame must be z up. The Lost and recover defaults are untuned.
  - References, re-measured 2026-12-28 (surface normals in the map and in its file; the same commands as on 2026-12-14 below): `map.ply` 90108 points, 2523994 bytes, hash `407edc301e28cddd`; self-localization pose `0.043353108 -0.000556181 0.000379295 -0.003671588 0.002387064 0.487264010`, accepted at scan 10, confirmed at 11, 1119 tracked, 0 Lost, 89080 points in 37290 voxels, alignment matched 100.0 %, RMS 6.17 mm, 21 ms at 1 thread (coarse 11.4, fine 9.3). Total 1092 ms (`mslam.jsonc`, minimum of 5 interleaved runs), odometry 1161 ms, pose graph 1765 ms. In the same file the build before gives the same pose to 1e-7. Its rows deviate from the mapping run's by a median of 4.4 mm / 1.1 mrad, p99 35.5 mm / 11.5 mrad, max 49.9 mm / 13.3 mrad; over 16 runs that differ only by rounding the p99 is 30 to 41 mm and 7.7 to 13.7 mrad, the max 42 to 71 mm and 10 to 18 mrad (21 to 37 and 32 to 68 mm before; "A misleading measure" in "Surface normals kept in the map" says why this is not a loss of accuracy). Switch run `--switch 800=localization,1000=mapping` with `mslam_pose_graph.jsonc`: frozen map 87556 points in 37160 voxels, pose step 3.808 mm / 2.886 mrad at the first switch and 0.000 at the second, final pose `0.043654266 -0.000765215 0.001966700 -0.003628015 0.002198097 0.487147311`. `test/localization_truth.py --check` passes; its localization rows equal the ones of the build before in every printed digit (run (a): mean 0.47 mm, max 7.90 mm, 0 Lost).
  - References, re-measured 2026-12-14 (dev container aarch64, GCC 16, `--threads 1`; map = `bench_slam test/integration/mslam_pose_graph.jsonc test/data/living_room_garden.pbscan 1 --save-map map.ply`, 90311 points, hash `4eedc0823b282f61`, mapping pose equal to the pose-graph reference above): self-localization `bench_slam test/integration/mslam_pose_graph.jsonc test/data/living_room_garden.pbscan 1 --threads 1 --map map.ply --initial-pose 0,0,0,0` gives pose `0.043895746 -0.000513901 0.001767714 -0.003593814 0.002298165 0.487170227`; `localization: state=tracking | windows=1 restarts=0 accepted=1 discarded=0 gave_up=0 | accepted_at_scan=10 confirmed_at_scan=11 | tracked=1119 lost=0 lost_runs=0 longest_lost_run=0 | map points=89492 voxels=38234`; `localization alignment: reason=accepted matched=100.0 % rms=6.21 mm uniqueness=inf information translation=0.2242 rotation=1.1704 m^2`, alignment 32 ms (coarse 10.5, fine 20.9); `normal cache: begins=1119 kept=1118 reset=1 over_cap=0 | entries=84633 bytes=9.44 MB`; 1119 tracked rows plus 10 window rows in the TUM file; total 1129.4 ms (minimum of 3 interleaved runs, in the same rounds as the odometry run `mslam.jsonc` 1683.8 ms and the pose-graph run 2310.6 ms). Switch run `--switch 800=localization,1000=mapping` with `mslam_pose_graph.jsonc`: frozen map 87772 points in 37185 voxels built in 3.3 ms, pose step 2.697 mm / 3.068 mrad at the first switch (the back end's final optimization) and 0.000 at the second, `normal cache: begins=1119 kept=200 reset=919`, final pose `0.043819816 -0.001097408 0.000904783 -0.003715304 0.002098472 0.487303094` (map = odom pose, 10 keyframes after the switch back, no loops), TUM header `# modes =` with three segments; the TUM files are byte-identical at `--threads` 1 and 4 (switch run) and at 1, 4 and 0 (self-localization). Live (`mslam -c config/mslam.jsonc`, `playback_publisher` at speed 1, replay started after `mslam`): mapping with `--save-map` wrote 143749 points and 1087 rows; localizing in that map accepted its first window (matched 100.0 %, RMS 10.4 mm) and tracked with no Lost scan; `client/tools/set_pose.py` after a far hint (6 4 0 2.6, rejected `low_matched_fraction`) was accepted (matched 100.0 %, RMS 10.4 mm), `set_mode.py mapping` / `localization` applied, a `set_pose` during motion timed out (exit 2) as designed.

#### Whole-map start from points alone (2026-12-23)

`InitialAligner` can find the start without a usable hint on these maps, with
settings only: the hint at the middle of the map, a window over most of it, every
heading, and a higher `init_max_candidates` (the code has no upper limit). The
middle 98 % of the points span 12.6 x 11.4 m in the `full-house` map and
19.1 x 14.9 m in the `living_room_garden` one.

Binary of `95d1a42`, dev container aarch64 on the M3 host. Maps from `bench_slam
test/integration/mslam_pose_graph.jsonc <recording> 1 --save-map`. Windows of 10
scans, preprocessed as the pipeline does. Each row is 14 hints around the middle
(0, 0.35 and 0.7 m, in 3 directions, at 0 and 15 deg), which shift the candidate
grid. "3 / 6" and "10 / 20" are `init_refine_candidates` /
`init_max_refinements`; the first is the default. Times are the median and the
maximum at 2 threads, with four processes at once.

| Window, map, position sigma | Candidates | Accepted at 3 / 6 | Time | Accepted at 10 / 20 | Time |
| --- | --- | --- | --- | --- | --- |
| `living_room_garden` in its own map, 10 m | 3516 | 11 of 14 | 0.42, 0.54 s | 14 of 14 | 1.19, 1.31 s |
| `full-house` in its own map, 8 m | 2124 | 12 of 14 | 0.42, 0.61 s | 13 of 14 | 1.54, 1.75 s |
| `full-house-fast` in `full-house`, 8 m | 2124 | 12 of 14 | 0.41, 0.62 s | 14 of 14 | 1.57, 1.75 s |
| `living-room-v2` in `full-house`, 8 m | 2124 | 10 of 14 | 0.38, 0.51 s | 14 of 14 | 1.32, 1.60 s |
| `living_room_garden` in `full-house` (no overlap), 8 m | 2124 | not run | | 0 of 14 | 0.78, 1.18 s |
| `full-house` in `living_room_garden` (no overlap), 10 m | 3516 | not run | | 0 of 14 | 0.95, 1.56 s |

- No accepted pose was wrong (over 0.1 m or 2 deg). The worst was 2.3 mm from
  the reference: the identity for a recording in its own map, the poses of Step
  0a (`docs/localization_history.md`) for the other two.
- The misses come from the score order, not from the gates: the true place is
  often not among the first starts refined. The candidate nearest to the true
  pose ranked 11th, 123rd, 113th and 63rd in one run of each pair. A better score
  would save ICPs, which are most of the time.
- Scoring is cheap: 50 ms for 2124 candidates and 90 ms for 3516 at 2 threads,
  about 25 us each. A hectare on the default grid (1 m, 30 deg) is 120,000
  candidates, about 3 s [computed].
- The pipeline does the same (`bench_slam --mode localization`, 4 threads,
  `initial_pose` [-4.5, 1.5, 0, 0.26], sigmas 8 m and 3.1416,
  `init_max_candidates` 5000, 10 / 20): `full-house-fast` and `living-room-v2`
  were accepted in the `full-house` map at scan 10 and confirmed at 11, after
  1.13 and 1.05 s of alignment. From there they ran as with a near hint:
  `living-room-v2` tracked all 1465 scans, `full-house-fast` tracked 1200 and was
  Lost where it leaves the map.
- **Not covered:** every window is at the origin of its map, where all recordings
  start, so this is one true place per map. Two of the pairs are a recording in
  its own map, a perfect overlap. No look-alike place, no large map, no Pi 5.

```bash
build/gcc/test/bench_align -c test/integration/mslam_pose_graph.jsonc \
  --map full-house.ply --preprocess --threads 2 \
  --position-sigma 8 --heading-sigma 3.1416 --set init_max_candidates=20000 \
  --set init_refine_candidates=10 --set init_max_refinements=20 \
  --grid --label whole --center -4.5,1.5,0,0 \
  --reference 0.011,0.013,0.003,0,-0.002,0.046 --grid-positions 0,0.35,0.7 \
  --grid-directions 0,45,90 --grid-headings 0,15 test/data/full-house-fast.pbscan
```

### `bench_slam`

- `bench_slam` (`test/bench_slam.cc`) is the deterministic replay benchmark (built by default): `cmake --build --preset build-gcc --target bench_slam`, then `build/gcc/test/bench_slam test/integration/mslam.jsonc test/data/<recording>.pbscan [repeats]`. It reads the recording synchronously through `SlamPipeline` (the same code the live loop runs), prints the scan count, total and per-stage times and the final pose (9 digits), then the register stage split (`register split: search= normals= assembly= solve= other=` ms, summed over both registrations; benchmark-only env knob: `MOPTIM_SPECULATIVE=0` turns speculative linear systems off), then the registration statistics (IMU-path vs LiDAR-only scans, mean first-round correction) and the IMU/scan synchronisation counters, and is not registered with CTest. `--threads <n>` overrides `slam.num_threads` (see "Threads" below); the pose must not change with it. `--imu-fusion <preintegration_factor|dead_reckoning>` overrides `slam.imu_fusion` of the config (the `registration:` line then shows `dead_reckoning=<n>` instead of `imu_path`). `--trajectory <out.csv>` writes one row per registered scan (timestamp, pose, velocity, biases, first-round correction in mm and mrad; last run only; the first `SlamPipeline::kInitScans` seed scans have no row, since the pipeline puts them in the map at the identity pose, tested with `SlamPipeline::seeding()`). `uv run test/plot_imu_fusion.py A.csv B.csv out.png` plots a mode A and a mode B trajectory file against each other. `--save-map <file.ply>` (anywhere on the command line) also writes the final accumulated map, i.e. all published map increments concatenated as `SlamServer::GetMap` serves them (not the bounded `VoxelHashMap`), as a binary PLY (`writePlyPointCloud`, readable by `viewer/`); with `repeats` > 1 it is the last run's map, and an unwritable path fails before the run. It pairs IMU samples with scans by timestamp (`SlamPipeline::pushImu` / `processSyncedScan`), like the live loop; see "Time convention" in `docs/arch.md`. For a refactor that must not change results the pose must match to the last digit; compare timings as minima over interleaved runs (the host is noisy).

### Dev container

- The toolchain only exists in the dev container (`mdnf1992/cpp-dev`: GCC 16, aarch64; it has `gdb`, `gprof` and clang 21 with `clang-tidy`, `run-clang-tidy` and `clangd`, but no `perf` or `valgrind`; the build itself uses GCC). When it is not open in an editor, check `docker ps` for one already running, otherwise start one from the repo root: `docker run -d --name mslam-claude -v "$PWD":/workspaces/mslam -v mslam-build-claude:/workspaces/mslam/build -w /workspaces/mslam mdnf1992/cpp-dev sleep infinity`, then run commands as `docker exec mslam-claude bash -lc 'cd /workspaces/mslam && ...'`. `build/` is a docker volume, so build outputs are not visible on the host.

### Confidence

- **Removed on 2026-12-23**, at the owner's request (too convoluted), and replaced by three trust numbers (`docs/arch.md` and readme, "Trust in the pose"). The code, its tests and its docs are at commit `0a8a681`; what is left to do with them is in backlog.md, "Sensor weights and a calibrated covariance". The rest of this section describes that code.
- Confidence (2026-12-14): `RegistrationConfidence` (`include/mslam/slam/registration/RegistrationConfidence.hh`, math `src/slam/registration/RegistrationConfidence.cc`: `lidarConfidence`, `imuConfidence`, `linearizeImuFactor`), `IcpWorkspace::informationAfter(delta, centre)` next to `fitAfter()`, `lastConfidence()` on both registrations and `Slam` (all three paths), `ConfidenceMonitor` (`include/mslam/slam/ConfidenceMonitor.hh`, owned by `SlamPipeline`, `confidenceMonitor()`: the log lines and the run summary `mslam` logs at exit, medians at histogram resolution; memory independent of the run length: a ring of 20 samples and fixed statistics; the warning fires when 3 of the last 5 scans are below the localizability gates of the config's `localization.init_min_*_information`, the LiDAR share is information only; `bench_slam` collects every status through its output and prints the exact `confidence:` line with `summarize()`), 8 `--trajectory` columns at the end, `RegistrationTimings::confidence`; tests `test_registration_confidence` and `SlamIntegration.EveryRegisteredScanHasAFiniteConfidence`. Generalised on 2026-12-15 to a list of named residual groups (`GroupInformation`, `confidence(groups, pose)`, `fromResiduals`; groups `lidar`, `imu`, `imu_prior`, each with share, pose share and its own information; `RegistrationConfidence::groups` with `lidar()` / `group(name)`; proto `GroupConfidence` and per-group `ConfidenceWindow.groups`; a new sensor supplies its group, and everything but the LiDAR-specific localizability, warning and LED picks it up by name: `docs/arch.md` "Confidence", "Adding a sensor"; the equivalence with the fixed-group math of 4cd226f is frozen as golden values, `ConfidenceGolden.*`), so the `confidence:` line ends with `| pose share median: lidar 5.532 imu 0.468 imu_prior 0.000`. Review fixes of PR #5 (2026-12-16): `GroupFrame::CentredAtPose` (map axes), one IMU factor object for solver and confidence, no confidence with a robust loss, the server keeps an immutable `shared_ptr` snapshot. Exposed (2026-12-14) as `SlamStatus.confidence` / `confidence_window` in `GetStatus` (`ISlamOutput::updateConfidence`, `ConfidenceStatus.hh`; pose covariance in the published pose's frame via `transformPoseCovariance`, sensor covariance frame-free; cleared by a reset; tests in `test_slam_server`, `test_slam_pipeline`) and in the viewer (`client/confidence_status.py`, `confidence_panel.py`: a Confidence folder hidden against an older server, and a 3-sigma ellipsoid under the pose axes). **Read-only rule:** it is computed after the solve from the last round's constraints and a fresh copy of the IMU factor; nothing in the solve may change (checked 2026-12-14: `bench_slam` poses at `--threads` 1 and 4, odometry and pose graph, the self-localization pose and TUM file, the `--save-map` PLY and `register_scans` equal a baseline binary to the last bit). Reported figures are sensor-centred and in the sensor frame (`pose_covariance` stays in the left-increment `[rho, omega]`), uncalibrated and optimistic (scan-to-map, map taken as exact). Reference (dev container aarch64, GCC 16, `living_room_garden`, `mslam.jsonc`): `confidence: n=1119 valid=1119 degenerate=0 | sigma_t median/p90/max 1.129/2.215/6.116 mm | sigma_r median/p90/max 0.415/0.911/1.720 mrad | lidar share median/min 5.532/3.398 | c_L median 1.002 | sigma0 median 11.17 mm | loc_t min 0.0165 (scan 307) | loc_r min 0.1852 m^2 (scan 804) | weak localizability (loc_t < 0.03 or loc_r < 0.1): 11 | pose share median: lidar 5.532 imu 0.468 imu_prior 0.000` (2026-12-16; until then the field was `lidar share < 5: 89`), about 20 us per scan (the other recordings are in "Confidence on the recordings" below).

#### Trust numbers in a corridor (2026-12-23)

Simulator, `long_corridor.yaml` with `long_corridor_loop.yaml` (room, 58 m down a
bare corridor and back), `--range-noise 0.01`, recorded with `--record`, then
`bench_slam test/integration/mslam_sim.jsonc` (2901 registered scans). By the
ground-truth x of the scan:

| Where | Scans | Position sigma, median / p90 | `poorly_constrained` |
|---|---|---|---|
| room (x < -0.5 m) | 421 | 0.36 / 0.52 mm | 0 % |
| corridor, 1 to 8 m | 291 | 0.46 / 0.72 mm | 13 % |
| corridor, 12 to 45 m | 1375 | 0.72 / 0.95 mm | 100 % |
| corridor, beyond 52 m | 292 | 0.55 / 0.93 mm | 9 % |

The flag shows the corridor, the sigma hardly does. Probable reason (not checked):
noisy map normals on the walls have small components along the axis, which count as
information about it. The run ends 1.5 mm from its start.

#### Confidence on the recordings (2026-12-14)

Moved from `backlog.md` on 2026-12-23.

Dev container, aarch64, GCC 16, `bench_slam ... 1`, integration configs
unless noted; `confidence:` figures: σ_t / σ_r median / p90 / max (mm / mrad),
LiDAR share median / min, ĉ_L median, σ̂₀ median (mm), scans with a LiDAR share
below 5.

| recording (config) | σ_t mm | σ_r mrad | LiDAR share | ĉ_L | σ̂₀ mm | < 5 |
|---|---|---|---|---|---|---|
| `living_room_garden` (`mslam.jsonc`, also `mslam_pose_graph.jsonc`) | 1.129 / 2.215 / 6.116 | 0.415 / 0.911 / 1.720 | 5.532 / 3.398 | 1.002 | 11.17 | 89 of 1119 |
| `full-house-fast` | 1.254 / 2.630 / 15.927 | 0.565 / 0.922 / 1.888 | 5.217 / 0.592 | 0.991 | 12.08 | 735 of 1871 |
| `outside` | 1.818 / 3.419 / 7.826 | 0.601 / 1.058 / 2.006 | 5.394 / 2.967 | 1.005 | 17.94 | 447 of 2394 |
| `neighboorhood` (`mslam_neighborhood.jsonc`) | 0.733 / 1.087 / 5.403 | 0.256 / 0.396 / 0.905 | 5.938 / 5.295 | 1.001 | 19.23 | 0 of 5944 |
| `living_room_garden` self-localization (`--map`, Tracking scans) | 1.265 / 2.387 / 6.284 | 0.461 / 0.936 / 1.783 | 5.527 / 3.336 | 1.002 | 11.90 | 86 of 1119 |
| `living_room_garden` (`config/mslam.jsonc` of the day, 0.05 m voxel) | 0.412 / 0.613 / 1.448 | 0.161 / 0.250 / 0.734 | 5.935 / 5.661 | 1.000 | 11.35 | 0 of 1119 |

- Smallest localizability: `living_room_garden` translation 0.0165 (scan 307),
  rotation 0.1852 m² (scan 804); `full-house-fast` both 0 at scan 1653, where
  every point matched but the LiDAR determines only 0.59 of the 24 dimensions
  (its constraints leave a translation and a rotation direction free; what
  the sensor saw there was not looked at), and 1 scan with no constraints
  (invalid).
- Cost: 18 to 23 µs per scan with the integration config, 46 µs on
  `neighboorhood` (0.05 m voxel), 76 µs with the owner's config (a fixed-size
  outer product per constraint; a `rankUpdate` of the lower triangle took
  110 µs, 3 interleaved runs each); `Update` there takes about 4 ms per scan.
- **The LiDAR-share threshold of 5 sits inside the normal distribution** with
  the integration config (10th percentile 5.09 on `living_room_garden`, 3.96
  on `full-house-fast`, 4.81 on `outside`). Warning episodes it gives (edge
  with the 5.25 recovery, counted offline from the `--trajectory` columns):
  71 / 48 / 126 on those three, most one scan long; at 4 (recovery 4.5):
  10 / 32 / 26; at 3: 0 / 16 / 1; 5 held for 10 scans: 0 / 8 / 2. With the
  owner's denser config the share never went below 5.66. Left at 5 as
  planned; superseded on 2026-12-16, when the owner moved the warning to the
  LiDAR localizability (3 of the last 5 scans below the gates; 11 weak scans on
  `living_room_garden` against 89 below a share of 5).
- Live run (`mslam -c` a copy of `config/mslam.jsonc`, `playback_publisher`
  at speed 1, `mslam` first, SIGINT after the replay): the startup line, a
  window line every 20 scans, no warning, and at exit `Confidence, whole run:
  n=1097 valid=1097 degenerate=0 | sigma_t median/p90/max 0.414/0.621/1.399
  mm | sigma_r median/p90/max 0.162/0.250/0.714 mrad | lidar share median/min
  5.935/5.661 | c_L median 1.000 | sigma0 median 11.40 mm | ...` (1097 of the
  1119 scans: the real-time replay is not lossless).
- `GetStatus` and the viewer, live (2026-12-14, a second container with the
  SLAM port published on the host as 50062, `mslam` with the owner's config,
  the replay at speed 1): polled every 8 s, `SlamStatus.confidence` followed
  the scans (e.g. scan 175: σ position 0.372 mm, σ rotation 0.138 mrad, LiDAR
  share 5.942, c_L 1.001, σ̂₀ 10.28 mm, 36 + 36 covariance values) and
  `confidence_window` the last window (e.g. scans 651-670: max σ 1.167 mm, min
  share 5.738, 0 below 5); the viewer on the host (`slam_client.py
  --server-addr 127.0.0.1:50062`) filled the Confidence folder within a second
  (green LED, LiDAR 96 to 99 % of the pose, the ellipsoid at 3σ x100, a plot
  point per poll). The browser rendering was left to the owner.

### Covered LiDAR, an experiment (2026-12-28)

For backlog.md, "Blocked sensors and a map that grows only when trusted". Nothing
of it is in the repository.

- **Method.** A scratch program replayed a recording through `SlamPipeline`
  (`replayThroughPipeline()`, the `test/integration/` configs) with the points of N
  scans in a row set to zero, as the Mid360 reports a miss, and compared it with
  the untouched replay. No recording of a really covered sensor exists. Built
  outside the dev container (x86_64, GCC 14.2): the untouched replays ended within
  0.25 mm of the references.
- **Runs.** 10 start scans in `living_room_garden` (20, then 100 to 900) and 8 in
  `full-house` (100 to 2000). Recovered: the final position is within 2 cm of the
  untouched replay.
- **Prototype.** The velocity the IMU predicted is kept when nothing matched
  (today it goes back to that of the last good scan), and no scan enters the map or
  the back end from the first one that matched nothing until 5 in a row fit (0.7
  matched, 0.05 m RMS, the `Localizer`'s values).

Recovered runs, today / prototype:

| Covered for | `living_room_garden`, `mslam.jsonc` | same, `mslam_pose_graph.jsonc` | `full-house`, `mslam.jsonc` | same, `mslam_pose_graph.jsonc` |
|---|---|---|---|---|
| 21 scans (1 s) | 8 / 10 of 10 | 10 / 10 of 10 | 8 / 8 of 8 | 8 / 8 of 8 |
| 42 scans (2 s) | 4 / 9 | 9 / 9 | 0 / 7 | 7 / 8 |
| 63 scans (3 s) | 2 / 8 | 9 / 8 | 0 / 2 | 3 / 2 |
| 104 scans (5 s) | 1 / 3 | 4 / 4 | 0 / 0 | 1 / 0 |

Covered for 5 or 10 scans, `living_room_garden` with `mslam.jsonc` recovered in 20 of
20 runs today.

- **Drift at the end of the cover**, median, today / prototype, after 1, 2, 3 and
  5 s: 0.16 / 0.08, 0.31 / 0.25, 0.68 / 0.52, 1.67 / 1.41 m in `living_room_garden`;
  0.36 / 0.11, 1.19 / 0.36, 2.16 / 0.72, 3.58 / 1.69 m in `full-house`. With the
  sensor nearly still (scan 20, one start) the prototype is better up to 2 s and
  worse after: 1.38 against 0.32 m at 5 s.
- **The flag** (`poorly_constrained`) was set at the third covered scan in every run,
  and cleared 5 to 21 scans after the cover, also in the 49 odometry runs that ended
  0.09 to 5.2 m off and the 21 pose-graph runs that ended 0.45 to 5.2 m off.
- **The pose graph** repaired 28 of the 33 runs that odometry left less than 2 m
  off and none of the 16 it left further off (`loop_search_radius` is 2 m).
- **Lost for good:** 22 of the prototype's 25 failed odometry runs ended 20 m to
  4.1 km away. Nothing near the pose is left to match, so the IMU alone moves it.
- **Partly covered** (`living_room_garden`, `mslam.jsonc`, 5 s, 4 starts): with 5, 10,
  25 and 50 % of the azimuth left open, 1, 1, 3 and 4 of 4 runs recovered, with the
  prototype 2, 1, 3 and 4. The scans still match something, so its trigger
  comes too late.
- **Untouched replays with the prototype:** `living_room_garden` ended at the same
  digits. `full-house` moved by 0.03 mm, because scans 1935, 1937 and 1939 have no
  point left after the filters (`min_distance_to_center` 1 m, `min_intensity` 50).
  The 30 scans around them (1921 to 1950) keep 0 to 236 points, and whatever is
  left matches at 100 %: the matched fraction does not show the weakness, the trust
  flag does.

### Finding a keyframe again from its points, an experiment (2026-12-28)

For backlog.md, "Place recognition from the points". A scratch script (numpy, not in
the repository) on the keyframes of the two pose-graph replays above.

- **Descriptor.** As in Scan Context: a polar grid of 20 rings and 60 sectors, here
  up to 10 m, on the keyframe's `view`, levelled with its pose and with its own
  heading as zero; the distance is the mean cosine distance of the columns, the best
  over all turns of the grid. Compared: what a bin holds.
- **Queries.** Each keyframe from the 11th on, against all that are at least 10
  older. It is a revisit when one of those is within 1 m (loop-corrected poses): 93
  of the 229 keyframes of `full-house`, 30 of the 75 of `living_room_garden`.

Revisits whose best match, or one of the best three, is within 1 m:

| A bin holds | `full-house`, one keyframe | five merged | `living_room_garden`, one keyframe | five merged |
|---|---|---|---|---|
| the highest point (Scan Context) | 30 / 54 % | 53 / 68 % | 63 / 77 % | 73 / 83 % |
| the number of occupied 0.2 m height slices | 47 / 68 % | 74 / 84 % | 87 / 97 % | 83 / 93 % |
| the logarithm of the point count | 47 / 67 % | 71 / 84 % | 90 / 97 % | 83 / 90 % |

- "Five merged" is the keyframe with the four before it.
- The ceiling explains the first row [judgment]: in `full-house` half of the points
  are 0.9 m or more above the sensor. Leaving out what is more than 0.7 m above it
  helped in `living_room_garden` (93 % first) and not in `full-house` (23 %).
- The heading of the right matches is off by 2 to 3 deg (median; a sector is 6 deg).
- **No threshold on the distance replaces a check.** With one that lets no wrong
  place through, 24 % of the revisits in `full-house` are left with the height
  slices of five merged keyframes, 3 % with the highest point.
- Not tried: a second walk, outdoors, similar rooms, SOLiD, MapClosures.

### Camera (simulator, recordings, viewer, relay)

Done 2026-12-22 / 2026-12-23 (PRs #8, #11 and #12, msensor PR #1), moved from
`backlog.md` on 2026-12-23. User docs: `simulator/readme.md` "Camera",
`client/README.md` "Camera", readme "Sensor link status". No image reaches the
estimator, and the poses of every recording stay equal to the last digit.

- Wire format: `CameraStreamReply camera = 3;` in msensor's `RecordingEntry`, so
  mslam needs msensor `bfba2a3` or later. Older readers skip the unknown kind.
  Recording a real camera is opt-in (`recording.camera`, `remote_recorder
  --camera`), because the files grow.
- msim (Mac, `fab_loop`): 701 frames at 10.00 Hz without gaps; scans, IMU and
  ground truth byte-identical with the camera off and on; box edges within
  0.15 px of the documented intrinsics.
- Recordings: `bench_slam` built before and after the change gives the same pose
  on `fab_loop` with and without frames; `living_room_garden` equals its
  reference. Playback to `remote_recorder --camera`: every received entry
  byte-identical, 0 lost.
- Viewer against msim and a live `mslam` (`mslam_sim.jsonc`, `fab_loop`): camera
  10.0 Hz, age at most 0.1 s, all 1459 scans registered, position error mean
  5.5 mm, max 28.3 mm, final 11.5 mm. The viewer uses about 7 % of a core with
  the camera, 1 % without (M3 Pro, no SLAM server).
- Relay (`CameraRelay`; `fab_loop` with frames, playback at 2x into a live
  `mslam`): the TUM trajectory is bit-identical to the synchronous replay with
  the camera off, on, on with one viewer, and on with clients that connect and
  disconnect 2599 times plus two that never read; 701 of 701 frames relayed,
  byte-identical.
- A real camera (2026-12-30, `living-room-with-camera`, Pi camera, 1536x864): 629
  frames 100 ms apart, no gap in the sequence numbers. The stamps are on the clock
  of the scans, about 7 ms early against the gyro. A run of it (`--save-run`) has an
  image for each of its 137 keyframes. 451 of the frames were taken while turning
  faster than 0.3 rad/s, and many are blurred. In the two
  recordings of 2026-12-31 the stamps are about 14 ms early, by a simpler estimate (the
  shift between images against the gyro), which gives 3 ms here.
- msim's camera renders on Linux without a screen with `MUJOCO_GL=osmesa`
  (`libosmesa6`, 2026-12-30); `egl` not tried.
- The viewer's Docker image needs `opencv-python-headless`: `opencv-python`
  needs `libxcb`, which the slim image lacks. Checked against a live `mslam`.

### Profiling, sanitizers and trying a change

- Profiling: configure a second build directory with `-pg` (`cmake -S . -B build/prof -G Ninja -DCMAKE_TOOLCHAIN_FILE=/opt/toolchain/gcc.cmake -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-pg -g -fno-omit-frame-pointer" -DCMAKE_EXE_LINKER_FLAGS=-pg`), build only `--target bench_slam` (a single-target build does not run `format-mslam`), run it from a scratch directory and read `gmon.out` with `gprof -b -p`. In that profile the entry named `spdlog::logger::log_<double&, double&, double&>` is mis-symbolised: its callers are `moptim::ChunkedCost<Point3PlaneDistance>`, so it is the point-to-plane residual/Jacobian evaluation.
- Sanitizers: `cmake -S . -B /tmp/mslam-asan -G Ninja -DCMAKE_TOOLCHAIN_FILE=/opt/toolchain/gcc.cmake -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS_DEBUG="-O1 -g" -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined"`, then build single targets (about 100 steps for `bench_slam`). It keeps asserts on, and is the only build in which moptim's same-manifold check in `addCost` runs (Release compiles it out). Run `bench_slam` there with `ASAN_OPTIONS=detect_container_overflow=0`: the image's protobuf is not instrumented, so reading a recording reports a false `container-overflow` in `RepeatedField` (`msensor::fromProtobuf`). `living_room_garden` takes about 40 s; both recordings ran clean on 2026-11-15.
- To try a change without touching the working tree, copy `.clang-tidy CMakeLists.txt CMakePresets.json cmake config grpc include src test third_party` (without `third_party/*/build*`, with `test/data` symlinked) to a directory inside the container and build `bench_slam` there (about a minute).

### Threads (oneTBB)

- Threads (oneTBB; the study, with the measurements: `git show 9c6fffa^:improvement_tbb.md`): `slam.num_threads` (optional, integer 0..256, default 1), `registration.num_threads` for `register_scans`, and `bench_slam --threads` set how many threads run the 1-NN correspondence search and the estimation of the surface normals the map does not have yet (1 = the original sequential loops, 0 = every hardware thread, n = at most n, caller included). Both go through one `ParallelExecutor` (`include/mslam/utils/Parallel.hh`, a bounded `tbb::task_arena` with a `static_partitioner`, inline when n < 2 x grain; TBB headers only in `src/utils/Parallel.cc`) that `Slam` / `ScanSequenceRegistration` create (`makeParallelExecutor`, declared before the registrations that use it) and pass to the registrations and finders; the same number sets `moptim::ExecutionContext::setThreads()` of the context they hand to the costs. The result is bit-identical at any thread count: a parallel body writes only its own index's slot, and compaction, storing the normals and constraint assembly stay sequential in the original order. Keep that rule for any new parallel code; if a pose differs between thread counts it is a bug, not noise (`FourThreadsMatchTheSynchronousReplay`, `ParallelCorrespondenceFinder.*`, `ParallelAlignMatchesSequentialBitForBit`). `IMap::getClosestNeighbor` / `findClosestNeighbors` must stay safe for concurrent readers (contract in `IMap.hh`). Build: CMake option `MSLAM_WITH_TBB` (default ON); without oneTBB the build is sequential and `num_threads` != 1 logs a warning (`libtbb-dev` to build, `libtbb12` in the deployment image). Config errors: `slam.backend` and a top-level `sycl` block (the removed SYCL settings) are rejected with an error naming `slam.num_threads`, `registration.num_threads` for the registration config. Measured 2026-11-16 in the dev container (M3 Pro host, 5 performance cores): `living_room_garden` register 1569 ms -> 670 ms at 4 threads (total 1946 -> 1050 ms), slower again at 6 to 8 threads; `register_scans` on the reference clouds 2.32 s -> 0.64 s at 8 threads. Sweep 2026-11-25 (test runner, Debian sid, GCC 16, x86-64 WSL2 host with 28 hardware threads, `bench_slam` with `test/integration/mslam.jsonc`, minima of 5 interleaved rounds; every pose identical to the old host path). Total ms, `living_room_garden` / `rooms`: old host 3862 / 1814; TBB t1 3890 / 1814, t2 2728 / 1334, t4 2144 / 1086, t8 1998 / 1032, t16 1993 / 1095, t0 (28) 2416 / 1221; the removed SYCL `native_cpu` path 2933 / 1643. `living_room_garden` register split, host -> t8: search 875 -> 215, normals 1522 -> 346, solve 666 -> 669 (moptim inline, one partition). From 16 threads on preprocess and solve get slower (solve 729 at t16, 817 at t0), probably spinning TBB workers hurting the sequential parts, so prefer an explicit count (`config/mslam.jsonc` uses 8; the Pi 5 config keeps 4, not measured) over 0. The integration config keeps 1.

### `Point3PlaneDistance` scalar code

- `Point3PlaneDistance` is scalar code on AVX+FMA builds (2026-11-25, `PointDistance.hh`): the Eigen expressions compile with `-mavx` to `vmaskmovpd` masked loads/stores for the size-3 vectors, which cannot be store-forwarded, so the residual and jacobian cost 10.9 + 25.7 ns per element (the SSE-only build of the same code needs 2.6 times less). The scalar version keeps the exact operation order of that machine code (explicit `std::fma` where it was fused, `opaque()` to keep the plain products from being contracted), so it is **bit-identical**: `bench_slam` final poses equal the pre-change ones to all 9 digits on `living_room_garden` and `rooms` at `--threads` 1 and 8, and `test_point_distance` checks it against the Eigen expressions with `EXPECT_EQ`. Measured on the x86-64 dev container (i7-13850HX, GCC 16, `-march=native`, `--threads 8`, `living_room_garden`, minima of 5): solve 675 -> 271 ms, register 1445 -> 1023 ms, total 2077 -> 1656 ms (with moptim's `AnalyticalJacobian` scatter specialised on the observation dim, 2026-11-25, which alone changed the solve by about 10 ms, within the noise, with the Eigen model, and by 96 ms with the scalar one). Other targets (SSE-only x86, aarch64/NEON) keep the Eigen code and their rounding; the Pi 5 gain, if any, is **unmeasured**. `Point3Distance` has the same stall (23.9 ns for residual + jacobian with AVX, 7.7 ns without, micro-benchmark 2026-11-25) and was left alone; the operation order of a rewrite would have to be read from its assembly the same way.

### Pose-graph strategy

- Pose-graph strategy (`slam.strategy`, optional, `odometry` default or `pose_graph`; docs in `docs/arch.md` "Pose-graph strategy", config table in the readme): an optional top-level `pose_graph` block (`PoseGraphParameters`, 15 keys, unknown keys rejected, defaults in `IConfig.hh`) and `test/integration/mslam_pose_graph.jsonc` (the integration config plus `strategy` and a synchronous block). The pipeline owns a `PoseGraphBackend` only in this mode; odometry runs no new code and its references above are unchanged (checked 2026-11-20: `bench_slam` poses of both recordings to the last digit). Files: `include/mslam/slam/posegraph/` and `src/slam/posegraph/` (`PoseGraph`, `PoseGraphOptimizer`, `KeyframeBuilder`, `LoopCloser`, `PoseGraphBackend`); tests `test_pose_graph_optimizer`, `test_pose_graph_keyframes`, `test_pose_graph_backend`, the pose-graph cases of `test_slam_pipeline`, `test_json_config` and `test_slam_server` (`StreamKeyframes`, `StatusReportsThePoseGraph`). Rules to keep: the front end stays in the odom frame and `T_map_odom` is applied on the output side only; `ISlamOutput` is called from the SLAM thread only (the worker publishes an immutable result the pipeline reads between scans); no result may depend on timing (`synchronous` for replays); the optimizer uses LEFT increments `T <- se3Exp(d) * T` and `[rho, omega]` order (a right-increment Jacobian is silently wrong); `ISlamOutput::clearMap()` (map only, keyframes stay) is what the pipeline calls to re-send the map, `reset()` clears both; the keyframe stream has its own epoch, bumped only by `reset()`.
  - `bench_slam --strategy <odometry|pose_graph>` overrides the config; in pose-graph mode each run ends with `SlamPipeline::finish()` and prints the counters, the accepted loops' keyframe gap / RMS / matched fraction ranges and the final pose in both frames (see the readme). Odom-frame pose = the odometry run's, to the last digit, in sync and worker mode and at any thread count.
  - Single-layer map and origin keyframe (2026-11-20): a voxel (`map.resolution`, via `PoseGraphParameters::mini_map_voxel_size`, keyed in the ODOM frame, which never changes) belongs to the first keyframe that observes it (`OwnedMapBuilder` in `KeyframeBuilder.hh`). Each keyframe has a `view` (everything it saw; only `LoopCloser` reads it) and an owned `mini_map` (what `StreamKeyframes`, the `StreamMap` re-send and `--save-map` publish). In pose-graph mode the per-scan map increment is the voxels `PoseGraphBackend::onScan()` returns (newly owned, moved by `T_map_odom`) instead of the registration map's increment; odometry mode is untouched. Ownership is decided on the SLAM thread; the worker only gets sealed clouds. After the last seed scan the pipeline calls `PoseGraphBackend::sealOpenKeyframe()` (`finish()` without the drain): keyframe 0 is exactly the seed scans at the identity pose, published before the first registered scan, and the next scan opens keyframe 1; seed scans ignore `keyframe_max_interval_s` so it cannot split them. `bench_slam` prints a `map:` line (published points, distinct map-frame voxels, their ratio, points held in views); the ratio was 4.52 and 6.11 before this change and is about 1.0 after (1.001 with loop closing off, where the map frame is the odom frame; the rest is keyframes moving against each other after a correction).
  - Integration test: `PoseGraphClosesTheLoop` (synchronous replay of `living_room_garden` with `mslam_pose_graph.jsonc`: at least 1 accepted loop, odom pose bit-identical to the odometry replay, map pose within 0.02 m of it and within 0.1 m of the origin). The `SlamIntegration` suite takes about 7 s (7.2 s on 2026-12-08; 8.1 s on 2026-11-20, when it was the only suite in the binary). Measured 2026-11-20 (rotation-only deskew) the map pose ends 0.6 mm from the odom pose (threshold has a factor 30); measured 2026-12-08 with the default translation deskew it ends 0.9 mm from the odom pose and 0.0444 m from the origin (odom 0.0446 m), 31 of 31 loops accepted, so the threshold has a factor of about 20. The recording does not end where it starts, so the map pose is not expected to go to the origin. `config/mslam.jsonc` is edited by the owner for live runs (it currently selects `pose_graph`), so `ShippedConfigs` in `test_json_config` only requires that it loads.
  - References measured 2026-11-20 (rotation-only deskew, before the 2026-12-08 default flip; current figures in "Current references (2026-12-28, ...)" above) in the dev container with `test/integration/mslam_pose_graph.jsonc` (`bench_slam`, synchronous, minima of 5 runs for the totals; pose = map frame, 9 digits; the odom pose is the odometry reference above in sync and worker mode and with `--threads 4`; the odometry references were re-checked to the last digit): `living_room_garden` map pose `0.044149131 -0.000921473 0.001098249 -0.003825262 0.002120160 0.487224230`, 75 keyframes (origin included), 74 odometry edges, 32 loop attempts, 32 accepted and 0 rejected, 32 optimizations and 32 map re-sends, odom-to-map 0.6 mm, 0.0442 m from the origin (odom 0.0436 m); published map 153303 points in 139415 distinct 5 cm voxels (ratio 1.100; before 657942 points, 145646 voxels, ratio 4.517), views 672045 points; total 3.07 s against 1.93 s for the odometry (back end 1.10 s, of which 74 ms without loop closing; optimizer 0.07 s; before this change 2.97 s and 1.06 s). `rooms` map pose `-0.013626547 -0.116623342 0.000022787 0.002590813 -0.001979306 -0.032793263`, 55 keyframes, 38 attempts, 19 accepted and 19 rejected, 19 optimizations and re-sends, odom-to-map 2.7 mm, 0.1174 m from the origin (odom 0.1149 m); published map 50733 points in 40625 voxels (ratio 1.249; before 292275 points, 47834 voxels, ratio 6.110), views 294786 points; total 2.01 s against 0.93 s (back end 1.05 s; before 1.90 s and 0.97 s). Accepted loops: `living_room_garden` gap (`new_id - candidate`) 18 / 47 / 73 (min / median / max), RMS 6.7 / 11.0 / 28.8 mm, matched 75.6 / 94.0 / 100 %; `rooms` gap 10 / 12 / 52, RMS 9.1 / 13.2 / 24.7 mm, matched 63.0 / 91.2 / 99.9 %. With `"synchronous": false` both recordings give identical poses and counters with fewer re-sends (22 and 7) and a smaller total (2.44 s and 1.23 s: the worker overlaps the next scans). The 2026-11-19 references (before ownership and the origin keyframe: map poses `0.043511902 -0.000820086 0.000861953 -0.003743440 0.002082524 0.487133859` and `-0.013788842 -0.115529818 0.000554677 0.002968972 -0.002117117 -0.032699264`, 74 and 54 keyframes) are replaced by these.
  - Mini-map voxel = `map.resolution` (2026-11-26; the figures below are rotation-only deskew, before the 2026-12-08 default flip; current, 2026-12-08: map pose `0.044370475 -0.000735907 0.002387255 -0.003666853 0.003040790 0.486976127`, 31 of 31 loops, published 90311 points in 38234 voxels): `pose_graph.mini_map_voxel_size` is no longer a config key (an unknown key now); `JsonConfig` sets `PoseGraphParameters::mini_map_voxel_size` from `map.resolution`, so the integration config's keyframes are thinned at 0.1 m instead of 0.05 m. `bench_slam` on `living_room_garden` with `mslam_pose_graph.jsonc` (dev container, x86-64 GCC 16): odom pose unchanged, map pose `0.043634741 -0.000511714 0.001797787 -0.003302777 0.002370968 0.487448365`, 75 keyframes, 32 of 32 loops accepted (RMS 10.7 / 13.8 / 36.4 mm, matched 71.6 / 92.4 / 100 %), published map 41394 points in 38371 voxels of 0.1 m (ratio 1.079). The 0.05 m figures in the paragraph below were measured before this change and are not re-measured.
  - Several points per owned voxel (2026-11-26; the figures below are rotation-only deskew, before the 2026-12-08 default flip; on 2026-12-08 the same run gives 90311 points in 38234 voxels, 2.145 points per voxel, keyframe overlap 1.101, largest keyframe cloud 31323 points): `PoseGraphParameters::max_points_per_voxel` (derived from `map.max_points_per_voxel` by `JsonConfig`, default 1, not a config key) is what `OwnedMapBuilder` keeps per owned voxel: 1 = the running centroid (as before), N > 1 = the first N raw points in arrival order, so the sealed cloud is the concatenation of the increments `add()` returned and `StreamKeyframes`, the re-send and `--save-map` show up to N points per voxel like odometry mode. The view (loop verification) is untouched, so poses, loops and the graph do not depend on N (checked: same map pose and loop ranges to the last digit). `bench_slam` with `mslam_pose_graph.jsonc` (N = 5) on `living_room_garden`: published 91023 points in 38999 voxels of 0.1 m, 2.122 points per voxel, keyframe overlap 1.100, largest keyframe cloud 31323 points (about 0.5 MB; the viewer's stream channel allows 64 MiB, gRPC Python's default is 4 MiB, about 250k points). The `map:` line now prints points per voxel and keyframe overlap instead of the single ratio.
  - Open points: the loop policy is left as it is by the owner's choice. In a room-scale recording almost every keyframe that is old enough has a candidate (32 of 65 in `living_room_garden`, 38 of 45 in `rooms`), so nearly each one verifies and, when accepted, optimizes and re-sends the map. In `rooms` most accepted loops are near neighbours (median gap 12 against `loop_min_separation` 10), not true revisits. The defaults of `loop_sigma_*`, `odometry_sigma_*` and `loop_search_radius` are guesses, not measured. The ICP verification settings (0.2 m gate, 0.1 m map voxel, one candidate per keyframe) are untuned. Known limits of the single-layer map, measured but not fixed: views still overlap in memory (views total about 4.4 times the published points on `living_room_garden` and 5.8 times on `rooms`; if it becomes a problem, build the verification target from owned points gathered around the candidate and keep only recent views); after a loop correction keyframes move against each other in the map frame, so two keyframes' owned voxels can overlap by the size of the correction (0.6 mm and 2.7 mm against a 50 mm voxel here, which is the 10 and 25 % excess in the ratio), and a long loop with a pruned registration map (`map.max_range`) would own the revisited area twice (merging on closure is the follow-up). Driven live on 2026-11-20 (worker mode, `living_room_garden` replayed in real time through `playback_publisher`, `client/slam_client.py` in a browser): "1 keyframes" and the origin map with its axis appear right after the seed scans, before the sensor moves; the run ends at 74 keyframes and 31 loops (one fewer than `bench_slam` because the replay starts before mslam's client connects, about 2 s of scans); the finished map is a single layer; the "Keyframe axes" checkbox (one 0.18 m triad per keyframe, `client/keyframe_renderer.py`) hides and shows them within the renderer's 0.5 s flush.
  - ThreadSanitizer: its runtime SIGILLs in this container (aarch64), so there is no TSan verdict on the worker thread; ASan and UBSan were clean on the pose-graph runs (2026-11-20, worker mode on both recordings and the three pose-graph test binaries). The threading is kept simple on purpose (one worker, one queue, one immutable result).

### `register_scans`

- `register_scans` (`src/register_scans.cc`, built by default, not installed) registers whole clouds point-to-plane, in command-line order: `build/gcc/register_scans [-c registration.jsonc] [--poses poses.jsonc] [-o merged.ply] [--save-poses out.jsonc] a.ply b.pbscan ...` (build: `--target register_scans`; usage in the readme). It only drives existing code through `ScanSequenceRegistration` (`src/slam/`: `VoxelFilter` thinning, `PointToPlaneRegistration`, a `VoxelHashMap` target, a second `IcpWorkspace` for the matched count / RMS), and config parsing lives in `RegistrationConfig` (`src/config/`, `config/registration.jsonc`; unknown keys and bad values throw). Poses file: flat JSON object, key = input file name (or the argument as typed), value `[x y z roll pitch yaw]` (m, rad, `R = Rx*Ry*Rz`) = pose of that cloud's frame in the common frame; `--save-poses` writes the same format. Facts to keep in mind: the map accumulates (cloud i is registered against clouds 0..i-1, never cleared); cloud 0 is not registered; each step starts from the previous estimate unless `--poses` lists the cloud; the map's search radius is `ceil(max_correspondence_distance / map.resolution)` voxels clamped to 1..8 (the SLAM uses one voxel, which would cut a 0.3 m gate to about 0.1 m); a `.pbscan` argument is concatenated raw (no deskew, no SLAM), so it must be a static recording (the two recordings in `test/data/` are moving); a step with no correspondences keeps its prior and the exit code is 2. Tests: `test_scan_sequence_registration`, `test_registration_config`, and the pbscan cases of `test_point_cloud_io`. Measured 2026-11-16 in the dev container with the default config, on clouds cut from a `bench_slam --save-map` map of `living_room_garden` (163616 points; the two halves and a third are disjoint or overlapping subsets of the same points, moved by a known transform, so this checks the tool, not accuracy on independently captured scans): a cloud displaced by 0.10 / -0.06 / 0.04 m and 0.01 / -0.015 / 0.03 rad is recovered within 0.7 mm and 0.13 mrad, 100% matched, RMS 21 mm (the map's own noise), 24 of the 30 rounds (the small-delta early exit does fire here), 1.5 s. A cloud whose prior is 1.4 m / 0.47 rad off converges to a wrong pose and the tool still exits 0: 32% matched and 110 mm RMS are the only sign, so read those two figures. The same cloud with a measured pose 5 cm / 0.02 rad off is recovered within 0.4 mm / 0.07 mrad in 16 rounds, and feeding `--save-poses` back as `--poses` gives a first-round correction below 0.01 mm. `living_room_garden.pbscan` as an argument loads 10838400 points (1447409 after thinning) and takes 86 s; its pose means nothing because the recording moves. No static `.pbscan` exists, so registering a recording is only covered by the synthetic unit tests. A pitfall the tests ran into: with no robust loss, two clouds that share only one surface but have other surfaces within the gate of each other (two walls meeting at a corner) drag those surfaces together round after round; give such a cloud a measured pose and a smaller `max_correspondence_distance`. The clouds of that measurement are kept in `test/data/registration/` (`a.ply`, `b.ply`, `c.ply`, plain PLY, not LFS; `poses.jsonc` holds c's starting pose and lists the true poses in its comments): `build/gcc/register_scans -c config/registration.jsonc --poses test/data/registration/poses.jsonc test/data/registration/{a,b,c}.ply` must print b at `0.099908569 -0.060199187 0.040658667 0.009875589 -0.014945448 0.029959427` and c at `1.499873182 -0.800181006 0.200337936 -0.000066134 0.000016581 0.499981177`; drop `--poses` to see c converge to a wrong pose.

### `dense_cloud`

- `dense_cloud` (`src/dense_cloud.cc`, built by default, not installed) writes a dense point cloud from a recording and a trajectory, no SLAM: `build/gcc/dense_cloud -c <config.jsonc> -t <trajectory> -o <out.ply> [--voxel m] [--min-distance m] [--max-distance m] [--min-intensity v] [--every n] [--no-deskew] [--deskew-translation on|off] [--max-time-diff ms] <recording.pbscan>`. `-t` is either the `bench_slam --trajectory` CSV or the TUM file of `--tum` / `mslam -t`, told apart by content (`parseTrajectory()`: first line with commas and `timestamp_ns` = CSV); one internal `Trajectory` (rows with a pose, a `TrajectoryStamp` ScanStart/ScanEnd, the TUM header's `# deskew = <token>`). CSV: keyed by the header stamp, exact match, odom frame, no seed rows. TUM: keyed by the scan END (`ImuScanSynchronizer::scanEndTimestamp`), exact else the nearest unused row within `--max-time-diff` (default 1 ms), a row serves one scan only, refused when `points_per_second` is 0, seed rows are deskewed and emitted. Each scan is deskewed as `Preprocessor::process` does, range/intensity filtered per point (no per-scan voxel), moved by its pose and streamed into a PLY (`PlyPointCloudWriter`, header count patched at the end), so the cloud is never in memory. Use the same config as the trajectory's run (IMU pairing, deskew, filters). Exact (0,0,0) misses are never emitted, in any mode (the rotation-only path drops them in its filter loop; since 2026-12-07 `--min-distance 0` no longer keeps them). `--deskew-translation` (default `preprocessor.deskew_translation`, which is on for a config file without the key since 2026-12-08, so for the integration configs; needs deskew, imu, `points_per_second`) runs the online translation path (`selectRawPoints()` + `deskewSelected()`, `Deskew.hh`) with the velocity from the trajectory: `chordMotion()` = `R_k^T (p_k - p_{k-1}) / (t_k - t_{k-1})` from the previous ROW, only when `t_k - t_{k-1}` is in (0, 1.5 x `N / points_per_second`], else rotation only for that scan (counted); gyro bias zero (a trajectory has none), speed limited by `kMaxDeskewSpeed`; the chord is exact for constant velocity, off by at most `a T^2 / 8`. The three modes are compared: `DenseCloudParameters::deskewMode()` gives the dense cloud's own token with the rule of the TUM header plus `points_per_second > 0` (`deskewed = deskew && with_imu && points_per_second > 0`; `translation` if deskewed and `deskew_translation`, else `rotation-only` if deskewed, else `off`), computed in `dense_cloud.cc` from the final parameters after the command-line overrides, and `trajectoryModeWarning(trajectory, dense_mode)` warns (one line on stderr naming both modes, what goes wrong and the option of the trajectory's mode: `--deskew-translation on` for translation, `--deskew-translation off` for rotation-only, `--no-deskew` for off; when the dense cloud is off it says to leave `--no-deskew` out) when the header token is one of the three and differs. Translation poses are at the scan end, rotation-only poses carry the translation about mid-scan, `off` poses are a scan average. CSV, foreign TUM files and an unknown token say nothing. Summary lines: `scans:`, `match:` (exact / near / unmatched rows), `deskew:` (translated / rotation_only / velocity_clamps), `imu sync:`, `points:`, `out:`. Logic: `DenseCloud.cc` (`slam`: `parseTrajectory`, `Trajectory`, `chordMotion`, `DenseScanProcessor`, `GlobalVoxelFilter`, `DenseCloudBuilder` with the real `ImuScanSynchronizer`), `DenseCloudExport.cc` (`slam_dense`: replay glue), `PlyPointCloudWriter` and `replayRecording` in `PointCloudIO.cc` (`slam_io`); tests `test_dense_cloud` (TUM matching, the constant-velocity flight through landmarks to 1e-4 m with translation on and about v x tau off, gap fallback, misses). Verified 2026-12-05 (rotation-only deskew, before the 2026-12-08 default flip; the counts are the same with the translation default, see "References (2026-12-08, ...)": 3623947 and 3674892 points kept) (dev container, aarch64, GCC 16) on `living_room_garden` with `test/integration/mslam.jsonc`: 1119 scans, 10742400 points read, 3623947 kept, 58 MB, 0.3 s; every point of that run's `--save-map` map (163439) is in the dense cloud within 2 µm once the 10 seed scans are added at the identity pose (`--no-deskew --min-intensity 0` with a trajectory of identity rows for their timestamps), so the tool reproduces the pipeline's deskew, pairing and transform exactly (with the rotation-only deskew: with the translation deskew the offline velocity is the trajectory's chord, not the online IMU prediction, so this match is not expected to the micrometre and was not measured); re-run 2026-12-07 after the TUM/translation work: same counts (the config's `min_distance_to_center` already dropped the misses). `mslam_pose_graph.jsonc` with `--deskew-translation on --tum` then `dense_cloud` with translation on: 1129 of 1129 scans exact, 1128 translated, 1 rotation-only (the first row), 0 clamps, 10838400 read, 3674892 kept (the same count as the rotation-only pair, since the minimum distance is tested on the raw points in both). Sharpness (2026-12-07, dev container aarch64 GCC 16, `test/integration/mslam.jsonc` unless noted, each dense cloud in the mode of its trajectory unless noted; "on" = `bench_slam --deskew-translation on --tum` then `dense_cloud --deskew-translation on`): `test/plane_thickness.py` (run on the macOS host with `uv run`, the container has no numpy) takes as thickness the standard deviation along the PCA normal of the neighbours within 0.1 m of 20000 fixed query points, over the patches planar in every compared cloud; median / p90. Simulator `two_rooms` (measured pattern, 829 scans, noise-free; 4821 patches planar in all four clouds): ground-truth poses (msim `--gt-log` converted to TUM) with translation deskew 0.04 / 0.07 mm, the same poses rotation only 6.26 / 11.00 mm, the SLAM's translation-run trajectory with translation deskew 0.20 / 0.73 mm, its rotation-only run rotation only 0.87 / 3.80 mm. `full-house-fast` (odometry; 7305 patches with three clouds): on 5.37 / 7.12 mm, off 6.51 / 9.26 mm (1.215 times thicker at the median), the translation trajectory built WITHOUT the offline translation deskew (the mismatch the warning is for) 11.75 / 14.32 mm; at 0.05 m radius (on and off only) 5.05 against 5.94 mm. `living_room_garden` with `mslam_pose_graph.jsonc` (15644 patches): on 4.67 / 7.22 mm, off 4.38 / 8.90 mm, median ratio 0.983 (the median patch is at the sensor's noise floor, the worst decile gains). With the right mode the deskew model is not the limit (ground truth + translation is 0.04 mm on noise-free data); the pose estimate is, and mixing modes is the largest error, hence the warning. The patch set depends on which clouds are compared (on and off alone: 14832 patches, medians 5.91 mm on and 8.22 mm off on `full-house-fast`), so compare numbers from the same command. Not measured: accuracy against ground truth on real recordings (the simulator numbers above are the only check against truth). `neighboorhood.pbscan` (CSV, 2026-12-05): 57062400 read, 26971170 kept, 432 MB, 1.6 s, memory flat.

- Files (since 2026-12-30; the paragraph above still names `DenseCloud.cc` and the
  old, long `dense_cloud.cc`, which were split up). Everything is in
  `slam/dense/`; `src/dense_cloud.cc` is only the entry point.
  - Library `slam_dense`: `DenseCloudParameters`, `DenseCloudBuilder` (recording
    against trajectory, with `chordMotion()`), `DenseScanProcessor` (one scan),
    `GlobalVoxelFilter`, `DenseCloudExport` (recording to PLY), `CloudColorizer`,
    `CameraView` (one image's pose and projection), `DepthImage`, `JpegImage`. `slam`
    no longer holds any of it.
  - Built with the tool only: `DenseCloudArguments` (command line),
    `DenseCloudInputs` (run folder, config, trajectory, calibration),
    `DenseCloudReport` (PLY header lines, errors about an empty cloud, summary).
- Colours (`--color`, 2026-12-30; user docs: readme, "Colours from the camera").
  `CloudColorizer` (library `slam_dense`) colours the finished cloud. First it
  chooses a frame for every patch of 3 cm, from the frames' times alone: it draws
  the patches into a coarse `DepthImage` per frame, and of the frames in which a
  patch is not hidden takes the one with the least `CameraView::expectedError()`
  (turn and travel during an exposure, and distance). Then a second pass over the
  recording decodes the frames chosen, one at a time. libjpeg is already in the dev
  image (`libjpeg-dev`). Tests: `test_cloud_colorizer`,
  `CameraCalibrationConfigTest` in `test_json_config`, `DenseCloudColor.*`.
  - The calibration is the block `camera_calibration` of the SLAM config (owner,
    2026-12-30), so that every saved run has it, for `dense_cloud` and `run_viewer`
    alike, without a new run format. It was a file of its own for a few hours, because
    a better calibration does not reach the runs that exist. That still holds: such a
    run needs the block in its `config.jsonc` edited by hand. Nothing hashes that file.
  - Without `--color` the file is byte-identical to the one of the build before
    (`living-room-with-camera`, 9.2 M points).
  - *History:* for a few hours each scan took only the frame nearest in time, without
    a test for hidden points. That coloured 10.5 % of the points of
    `living-room-with-camera` (57 % of the surface, in 5 cm cells); now it is 78.7 %
    (79 %).
  - *The projection is right.* msim's `fab_loop` with a camera mounted at (0.05,
    0.03, -0.04) m, yaw 5, pitch -3, roll 2 degrees, coloured with that calibration
    and the ground truth: the floor's points correlate 0.918 with the floor's
    image (0.816 with the nearest frame only). It is 0.717 with the mounting left at
    0 and 0.890 with the time 50 ms off.
  - *The tolerances* of the hidden test, on the same data (floor correlation) and on
    `living-room-with-camera` (points with a colour):

    | Setting | Floor | Points |
    |---|---|---|
    | no test | 0.670 | 100 % |
    | as it is: 5 cm + 3 % of the distance, 8 px cells, 4 px margin | 0.918 | 78.7 % |
    | twice the footprint of a patch | 0.926 | 66.6 % |
    | 4 px cells | 0.906 | 80.9 % |
    | 4 px cells, 2 px margin | 0.867 | 84.9 % |
    | 4 px cells, 5 % of the distance | 0.878 | 86.8 % |

    Check them again with a real calibration: the 4 px margin is for its errors.
  - *One frame per patch, not a mean of all.* The mean weighted by the expected error
    is as good in the simulator (0.906 against 0.902, with 6 % and twice the
    footprint), whose images have no motion blur. On the real recording it smears
    edges, because the images do not fit on each other to the pixel. The price is a
    visible seam where two neighbouring patches come from images of different
    brightness.
  - *Cost*, `living-room-with-camera` (629 frames, 597 used; x86-64, 4 cores): 6.1 s
    and 490 MB, against 0.6 s and 220 MB without colours. With `--voxel 0.02` 5.6 s and
    340 MB. The colours are the same at any thread count.
    `living-room-camera_2026-12-31_12-35-58` (`config/mslam.jsonc`, 676 frames, 651
    used, 9.6 M points; dev container on the Mac, 4 cores): 4.9 s and 540 MB, against
    0.9 s and 260 MB, and 85.1 % of the points have a colour. The older recording takes
    4.0 s and 500 MB there.
  - *The placeholder* comes from that recording: the rotation between frames seen in
    the images (essential matrix) against the integrated gyro. Tried from 700 to
    1400 pixels, the focal length fits best at 1100 to 1200, the camera's axes are
    within about 2 degrees of the LiDAR's and the stamps are about 7 ms early. The
    position cannot be found this way and is 0. At 2 m, 5 cm are 28 pixels.

### Trajectory export (TUM)

- Trajectory export (TUM, 2026-12-07): `bench_slam --tum <out.tum>` and the `trajectory.tum` of a saved run have one row per scan, `t x y z qx qy qz qw` (8 columns, the format `evo`'s TUM reader expects; not run through `evo`), in the loop-corrected map frame (odom frame for `odometry`); the readme has the section "Trajectory export (TUM)". `SlamPipeline::scanRecords()` holds a `ScanRecord{stamp_ns, T_odom_scan, keyframe_id, seed}` per scan that reaches the back-end step (recorded in `processScan` after the update and in `initScan`, with the identity for seeds; not in `processSyncedScan`; about 150 B per scan). `stamp_ns` is `t_end` (the scan's last point, `registrationTimeNs`); `keyframe_id` is `PoseGraphBackend::sealedKeyframes()` right after `onScan` (-1 for odometry). `PoseGraphResult::poses_odom` (new, one per keyframe) with `poses` give `resolveTrajectory()` (`ScanTrajectory.hh/.cc`): `(poses[k] * inverseRigid(poses_odom[k])) * T_odom_scan`, `T_map_odom * T` for a keyframe not in the result yet, the odom pose for odometry or a null result; that grouping is `PoseGraphBackend`'s and `bench_slam`'s, so the last row equals the printed map pose bit for bit (tested: `NeighborhoodLoopClosure.TheExportedTrajectoryMatchesTheGraph`, `SlamPipelineRecords.*`). Writer, reader and header (`TumTrajectory.hh/.cc`, in `slam`, no protobuf; add a `TumExportInfo` field and a line in `tumHeaderLines()` when a convention changes, e.g. a translation deskew): `t` is formatted and parsed as integer ns, never through a double; the reader requires 8 finite fields, strictly increasing stamps and a quaternion norm within 1e-3 of 1, and names `file:line`; the writer writes a non-increasing file anyway, with a `# WARNING` line. `tumExportRefusal()`: refused before the run when `points_per_second` is 0 or the LiDAR is off. `Preprocessor::stats()` counts scans whose deskew found no IMU sample. The names `Trajectory`, `TrajectoryRow` and `parseTrajectoryCsv` are the `--trajectory` CSV of `DenseCloud.hh`, a different file. Measured 2026-12-07 (rotation-only deskew, before the 2026-12-08 default flip; current, 2026-12-08: `living_room_garden` pose graph 1129 rows, last row `0.044370475 -0.000735907 0.002387255`, 74 seams 0.327 / 1.123 / 9.918 mm and 0.097 / 0.662 / 10.993 mrad; `neighboorhood` with the 0.05 gate 5954 rows, last row `-0.280246542 0.839715010 -0.148251595`, 410 seams 0.092 / 0.097 / 29.494 mm and 0.046 / 0.077 / 10.393 mrad, the last rows equal to the printed map poses; where the largest seam is now was not looked at) (dev container, aarch64, GCC 16): `bench_slam` poses unchanged to the last digit on `living_room_garden` with `mslam.jsonc` and `mslam_pose_graph.jsonc` (odom and map); `living_room_garden` pose graph 1129 rows (10 seed), `neighboorhood` 5954 rows, last rows `0.043634741 -0.000511714 0.001797787` and `-0.285243254 0.836434214 -0.153361548` = the printed map poses; `seams:` (keyframe boundaries, `se3Log((T_map(s-1)^-1 T_map(s)) (T_odom(s-1)^-1 T_odom(s))^-1)`) min/median/max `living_room_garden` 74 seams 0.35/1.16/7.30 mm, 0.11/0.61/9.77 mrad, `neighboorhood` 409 seams 0.08/0.09/137.2 mm, 0.03/0.08/8.75 mrad (an independent numpy check of the largest, at scan 3574, gives 137.2 mm; the largest seams are at scan 3574, about 171 s, and scan 459, and the cause is not investigated); the translation of each pose lags its rotation by about half a scan until the deskew translation lands (it did on 2026-12-08, "Translation deskew" below).

### Saved runs (`--save-run`, `runs_folder`)

Built on 2026-12-25 from the backlog item of 2026-12-24 (its text:
`git show 0c1e5c1:backlog.md`). User docs: readme "Saving a run"; design:
`docs/arch.md` "Saved runs". Code: `include/mslam/slam/run/` (`RunWriter`,
`RunFolder`), `slam/RunGraph.hh`, `slam/KeyframeImages.hh`, `utils/FileHash.hh`,
`utils/BuildInfo.hh` with `cmake/build_info.cmake`. Tests: `test_run_folder`,
`test_keyframe_images`, the `RunGraph`, `MapClouds` and image cases of
`test_slam_pipeline`, `test_camera_relay`, `DenseCloudCli` (refused options), and the
integration suite `SlamRunFolder`. How a live run starts and ends: next section.

- **Why a folder and not one file.** `viewer/` and `--map` read PLY,
  `dense_cloud` reads TUM, and any program shows a JPEG; from a single file each
  would need an export or a new reader. RTAB-Map keeps a session in one SQLite
  file, GLIM and hdl_graph_slam write a folder. Not taken:
  [LaMAR Capture](https://github.com/microsoft/lamar-benchmark/blob/main/CAPTURE.md)
  (a folder too, but without a file for loop closures or for the recording and
  configuration behind a run), [MCAP](https://mcap.dev) (for streams of messages:
  it could replace `.pbscan`, not this folder) and E57 (a possible export for
  surveying software).
- **Why it exists.** Files used to be linked by name only: on 2026-12-13 the
  trajectory behind a dense cloud was replaced by an empty one three minutes later.
- **Same results.** 15 replays (odometry, pose graph, localization, switches,
  msim) against a binary built from `0c1e5c1`: the printed figures, `--save-map`,
  `--trajectory` and `--tum` are equal to the last digit, with and without
  `--save-run`, and so is `register_scans`. One intended difference: the keyframe
  count in the TUM header now covers every mapping stretch (`living_room_garden`
  switched twice: 10 before, 59 now), because a switch released the back end and
  the header counted only what came after it.
- **Same folder.** Two replays give identical folders, also three with
  `pose_graph.synchronous` off. `--threads 4` and `0` change nothing but the
  override recorded in `run.json`.
- **`map.ply` is not made from what was published.** With `synchronous` off the worker
  may hand over its corrections in other batches, and the map is re-sent at other
  moments. If a run then switches to localization and no loop closed shortly before,
  the *published* points differ by a rounding (below 1 µm) from one replay to the
  next: 904 to 1164 of 42,260 in 10 replays (`full-house` switched at scan 215).
  `--save-map` writes those points, and at first `map.ply` had them too. It now has
  the keyframes' clouds, which the frozen map is built from: equal to the synchronous
  replay's in all 10.
- **Live = replay.** A live run that got a msim recording with camera
  (`fab_loop`, 1459 scans) from its first sample has the trajectory rows,
  `keyframes.csv`, `edges.csv`, map points, keyframe clouds and 96 images of the
  synchronous replay, byte for byte (three runs); no scan was dropped, and saving
  took 0.03 to 0.06 s after the loop had ended. A player that starts before `mslam`
  connects loses the first samples: then the runs differ for that reason.
- **Images.** Checked by a separate script that reads the `.pbscan` and applies the
  rule itself (the frame of the scan with the lowest mean turn rate): the same
  frame, byte for byte, for all 96 keyframes, and for 77 over a switch to
  localization and back. A recording whose camera is on another clock (120 frames,
  none within the run) gives no image and one warning. Not tried yet: a real
  camera.
- **Which frames count.** Those stamped during a scan of the run. Frames between
  two scans and in localization are not used. Checked live with a client: two mode
  switches (60 keyframes, all with the image of the rule).
- **Lost frames.** The loop's queue holds 64 frames, 6 s of a 10 Hz camera. With a
  loop made to sleep 8 s, 17 frames were lost and reported at the end.
- **Size.** `living_room_garden` 6.2 MB (75 keyframes: 4.6 MB, map 1.4 MB);
  `neighboorhood` 120 MB (411 keyframes: 90 MB, map 29 MB, trajectory 0.6 MB).
- **The commit.** `mslam-build-info` runs at every build and rewrites its file only
  when the commit changed, so nothing is relinked otherwise. `-dirty` means that a
  tracked file which goes into a build differs from it (`CMakeLists.txt`, `cmake`,
  `grpc`, `include`, `src`, `test` without `test/data`, a submodule at another
  commit), or another moptim tree. It does not see new files that git does not know,
  nor uncommitted changes inside a submodule, and it looks before the default build
  formats the sources. A worktree mounted alone into the dev container has no
  reachable `.git`: its builds say `unknown`.
- **The image.** `deployment/Dockerfile` built with `MSLAM_COMMIT` on the Mac
  (`pi5` preset): a live run in it, ended by `docker stop`, saved a complete folder
  that names the commit, with the poses of the native replay to the 9 decimals of
  the file. Not run on a Pi 5.
- **The configuration comes back from the text and the overrides.** `readConfigText()`
  reads the file once, for the parser and for the copy. `config.jsonc` keeps
  comments and formatting; there is no writer for a configuration.

### Live runs: Start begins one, Stop saves it (2026-12-30)

The owner's change. `mslam` waits for Start; Stop ends the run and saves it; a checkbox
stores the raw sensor data with it. Before, it mapped from its launch on, Stop was a
pause, Reset cleared everything, and a button saved what there was at that moment. User
docs: readme "Saving a run"; design: `docs/arch.md` "Live runs". Code: `slam/live/`
(`LiveRuns`, `SensorRecording`), `slam/RunStatus.hh`, `slam/RawSensorSink.hh`. Tests:
`test_live_runs`, `test_sensor_recording`, the Start, Stop and status cases of
`test_slam_server`, `RunFolderTest` (a failed write says why; which recording
`dense_cloud` takes), `SlamRunFolder` with `LiveRuns` over real recordings (a live run
is the replay of its raw data, a switched one too, a second Start gives the first run
again), and `client/tests/test_run_status.py` and `test_control_panel.py`.

Gone (older entries of this file keep these names):

| What | Instead |
|---|---|
| RPC `Reset`, the viewer's button, `SlamPipeline::reset()` and every `reset()` and `clear()` it called | Stop and Start: a run gets new objects |
| the pause: Stop, then Start again | nothing |
| RPC `SaveRun`, `RunSaver`, `RequestedSaves`, `RunSaving.hh`, `SlamPipeline::snapshot()`, `PoseGraphBackend::snapshot()` | a run is saved once, after `finish()` |
| `bench_slam --save-run-at` | `--save-run`; it was there to test a save in the middle of a run |
| `mslam -t`, `mslam --save-map` | `trajectory.tum` and `map.ply` in the run's folder |

What was measured for a save in the middle of a run (its cost, the wait for the back end,
the loops of the last keyframe) is in `git show e9acd56:docs/engineering_notes.md`, "Saved
runs".

- **Why new objects and not a reset.** `SlamPipeline::reset()` had to know every member,
  and did not: the deskew counts stayed, the preintegrator got the biases of the run
  before, the seed scans were not run again, and a localization became a mapping run. With
  new objects the second Start gives the first run again, byte for byte.
- **The state is asked for, not published.** `GetStatus` calls
  `ISlamControl::runStatus()`. Published by the SLAM thread, like the mode and the trust,
  it would come late: a client whose Start has just returned could still read "stopped"
  and offer Start again.
- **The prefix of the folder's name** comes from a client and becomes part of a path, so
  the server refuses a `/` and control characters in it. An empty one, as an older
  viewer sends, becomes `scan`.
- **The strategy without a run** is that of the next one: a viewer asks once, when it
  connects, which stream has the map. A localization start says `ODOMETRY` whatever is
  configured, because it sends no keyframes.
- **Saved or failed comes last,** after the viewers are cleared. Set earlier, the next
  Start could be accepted while the old map is still being taken away.
- **Raw data goes to the file before the SLAM's own queue,** so it has the scans that
  the loop drops, and at times one more at the end: the scan that waited for its IMU
  samples when Stop came. A camera frame is written when the loop takes it, so it can
  stand behind the scan it belongs to. That changes nothing, because a frame finds its
  scan by its stamp.
- **A recording that ends within an entry is the reader's business.** A write error, a
  power cut and a kill all leave one. msensor's `ScanPlayer` gives every entry before the
  first one that is not whole and warns with the bytes it leaves out, so nothing has to
  repair a file. An entry of size 0 counts as damage: no writer makes one, and a power cut
  leaves holes of zeros. If not even the first entry is whole it throws, because that is
  another file or a Git LFS pointer. 300 randomly damaged copies of a real recording gave
  the same entries as an independent reader in Python.
- **What the reader cannot see.** The format has no checksum. A hole of zeros within one
  long field (a coordinate of a scan, a JPEG) still parses, and the entry is taken with
  the zeros in it. After a power cut that can only be in what was not synced yet.
- **Queue, writing thread and sync are msensor's.** Nothing in them is about SLAM, and
  `remote_recorder` needs the same, so they are in its `ScanRecorder`. `SensorRecording`
  only passes the samples on and says what is missing. The sync has a thread of its own
  there: on a Pi 5 one `fdatasync()` took 0.2 s, but up to 13.4 s while other programs
  wrote to the card. On the writing thread that would have filled most of the 18 s queue,
  and what is queued is lost if the process dies.
- **How a power cut is tested.** The program writes into an ext4 of its own, a file on a
  loop device, which the ioctl `EXT4_IOC_SHUTDOWN` with `NOLOGFLUSH` shuts down during the
  run: from then on neither data nor journal reaches the disk. The kernel's own crash
  tests do the same. Then it is mounted again, as after a reboot. Figures:
  `docs/board_benchmarks.md`, "Third benchmark".
- **Tests that block instead of dropping scans** (`SensorOverflow::Block`) need a queue
  that holds the longest burst of scans without an IMU sample between them. In
  `living-room-with-camera.pbscan` (removed since) that was three, after a stall of the
  network; the longest left is two, once each in `outside` and `outdside2`. With room
  for one, the scan in the loop waits for IMU samples that stand behind the blocked scan,
  until `max_imu_wait` is over. `mslam` itself drops scans, so it never waits like this.
- **What was stored is never deleted.** A run that cannot be saved leaves its folder with
  the `recording.pbscan` and no `run.json`. `bench_slam --save-run` makes the run again
  from it.

Measured in the dev container (`playback_publisher` as the sensor server):

- **Raw data does not slow the SLAM.** Eight live runs of 28 s of
  `living-room-with-camera.pbscan` at real speed, four at a time, half of them with raw
  data: median of `Slam::Update` 2.08 ms with it and 2.10 ms without, the same two scans
  dropped in every run (the burst named above), CPU time 3.4 s against 3.2 s, 96 MB
  written. From Stop to saved it took 0.23 to 0.29 s in both cases.
- **A disk that stands still.** The disk of a run of 30 s with raw data was frozen
  (`fsfreeze`) for 10 s in the middle of it. Every sample was stored, and the time per
  scan and the scans dropped were those of a run on a disk that was not frozen.
- **A live run is its replay.** The real `mslam` on `living_room_garden` at real speed,
  pose graph on, 1129 scans: trajectory, keyframes, edges and the map's points and
  normals are those of `bench_slam` on its `recording.pbscan`, and those of `bench_slam`
  on the source, byte for byte.
- **A full disk** (the runs in 64 MB of `/dev/shm`): the recording ended after 395
  scans and replays up to there. The run went on. Stop reported `writing
  <folder>/trajectory.tum failed: No space left on device; the raw data is in <folder>`.
- **Commands at random.** Three clients sent Start, Stop, SetMode, SetPose and GetMap at
  random for 40 to 50 s, then came a Ctrl-C: 63 to 79 runs each time, some of a
  millisecond. Every folder left was complete or held raw data only. `dense_cloud` read
  each complete one with a recording, and the 22 of them that were not switched had the
  poses of their replays, digit for digit (3 replays had the one scan more). A build
  with ASan and UBSan found nothing. The slowest `GetStatus` took 66 ms, on the loaded
  machine.
- **The estimator is untouched.** Eight `bench_slam` runs and two of `register_scans`
  against `main`: all 614 files equal but for `format_version` and the commit. Time per
  replay unchanged (`living_room_garden`, minimum: 1145 ms, `main` 1158 ms; with the
  pose graph 1765 ms, `main` 1758 ms).

### Looking at a saved run (`run_viewer/`)

Built on 2026-12-25. User docs: `run_viewer/README.md`.

- **Why Rerun and not our own viewer.** Its timeline is what was missing: cloud,
  image, pose and plots of one moment together. `client/` is built on gRPC
  streams, and `viewer/` shows clouds without time. What Rerun lacks stays in
  `viewer/`: the ruler, eye-dome lighting, and speed with many millions of points
  (Rerun's own readme calls those slow). No way was found to click a keyframe and
  jump to its image: the time cursor selects the keyframe.
- **Why an importer and not a converter.** Nothing is written, so no second copy
  of a run can go stale.
- **Why `run.json` and not the folder.** Rerun asks all its importers. For a folder
  its own one loads every PLY and JPEG too, each as an entity at the origin (seen
  with 0.47.0), and an external importer cannot stop it.
- **One entity for all keyframes,** with a value for each on the timeline. Rerun
  slows down with many entities, and this way the cursor selects the keyframe.
- **The growing map is a second entity** (`world/map_growing`, 2026-12-29), not
  an option: Rerun hands an importer no options of the user, and a second entity
  is switched in the viewer with the eye of `world/map`. The layout opens with
  `world/map` hidden (owner), only for a run that has the growing one. Both hold
  the same points, so at the end of the run the growing map is the whole one.
  `map.ply` does not say which keyframe
  added a point, so it is estimated (`map_keyframes()`): the first keyframe
  cloud with a point in the same 0.1 m voxel; the file is in keyframe order, so
  the indices are sorted and the gaps interpolated. On a run with 137 keyframes
  and 139375 points: 75 % on the same keyframe, 97 % within 2, at most 7 off
  (against the best split of the file that the clouds allow, not a stored
  truth). The new entity adds 2 MB to a 28 MB `.rrd`.
- **Images in the 3D view** (2026-12-30), if the run's `config.jsonc` has a
  `camera_calibration`.
  - `camera.py` reads the block itself. It does not repeat mslam's checks, which the
    values passed when the run was made. Python's JSON reader takes no comments and no
    comma after the last element, jsoncpp takes both, so they are removed first.
  - A calibration that cannot be used does not refuse the run. The reason is shown in
    the viewer: Rerun drops what an importer prints unless it fails.
  - The image is at the pose of the trajectory at its own stamp plus the time
    offset, between two scans, not at the keyframe's: a keyframe can be open for
    1 m. Unlike `dense_cloud --color` it is also placed across a gap in the scans,
    and outside the run at the first or last pose.
  - Rerun counts pixels from the corner of the first one, the block from its centre:
    0.5 is added to `cx` and `cy`.
  - An image is taken away with `EncodedImage.cleared()`. After a `Clear`, 0.47.0
    still shows it (points do go away), so until then a keyframe without an image
    and a stretch of localization showed the image before them. The `Pinhole` is
    static: with it cleared as well, the 3D view reports an error. Scale 0 or an
    invalid rotation, to hide the empty frustum, give warnings.
  - Checked in Rerun's web viewer (software rendering) on a made-up run: a room with
    a checkerboard, its images ray-cast with the formulas of `lidarFromCamera()`.
    The corners in the map fall on those in a 96x54 image without a bias; without
    the 0.5 they are half a pixel off. Also on a run of `living-room-with-camera`
    (137 images): they are drawn on the frustum. Not checked: the native viewer, a
    run dropped on the open window.
- **Checked** with Rerun 0.47.0 on Linux, x86, without a GPU: runs of
  `living_room_garden` (pose graph, odometry, localization, two switches) and an
  msim run with camera (`fab_loop`, 96 keyframes, each with an image), saved by a
  GCC 14 build. A synthetic run of the size of `neighboorhood` (1.8 million map
  points, 411 keyframes, 135 MB) is read in 1.4 s. Not checked: macOS, the frame
  rate on a real GPU.

### Translation deskew

- Translation deskew (`preprocessor.deskew_translation`, 2026-12-07, optional bool; the owner made it the default on 2026-12-08; plan and measurements: `git show 8ebe4e4:todo.md`, "Deskew"; design in `docs/arch.md` "Deskew"): the default of a config file, when the key is absent, is on exactly when `deskew`, `points_per_second` > 0 and `imu` are all on, and off otherwise without an error (a config without an IMU loads as before); an explicit `true` needs those three and is an error without them (`validateDeskewTranslation()`, also run for `bench_slam --deskew-translation on|off`, which overrides the resolved value and the TUM header; `dense_cloud --deskew-translation` likewise); an explicit `false` is the old path. The struct default `PreProcessor::deskew_translation` (`IConfig.hh`) stays false, so a configuration built in code (the unit tests) keeps the old path unless it sets the field. Tests: `DeskewTranslationConfigTest` in `test_json_config` (absent with the keys, with imu off, with deskew off, with `points_per_second` 0, explicit false and true). Off, the old `deskewInto` path is untouched: `bench_slam` poses equal the pre-change binary to the last digit on `living_room_garden` with `mslam.jsonc` and `mslam_pose_graph.jsonc` (odom and map). On, `Preprocessor` selects the RAW points first (`selectRawPoints`: no exact (0,0,0) miss, raw range test), `deskewSelected()` (`Deskew.hh`, a free function `dense_cloud` can call) moves them (`q_i = R_end^T R_i p_i - v_end tau_i`, gyro bias subtracted in the total and the sweep, integer ns offsets `llround(i*1e9/pps)` = `ImuScanSynchronizer::scanEndTimestamp`'s formula, rotation-only hold convention), then `VoxelFilter` runs with its range test off. `SlamPipeline::makeDeskewMotion()` takes bias and `R^T v` from `slam_.state()` after the window and the split sample (the prediction at `t_end`, same live and replay; `lastDeskewMotion()`); `translate` is true only if the previous scan went through the IMU path, so false for the first scan after the seeds and after a LiDAR-only scan; `|v|` is limited to 20 m/s (`kMaxDeskewSpeed`) in `Preprocessor`. Counters (`Preprocessor::Stats`) are on bench_slam's `deskew:` line and in the TUM header, whose line starts `# deskew = translation|rotation-only|off` for `dense_cloud` to read (it warns on a mode mismatch; `--deskew-translation` removes the translation offline from the trajectory). Added with it: the `scan timing:` audit (`ImuSyncStats`: points per scan, header gap minus the previous scan's `N / pps`), `Slam::lastFit()` / `registration:` final RMS and matched fraction (the last round's constraints at the final pose, `IcpWorkspace::fitAfter`, a little optimistic against a fresh search; last two `--trajectory` columns), the per-scan "Deskew took" line at debug, the no-IMU warning once, and a startup warning for `deskew` with the IMU off. Suite `SlamIntegrationRotationOnlyDeskew` (`test/integration/mslam_rotation_only_deskew.jsonc`, `mslam.jsonc` plus `"deskew_translation": false`, which replaced the suite `SlamIntegrationDeskewTranslation` and its `on` config on 2026-12-08; sync, live and 4 threads equal bit for bit; about 7 s); the default translating replays are in `SlamIntegration`. Measured 2026-12-07, kept as the A/B it is (dev container, aarch64, GCC 16, `test/integration/mslam.jsonc`, off / on, minima of 3 interleaved runs; "on" is the default since 2026-12-08, and its `living_room_garden` pose was re-run on 2026-12-08, see "References (2026-12-08, ...)"): `living_room_garden` pose `0.043684327 -0.000851051 0.001199693 -0.003658588 0.002039034 0.487323628` / `0.044527819 -0.000733203 0.001518596 -0.003633488 0.002219126 0.487132320`, first round 8.998 / 4.466 mm, final RMS 13.68 / 13.18 mm, total 1851 / 1770 ms (preprocess 267 / 277, register 1499 / 1408); `full-house-fast` first round 17.09 / 9.35 mm, RMS 15.45 / 12.35 mm, total 2902 / 2559 ms; `living-room-v2` 13.13 / 5.37 mm, 11.65 / 10.16 mm, 2851 / 2588 ms. 1118 of 1119 scans translated, no clamps. About 73 % of the raw points are selected; the deskew stage costs about 40 ms more per run (selection pass, 120k `RotationIncrementMemo` misses on the gaps the dropped points leave, 26 ns per point against 15), made up in the registration. Scan timing: 9600 points in every scan; gaps within 0.1 ms on `living_room_garden`, 28 of 1881 scans off on `full-house-fast` (max 0.26 ms), 53 of 1474 on `living-room-v2` (max 0.24 ms). The default was off until the owner's decision of 2026-12-08 turned it on (the simulator A/B is in the "Verified" bullet under "Simulator"); the hold convention (Step 2) and the msensor packet padding (Step 3) are untouched.

- Accepted limits and observations of the deskew (from `backlog.md`, moved 2026-12-23):
  - Offline, `dense_cloud` translates the first scan after the seeds (and after a LiDAR-only scan) by the chord, while the online run deskewed it by rotation only, so its pose is half a scan off for that one scan. A TUM row carries no per-scan mode, so this is accepted.
  - The offline gyro bias is zero. The online estimate's run means are 3.7, 4.7 and 5.8 mrad/s on `living_room_garden`, `full-house-fast` and `neighboorhood`: 0.2 to 0.3 mrad over a scan.
  - `kMaxDeskewSpeed` (20 m/s) is an arbitrary bound. It never fired in mode A on any recording.
  - The `neighboorhood` odometry pose (no loop closure) moves 1.6 m between translation deskew off and on over the 214 m walk. There is no ground truth, so neither run is known to be better.

### Replay server, recorder and CPU target

- The replay server lives in `third_party/msensor` (`playback_publisher`); build it with `--target replay-server` (or `playback_publisher`). It is placed next to `mslam` in `build/gcc/`. Install it with `-DMSLAM_INSTALL_REPLAY_SERVER=ON` (off by default, so deployment images omit it).
- The recorder `remote_recorder -a <host:port> [-o out.pbscan]` (msensor) is wired the same way: `--target remote-recorder` (or `remote_recorder`), placed in `build/gcc/`, installed with `-DMSLAM_INSTALL_REMOTE_RECORDER=ON` (off by default; the `gcc` preset turns both on, `pi5` neither). Both tools are wired in `cmake/msensor_tools.cmake` (options and `mslam_msensor_tool()`; the top-level `CMakeLists.txt` includes it before `add_subdirectory(third_party/msensor)` and calls `mslam_add_msensor_tools()` after it); add another msensor executable there with one `mslam_msensor_tool(<executable> <build-target> <install-option>)` line.
- CPU target is set globally via `MSLAM_CPU` (default `native`; the `pi5` preset uses `cortex-a76`; `deployment/Dockerfile` builds `gcc` by default). It must be global for Eigen ABI consistency across TUs; don't remove or apply per-target. The `gcc` preset's toolchain adds `-march=armv8-a`, which overrides `-mcpu`'s ISA, so use `pi5` for Pi deployments.
- `jetson-orin-nano` preset (2026-12-27): `pi5` with `MSLAM_CPU` `cortex-a78ae`, for the Jetson Orin Nano (Super is a power mode of the same CPU). Meant for `deployment/Dockerfile` (`--build-arg PRESET=jetson-orin-nano`): JetPack has neither GCC 16 nor a CMake new enough for the presets file. Checked in the dev container on Apple silicon, not on a Jetson: it builds, the 959 unit tests pass and `living_room_garden` with `mslam.jsonc` gives the reference pose to the last digit.

## Running
- The sensor source is chosen by `remote_scanner` in the config: `"local"` uses the on-board Mid360, any other value is a `host:port` of a sensor server.
- Replay a recording as a separate sensor server, then point `mslam` at it:
  `build/gcc/playback_publisher -f <file>.pbscan [-s <speed>] [-p <port>] [--autoplay]` (`speed` 1.0 = real time, 0 = max; default port 50051), and in another terminal `build/gcc/mslam -c config/mslam.jsonc` with `remote_scanner` set to the server. The recordings are in `test/data/` (see "Recordings and correctness gates").
- In remote mode `src/main.cc` requests an IMU queue of 1000 (`k_remote_imu_queue`) and a scan queue of 5 (`k_remote_scan_queue`, changed from 1 in commit 8a27792) as the queue sizes of `msensor::RemoteImu` and `msensor::RemoteLidar`; keep the IMU depth in step with `SensorInput`, which takes `SensorInputOptions` (`max_queued_imus` default 1000, `max_queued_scans` default 1; `main.cc` uses the defaults; the old constants `k_max_queued_imus` / `k_max_queued_scans` no longer exist). Open point for the owner: the comment above the constants in `main.cc` says SensorInput keeps only the newest scan, so a deeper scan queue would be discarded on arrival, which disagrees with the value 5 (not changed here).
- Root `*.ply` / `*_out.pbscan` files are generated outputs.
- There is no `regression` skill in this repo or the workspace (checked 2026-11-14). The regression check is `bench_slam` on both recordings plus the integration test, as described below.

## Simulator (`simulator/`)
- `msim` is a MuJoCo Mid360 + IMU simulator (uv project, Python 3.13) that serves the msensor gRPC protocol like `playback_publisher` (`sensors.LidarService/getLidarScan`, `sensors.ImuService/getImuData`, default port 50051), so mslam connects to it through `remote_scanner`. Scenes are box floor plans in YAML (`scenes/`, format at the top of `src/msim/scene.py`); the sensor is flown with the keyboard in the MuJoCo viewer or follows a scripted trajectory (`trajectories/`). User docs: `simulator/readme.md`.
- It runs and is tested on the macOS host only, never in the dev container: `cd simulator && uv sync && uv run pytest` (100 tests, about 25 s, including an end-to-end gRPC test). The gRPC stubs are generated from `third_party/msensor/proto` on first use and are not checked in.
- Headless, deterministic: `uv run msim serve --scene scenes/two_rooms.yaml --headless --trajectory trajectories/two_rooms_loop.yaml --unpaced --gt-log gt.csv --exit-when-done`; `uv run msim check localhost:50051` audits rates, timestamps and sequence gaps. The viewer needs `uv run mjpython -m msim serve --scene ...` on macOS; if `libpython3.13.dylib` is not found (uv's standalone Python), symlink it into `.venv/lib/` (path in the error). `serve` prints the command line and every option at startup, marking defaults. From the dev container mslam reaches it at `host.docker.internal:50051`.
- Emulated conventions, taken from the msensor/mslam sources and the recordings: one ns clock; 9600 points per scan 5 us apart, header = first point, a scan every 48 ms; IMU 200 Hz with a 1.3 ms phase offset; accel is specific force `R^T (a - g)` in g, gyro rad/s, sensor frame = IMU frame (no lever arm); every point cast from the pose at its own time and expressed in that sensor frame (needs deskewing); misses are `(0,0,0)` with intensity 0 (point count kept). Paced runs drop the oldest samples like the real server; `--unpaced` blocks instead (lossless, reproducible, not real behaviour).
- Scan pattern (`--pattern`, `src/msim/pattern.py`): `measured` (default) replays the directions measured on `test/data/living_room_garden.pbscan` (4 beams, about 181 rev/s in azimuth, elevation nodding -7..52 deg with a ~102 ms period not locked to the scans, so each scan sees a different elevation band). Its table `simulator/out/mid360_pattern.npz` (87 MB, git-ignored) is built from the recording on first use, so it needs Git LFS pulled; without it `serve` stops with an error rather than falling back. `rosette` is the old synthetic pattern (full field of view every scan, unrealistic); a file path takes a `msim gen-pattern` `.npz` or a `.npy` table. Simulated scan k uses recorded scan k, cycling.
- Intensity (`src/msim/reflectivity.py`): Livox calibrated reflectivity, `150 * reflectance * cos(incidence)` (0..150) or `151 + 104 * cos` for retro-reflectors; detection range `40 m * (s / 0.1)^0.269` from the datasheet's 40 m at 10 % / 70 m at 80 %. Per-kind defaults (wall 0.4, floor 0.2, ceiling 0.45, obstacle 0.3) are calibrated so `two_rooms_loop` matches the median intensity of `living_room_garden` (49 vs 48); `min_intensity: 50` then drops about half the points, as on real data.
- Viewer keys avoid WASD: MuJoCo binds every letter to a display toggle, and S, W, R, L, K, G cannot be restored from Python (the other `opt.flags` are restored every frame). Motion keys: arrows (forward/back, yaw), Z/X strafe, E/Q up/down, Y/H pitch, U/O roll, N (hold) level, B level/body translation mode, Space brake, Enter reset. Full 3D attitude (rotation matrix, no pitch limit); the gyro is the same body rate that integrates the attitude. MuJoCo forwards presses and repeats but not releases, so held-key detection is a timeout (0.45 s / 0.18 s). The keys are unit-tested but have not all been driven by hand.
- Ground truth: `--gt-log` writes one row per scan at its last point time (where mslam registers it), R = Rz Ry Rx; `msim compare gt.csv est.csv` (est = `bench_slam --trajectory`) handles mslam's Rx Ry Rz Euler angles and matches on timestamp + 47.995 ms. `--record x.pbscan` writes an msensor recording for `bench_slam`.
- Verified: a `--record`ed `two_rooms` run (829 scans, noise-free) through `bench_slam` with the integration config: position error mean 16.3 mm, max 27.3 mm, rotation mean 0.41 mrad, all scans on the IMU path (measured before the measured pattern and the reflectivity model). The owner has run live mslam against it over gRPC with the viewer. The 2026-12-07 runs below re-measure it with both patterns (rotation-only figures in parentheses); no noise model is calibrated against the real IMU. Translation deskew, measured 2026-12-07 (`bench_slam test/integration/mslam.jsonc --deskew-translation on`, the same as the default since 2026-12-08, on `two_rooms` recorded with `msim --record`, compared with the ground truth): measured pattern position error mean 2.3 mm, max 22.9 mm, the along-track lag fitted against the ground-truth velocity 0.0 ms, rotation mean 0.45 mrad, max 2.95 (rotation-only: 18.7 / 43.8 mm, a 26.3 ms lag, 2.70 mrad); rosette pattern 0.9 / 4.1 mm, rotation 0.79 mrad (rotation-only: 22.8 / 42.0 mm, 3.73 mrad).
- People (2026-12-24; `src/msim/people.py`, `simulator/readme.md` "People"): walkers whose pose is a function of simulated time, so `Caster.cast` takes the time of every ray. Only the rays that pass near a person are tested against the six parts. `office` with its five people (WSL2, x86): 16 ms per scan against 12 ms without them; `--caster mujoco` needs about 1500 ms against 84 ms, because it moves the bodies for every ray. On `office_loop` 1.2 % of the points are on people (at most 6.5 % of a scan). `bench_slam` with `mslam_sim.jsonc` against truth, without -> with people: position error mean 6.6 -> 9.8 mm, max 92 -> 87 mm, final 0.5 -> 1.4 mm, final RMS 4.9 -> 6.4 mm; with `mslam_sim_pose_graph.jsonc` mean 8.9 -> 10.9 mm. No scan lost its IMU path in any of the four runs. Localization in a map made without them (two laps of `office_loop`, `mslam_sim.jsonc`, `bench_slam --switch 1632=localization` after the first lap, people shown from there; they are in 61 % of the scans, at most 8.1 % of a scan's points): tracking error in the second lap mean 6.2 mm, max 15.9 mm, the same as with the lap empty; 1632 scans tracked, none lost.
- Localization against truth (2026-12-14, localization Step 8; `test/localization_truth.py`, host, drives the dev container; `msim gt-to-tum gt.csv -o out.tum [--frame world|first]` writes the gt-log as a TUM with `# deskew = translation`, `msim compare gt.csv est [--frame first|world | --frame-of other_gt.csv] [--after-init N]` reads a CSV (offset 47.995 ms) or a TUM (offset 0), counts estimate rows without a match and reports the rows before initialization apart; docs in `simulator/readme.md`): `uv run --project simulator python test/localization_truth.py [--check] [--perturbed] [--record]`, about 27 s (65 s with the grid), needs the recordings and logs in `simulator/out/localization/` (git-ignored; `--record` re-records them byte-identically: headless, unpaced, `--no-wait-for-clients`, measured pattern, no noise). It builds the truth map (`msim gt-to-tum --frame world` of `loop_gt.csv`, then `dense_cloud -c test/integration/mslam_sim.jsonc --voxel 0.05` over `two_rooms_loop.pbscan`: 131954 points, bounding box = the scene's inner faces, plane thickness 0.02 / 0.07 mm median / p90) and runs `bench_slam --map --initial-pose --tum`. **Use `test/integration/mslam_sim.jsonc` / `mslam_sim_pose_graph.jsonc` (`min_intensity` 0, map built with the same value), not the integration configs: with `min_intensity` 50 the start view of `two_rooms_relocalize` has translation information 0.0252 against the 0.03 gate and is rejected as `degenerate`.** Reference, `two_rooms_relocalize` in the truth map with the true start `-1.0,-1.5,1.2,1.309` (world, heading in rad), accepted at scan 10, 0 Lost, 799 rows after the init window, position error init 0.10 mm, mean 0.47, rms 0.74, max 7.90 (the fifth tracked scan, a start-up transient with the sensor still), final 0.14 mm, rotation mean 0.08 mrad, max 0.98; the same in the SLAM-built map (`loop_sim_pg.ply`, `--frame-of loop_gt.csv`) 0.85 mm mean, 6.86 max, 0.14 mrad; the loop itself in the truth map 0.28 mm mean, 2.25 max; mapping the loop against truth (`--frame first`, rows after the 10 seeds) 2.32 mm mean, 22.93 max with `mslam.jsonc` (0.67 / 13.83 with `mslam_sim.jsonc`). Hints off by up to 0.5 m and 15 deg (18 of them) all give the same init error and tracking to 0.24 um; the same run is byte-identical at `--threads 4`. **Bound** (`BOUND` in the script, `--check` exits 1 outside it): run (a) accepted, no Lost scan, init error at most 1 mm, mean position error at most 1.5 mm, max at most 12 mm, mean rotation error at most 0.3 mrad. Noise-free simulator and a box world only. Details: `docs/localization_history.md`, Step 8.

## Recordings and correctness gates

### Recordings

- `test/data/` holds nine Mid360 recordings (scans): `living_room_garden` 1129, `living-room-v2` 1475, `full-house` 2219, `full-house-fast` 1882, `outside` 2404, `outdside2` 9165 (spelled so), `neighboorhood` 5954 (spelled so), and with camera frames `living-room-camera_2026-12-31_12-35-58` 1408 and `full-house-camera_2026-12-31_12-37-17` 2766. `rooms.pbscan` was removed in commit 1c0b5d0 ("remove rooms"): every `rooms` figure in this file is history that cannot be re-run. `living-room-with-camera.pbscan` (1312 scans, 629 frames) was removed on 2026-12-31 for these two: its figures here are history too, but commit 1c85d0b still has the file. The two recordings the gates below were written for were `living_room_garden` and `rooms`.
- All of them are Mid360 data: 9600 points per scan, scans 48 ms apart, IMU about every 5 ms. The accelerometer reports g, hence `imu_acceleration_scale: 9.80665`.
- `test/data/living_room_garden.pbscan` (1129 scans, 10846 IMU samples, 54 s) is the correctness gate. The sensor is carried out and back to its start, so the final position must be within 0.1 m of the origin (integration test and `bench_slam`). Current references are in "Current references (2026-12-28, ...)" under "Build & test"; the 2026-11-17 reference below is rotation-only deskew, before the 2026-12-08 default flip. Reference from 2026-11-17 in the dev container (corrected preintegration noise `Q` and `kImuWeight` 0.003, see "Preintegration covariance" below): pose `0.043610312 -0.000819964 0.001214670 -0.003684919 0.002024804 0.487212524`, 0.0436 m from the origin, 1119 IMU-path scans, 0 LiDAR-only, first-round correction 8.969 mm / 1.178 mrad, total about 1.98 s (register 1.59 s). Earlier reference from 2026-11-15 (manifold registrations, old `Q`, weight 0.01): pose `0.043671476 -0.000098382 0.001114079 -0.003311060 0.002207124 0.487497048`, 1119 IMU-path scans, 0 LiDAR-only, first-round correction 8.888 mm / 0.661 mrad, total about 1.98 s (register 1.56 s; minima over 5 runs interleaved with the old binary). Before the manifold change (2026-11-14): pose `0.043557395 -0.000103929 0.001146933 -0.003307221 0.002205761 0.487481382`, first-round correction 8.917 mm / 0.664 mrad, total about 2.17 s (register 1.77 s). The two poses differ by 0.12 mm and 0.016 mrad. The linear system of a round's first optimizer iteration did not change (old and new code compared on the same problem at four poses: the scan term agrees to rounding, the IMU factor to the 2e-8 noise of its finite differences); the later inner iterations now retract on the manifold instead of adding to an increment. For scale, the same code built with other flags (`-O1`, sanitizers) ends 0.05 mm and 0.08 mrad away, so do not read more than that into the last digits. An independent check: integrating the gyro alone over the recording gives a net yaw of 0.47 to 0.50 rad, which the estimate matches.
- `test/data/full-house.pbscan` (2219 scans, about 106 s) is a good baseline for loop-closure and drift checks. According to the owner (2026-12-13), the sensor returns to its origin after a long path through the house, so the final pose should be near the origin. The current odometry reference ("Current references (2026-12-28, ...)" under "Build & test") ends 14 mm from the origin, with a final yaw of 0.043 rad. It is not gated by any test yet.
- `test/data/living-room-camera_2026-12-31_12-35-58.pbscan` (68 s, 43 m, 676 frames) and `full-house-camera_2026-12-31_12-37-17.pbscan` (133 s, 90 m, 1328 frames) return to their start as well (owner, 2026-12-31). No scan, IMU sample or frame is missing in them. Measured on that day with `mslam.jsonc`, first round (mm / mrad) and final RMS (mm): 5.378 / 1.613 and 9.448, 5.530 / 1.584 and 9.794; the final poses are in `AGENTS.md`. With `mslam_pose_graph.jsonc` 101 of 119 and 223 of 260 loops are accepted, and the map pose ends 4.6 and 1.8 mm from the origin. In the second the sensor goes up a staircase (about 72 to 83 s) and down again (111 to 116 s): most of its 105 scans with too little structure are there, and the five that match nothing. The first ends on a scan, 0.4 ms after its last IMU sample, so a live run of the whole file waits `max_imu_wait` at the end (30 s in `SlamRunFolder`).
- `test/data/rooms.pbscan` (removed in commit 1c0b5d0, history only; 831 scans, 7503 IMU samples) has no ground truth. Do not gate on its final pose. Measured on 2026-11-14:
  - Its first 50 scans and first 50 IMU samples carry timestamps 57 to 59 s older than the rest (stale data, probably buffered and delivered when the recorder connected; the source was not traced). The map is seeded from those scans and scans 10 to 49 register LiDAR-only, so 781 IMU-path and 40 LiDAR-only scans are expected.
  - The owner says only `living_room_garden` loops back. The data nevertheless shows the `rooms` sensor ending close to its starting pose: the last 20 raw scans match 94.7% of the occupied 10 cm voxels of the first live scans (96.3% for scans taken while static, 10.8% for mid-recording scans), and gyro-only integration gives a net rotation of 0.02 to 0.13 rad. The estimate ends 0.117 m from the origin with 0.03 rad net rotation (pose `-0.015196915 -0.116118631 -0.004362015 0.000604909 0.001008117 -0.031340839`; since 2026-11-17, with the corrected `Q` and weight 0.003, `-0.013691906 -0.114092208 -0.000975852 0.002277877 -0.001382644 -0.031582373`, 0.1149 m, first round 10.906 mm / 1.418 mrad). This is not settled with the owner; do not assume either way.
  - Use it as a consistency probe: the final pose should not move when `reg_iterations` is 2, 3 or 4 (about 1 mm spread now; 0.5 m and 0.27 rad before IMU samples were paired with scans by timestamp).

### IMU fusion mode

- IMU fusion mode (`slam.imu_fusion`, optional, default `preintegration_factor`; the integration config leaves it unset, so the gates run mode A): `dead_reckoning` integrates the IMU forward only and seeds the pose-only `PointToPlaneRegistration` with it, velocity taken from consecutive registered poses and biases left at zero (see "IMU fusion modes" in `docs/arch.md`). It is for illustration, not gated. Measured 2026-11-16 in the dev container, `bench_slam test/integration/mslam.jsonc`, 1 run each, before the `Q` fix of 2026-11-17 (mode A in parentheses; the A poses are the 2026-11-15 references above; mode B does not use the factor, so its figures should not have changed):
  - `living_room_garden`: pose `0.043436625 -0.000816172 0.001106378 -0.003816995 0.002154183 0.486887720`, 0.0434 m from the origin (A 0.0437 m; loop gate 0.1 m), 1119 dead-reckoning scans, first round 21.286 mm / 2.565 mrad (A 8.888 mm / 0.661 mrad), total about 2.07 s (A 2.03 s).
  - `rooms`: pose `-0.012433700 -0.114887624 0.000619110 0.002878251 -0.003129444 -0.032638799`, 0.1156 m from the origin (A 0.1171 m), 781 dead-reckoning plus 40 LiDAR-only scans, first round 15.180 mm / 3.888 mrad (A 6.713 mm / 0.479 mrad).
  - So on these recordings B loops back as well as A and ends within 1 mm of it on `living_room_garden` and within 6 mm on `rooms` (final position), but its prior is 2 to 6 times worse and its velocity (finite difference of poses, 48 ms apart) is much noisier; A estimates a gyro bias of 5 mrad/s and an accel bias of 2 mm/s^2 over the run, B none.
  - 2026-12-07 (dev container, aarch64, GCC 16, `test/integration/mslam.jsonc`): mode B diverges on `full-house` and `full-house-fast`. Both end 0.9 to 1.3 km from their start, with `preprocessor.deskew_translation` off as well as on; with it on, the 20 m/s deskew speed limit fires 262 and 248 times. On `living_room_garden` mode B is fine (first round 21.1 mm rotation-only, 14.1 mm with the translation deskew; since 2026-12-08 the default translates in mode B too; measured 2026-12-07, and the mode B figures dated before that are rotation-only). Not investigated; see backlog.md, "Open issues".

### Judging a change

- When judging a change, compare the `bench_slam` poses and the first-round correction against the current references ("Current references (2026-12-28, ...)" under "Build & test"; those before 2026-12-08 are rotation-only), not only the integration test. A large first-round correction means the IMU prediction and the scan disagree in time or frame.

## Estimator conventions and pitfalls

### Time

- Time: a scan is registered at its last point's time, IMU samples are paired with scans by timestamp and never by arrival, and the IMU clock in `Slam` is not reset on the IMU path of `Update` (see "Time convention" in `docs/arch.md`). Before these three held, the first-round correction on `living_room_garden` was 12.8 mm / 1.60 mrad.

### IMU extrinsic

- IMU extrinsic (2026-12-20; readme "IMU extrinsic", `docs/arch.md` "Frames", open points in backlog.md "IMU extrinsic"): optional top-level `imu_extrinsic` (`translation` m, `rotation` roll/pitch/yaw rad, `R = Rx*Ry*Rz`, the IMU's pose in the LiDAR frame; Mid-360 nominal `[0.011, 0.02329, -0.04412]`, no rotation; set in `config/mslam.jsonc` and `deployment/config/mslam.jsonc` since 2026-12-20, not in any `test/integration/` config: the simulator has no lever arm and the integration configs keep the references). `ImuToLidar` (`ImuExtrinsic.hh/.cc`) converts each sample where it enters (`SlamPipeline::pushImu`, `DenseCloudBuilder::pushImu`): `omega_L = R omega_I`, `f_L = R f_I - (omega_dot x r + omega_L x (omega_L x r)) / imu_acceleration_scale` (MINUS: r is the IMU's position in the LiDAR frame), `omega_dot` the backward difference, none across a gap over 50 ms. The state stays in the LiDAR frame, so nothing downstream knows about it. Absent key = samples untouched: keep that path bit-identical (checked 2026-12-20: `bench_slam` poses and `--tum` files of `mslam.jsonc` and `mslam_pose_graph.jsonc` equal the binary before the change). Measured gain is about 1 % of the first-round correction (x86-64 GCC 15: `living_room_garden` 4.442 -> 4.414 mm, `full-house` 5.622 -> 5.529, `full-house-fast` 9.383 -> 9.343; final poses move under 1 mm) and it does not let `kImuWeight` rise. Tests `test_imu_extrinsic`, `SlamPipelineImuExtrinsic.*`, and cases in `test_json_config`, `test_trajectory_export`, `test_dense_cloud`.

#### Lever arm: size, effect and the `kImuWeight` sweep (2026-12-19 / 2026-12-20)

Moved from `backlog.md` on 2026-12-23.

Host: x86-64 Ubuntu 26.04 container, GCC 15.2, oneTBB, `--threads 1` (the
dev image is arm64 only). Without the key this build gives `living_room_garden`
first round 4.442 mm and the pose within 0.1 mm of the aarch64 reference, so
compare only within the table.

- **Size, from the raw gyro** (r = the Mid-360 offset, 5.1 cm): lever-arm
  acceleration median / p99 0.22 / 1.68 m/s² on `living_room_garden`,
  0.23 / 1.31 on `full-house`, 0.56 / 2.05 on `full-house-fast`, almost all of
  it the tangential `ω̇ × r` (hand-held angular accelerations of 5 to 11 rad/s²
  median); the centripetal term is 1 to 15 % of it. Error it puts into the
  factor's position increment over one 48 ms scan, at the true LiDAR states:
  median / p99 0.19 / 1.42, 0.21 / 1.14 and 0.53 / 1.96 mm. The factor's
  modelled standard deviation of that increment is 0.05 mm (accelerometer
  noise 0.01 m/s²/√Hz), about 18 mm after `kImuWeight` 0.003.
- **`bench_slam`, `test/integration/mslam.jsonc` plus the key** (off / on /
  translation negated): first-round correction `living_room_garden`
  4.442 / 4.414 / 4.536 mm, `full-house` 5.622 / 5.529 / 5.670,
  `full-house-fast` 9.383 / 9.343 / 9.580; final mean RMS 13.194 / 13.208,
  10.278 / 10.239, 12.398 / 12.346 mm; the final pose moves 0.85, 0.17 and
  0.29 mm, `living_room_garden` stays 0.0445 m from the origin and
  `full-house` 0.013 m. Centripetal term only (temporary build): no better
  than off.
- **`kImuWeight` sweep** (temporary environment override, not merged):
  0.01, 0.03 and 0.1 behave the same with and without the lever arm.
  0.01: `living_room_garden` 0.90 / 0.89 m from the origin (gate 0.1 m),
  `full-house` 0.014 m in both, `full-house-fast` 0.35 / 0.65 m; 0.03 and
  0.1 diverge by 100 to 270 m on all three. So the lever arm is not what holds
  the weight down; the larger IMU model errors are elsewhere (real
  accelerometer noise well above the modelled 0.01 m/s²/√Hz, sample timing,
  bias drift).
- Conclusion: correct and cheap, but about 1 % on hand-held Mid-360 data.
  It grows with `|r|`, with `ω̇` and with the factor's weight: a larger mount
  offset, a vehicle with fast yaw changes, or a stronger IMU factor once the
  other errors are modelled.
- `omega_dot` is the backward difference, the derivative over the interval
  `Slam::Predict` holds the sample for. Over a preintegration window the term
  telescopes to the change of `omega x r`, so its noise does not accumulate; at
  rest it adds 0.02 to 0.03 m/s^2 RMS per sample.

### Eigen temporaries, manifold and registration

- Never bind `.linear()`, `.translation()` or any block of a temporary Eigen transform with `auto` (`auto R = toAffine(...).linear();`): the block dangles. Under GCC 16 one such line in `ImuMath.cc` made 7 unit tests fail. Copy into `Eigen::Matrix3d` / `Eigen::Vector3d`.
- The registrations optimize the pose itself on a moptim manifold (`SE3Manifold`: 12 doubles `[R | t]` column-major, tangent `[rho, omega]`, `plus(T, d) = se3Exp(d) * T`, a LEFT increment). The IMU registration uses a `ProductManifold` of it and `Euclidean(18)` (state `[pose_j | v_j bg_j ba_j | v_i bg_i ba_i]`, ambient 30, tangent 24). A model's `jacobian` is the derivative with respect to the step at zero; a right-increment Jacobian is silently wrong. An optimizer and all its costs must be built from the same manifold object (the `addCost` assert is compiled out in Release). `Point3PlaneDistance` / `Point3Distance` take the pose `T` as state and apply `T * source_pose^-1` to inputs that `IcpWorkspace` already moved by the pose of the current round, so each model is built per round with that `source_pose`. `Point3PlaneDistance` has a scalar residual `n·(q − T·p)`. The IMU preintegration factor has an analytical jacobian (`ImuPreintegrationFactor::jacobian()`, used through `moptim::AnalyticalCost`; the numerical `NumericalCostCentral` is only the test reference), and its residual reads the state directly (no log/exp round trip).
- Registration always runs `reg_iterations` × `optimizer_iterations`: the early exit ends the ICP loop after four rounds that each moved the pose by less than 0.1 mm and 0.1 mrad (`isNegligibleRoundStep`, `IcpWorkspace.cc`), so it cannot fire with three rounds. (1 µm was tried first: loop-closure verification then ran 11.4 of its 20 rounds on average and the back end took 1.8 s on `living_room_garden`; 0.1 mm gives 1.46 s with the same accepted loops, RMS and matched fractions.) Before it the loop counted rounds whose optimizer returned `SMALL_DELTA`, which only means that round's own solve converged (its last tiny step was rejected on a rounding-level cost increase): with some roundings point-to-point ICP stopped after five of 30 rounds while still moving millimetres per round (`PointToPointRecovery` failed). It matters for `register_scans`, loop-closure verification (20 rounds) and the tests, not for the SLAM front end.

### `VoxelHashMap` search radius and seed scans

- `VoxelHashMap` searches `map.search_radius` rings of voxels around the query (optional, default 1, range 0 to 8, set in `main.cc`, `bench_slam` and the tests from the config), so the true nearest neighbour is only guaranteed within `search_radius * map.resolution` (0.1 m by default), while `max_correspondence_distance` is 0.3 in the test config. Lowering the gate to 0.1 breaks `living_room_garden` (measured before the timing fixes). Measured 2026-11-16, `bench_slam` on `living_room_garden` with the integration config: radius 2 gives pose `0.043182777 -0.000063221 0.001170334 -0.003363126 0.002206562 0.487423511` (0.49 mm from radius 1), first round 9.103 mm / 0.679 mrad, register about 2.23 s against 1.57 s.
- The first 10 scans only seed the map (`SlamPipeline::kInitScans`); they are range-filtered but neither downsampled, deskewed nor transformed by the pose.

### Surface normals kept in the map (2026-12-28)

A normal is computed when a scan first matches its map point and stays with the
point; what the code does is in `docs/arch.md`, "Surface normals". Before,
`NormalEstimator` had them in a hash table keyed by coordinates, which every
insertion emptied, so while mapping each scan computed all of its normals again:
about 40 % of the odometry's time at 1 thread on the Pi 5 and the Jetson, 20 to
25 % at 4.

**Time per scan** (mean in ms, before -> after; `bench_slam`, the two versions
alternating, best of 3 rounds on the boards, of 5 on the Mac and of 2 on
`neighboorhood`; Jetson Orin Nano Super in MAXN_SUPER; Mac = dev container on an
M3 Pro):

| Configuration, recording | Threads | Pi 5 | Jetson | Mac |
|---|---|---|---|---|
| `config/mslam.jsonc`, `living_room_garden` | 1 | 28.9 -> 22.4 (-23 %) | 29.1 -> 21.4 (-26 %) | 9.04 -> 6.29 (-30 %) |
| same | 4 | 16.1 -> 12.7 (-21 %) | 13.5 -> 10.8 (-20 %) | 4.44 -> 3.37 (-24 %) |
| `mslam.jsonc`, `living_room_garden` | 1 | 3.79 -> 2.62 (-31 %) | 4.05 -> 2.70 (-33 %) | 1.61 -> 1.03 (-36 %) |
| same | 4 | 2.11 -> 1.67 (-21 %) | 2.06 -> 1.67 (-19 %) | 0.91 -> 0.71 (-22 %) |
| `mslam_neighborhood.jsonc`, `neighboorhood` | 4 | 17.6 -> 14.7 (-16 %) | 14.4 -> 11.8 (-18 %) | 4.39 -> 3.70 (-16 %) |
| `mslam.jsonc`, `living_room_garden` localized in its own map | 1 | | | 1.07 -> 0.97 (-10 %) |
| `mslam_neighborhood.jsonc`, `neighboorhood` localized in its own map | 4 | | | 3.60 -> 3.14 (-13 %) |

The `neighboorhood` mapping row leaves out the back end, whose work depends on which
loops close (below). The 99th percentile falls with the mean: with
`config/mslam.jsonc` at 4 threads from 30.2 to 24.8 ms on the Pi 5 and from 20.1 to
14.8 ms on the Jetson, for a scan every 48 ms. Of the time left, the search for the
nearest point is the largest part (59 % on the Mac with `config/mslam.jsonc` at 1
thread; the normals are 3 %). The initial alignment of a localization takes 21
instead of 31 ms (`living_room_garden`, 1 thread) and 87 instead of 106 ms
(`neighboorhood`, 4 threads).

**Why a normal is not updated.** It can change when a point lands closer than its
fifth neighbour. A prototype that dropped exactly those normals gave the old poses
to the last digit, but it was slower and more code: outdoors it still computed 41 %
of the normals. Judged by the simulator, which knows the true path, computing once
is also the more accurate of the two. 24 recordings (a long corridor, an office with
people walking, a fab, two rooms, a single room and a tumbling sensor, 4 noise seeds
each: range noise 1 or 2 cm, IMU noise, bias and bias walk), each with
`mslam_sim.jsonc`, `config/mslam.jsonc` and `mslam_neighborhood.jsonc`:

| Error, once / updated | Geometric mean of 72 pairs | Worse in |
|---|---|---|
| Position, RMS | 0.92 ± 0.03 | 18 |
| Position, maximum | 0.94 ± 0.04 | 22 |
| Position at the end | 0.95 ± 0.08 | 33 |
| Motion over 50 scans | 0.91 ± 0.03 | 19 |
| Rotation, mean | 0.96 ± 0.02 | 27 |

The median RMS is 5.5 instead of 6.3 mm. Real recordings cannot decide it: rounding
differences in the normals alone move `living_room_garden` by 1 to 4 mm on average.

**A misleading measure.** A mapping run agrees less well than before with a
localization in its own finished map: on five real recordings mapped with
`mslam.jsonc` the median distance between the two paths is 1.2 to 1.35 times as large
(0.4 to 0.6 mm more; no clear change with the pose graph). That is not accuracy. On
the 24 simulator recordings the same ratio is 1.47, worse in all 24, while the RMS
error of the mapping against the truth is 4 % smaller and so is the localization's.
The localization computes its normals in the finished map, and the updated ones of
the old rule are closer to those.

**Rounding decides more than it seems.** `living_room_garden` mapped and localized in
its own map with 16 values of `imu_acceleration_scale` that differ in the 12th digit:
the localized paths differ from each other by 1 to 3 mm in the median and by 20 to
50 mm at the worst row, before and after this change (the final pose of the mapping by
0.3 mm). Two such runs agree to 1e-6 mm until they are 0.01 to 0.4 mm apart from one
scan to the next: a decision at that scan fell the other way. So a localization
started 0.3 m and 10 degrees off, which finds the same pose but for rounding, differs
from the exact start for a while in 3 of the 16, by up to 14 mm (before: in 4, by up
to 22 mm). Three integration tests compare such runs. Their limits are measured over
the 16 values since 2026-12-28; the earlier ones failed for some of them, two of the
three with the build before as well.

**Lost poses.** `full-house-fast` leaves the `full-house` map. Its Lost pose is
Tracking again at a wrong place in 15 of 64 runs that differ only by rounding, and
was in 4 of 64 with the build before. The normals are not the reason: the build that
localizes makes no difference (old maps: 4 with the old build, 2 with the new one; new
maps: 14 and 15), and on 12 other walks that leave their map (`living_room_garden`,
`full-house` and `full-house-fast` switched to localization after 200 to 900 scans, the
last two also in the `living-room-v2` map; 32 runs each) it is 26 of 384 runs with the
old build and 21 with the new one, some walks better, some worse. Millimetres in a map
decide where a runaway pose is caught. Open issue in `backlog.md`.

**`float`.** The map keeps them in the precision of its points, and `map.ply` too, so
the file's normals are the computed ones bit for bit. A prototype in double was not
measurably better: RMS error float / double 1.04 ± 0.04 over the same 72 runs.

**Fewer than 5 neighbours.** Those normals are not kept. They are 0.1 to 0.6 % of
the matches while mapping and below 0.1 % while localizing, so nothing was added to
save computing them again.

**Memory.** 12 bytes per place in the pool, 75 % on top of the points: 4 MB on
`living_room_garden` with `mslam.jsonc`, 240 MB on `neighboorhood`, whose pool has
320 MB. The hash tables of the workspaces are gone.

**In the file.** 28 instead of 16 bytes per point: 2.5 instead of 1.4 MB for
`living_room_garden`, 51 instead of 29 MB for `neighboorhood`, which loads in 0.4
instead of 0.3 s. Computing the normals makes writing the file slower: by 4.7 s on
the Mac, 12 s on the Pi 5 and 16 s on the Jetson for the 1.8 million points of
`neighboorhood`, by 0.3 s on both boards for the 147,000 of `living_room_garden` with
`config/mslam.jsonc`. It runs on 1 thread, so that a save during a run leaves the
others to the SLAM.

**Why a hash in the file.** The settings in the header do not say whether the points
are still those the normals were made from. Turning a tilted map into a z-up frame
(readme) with a script that keeps the header and `nx ny nz` gave a file that was
accepted, and localization was lost after 239 scans; without those normals it tracks
all 1119. So `normals.hash` covers the points and the normals, and `normals.version`
the rule that made them.

**Loops on `neighboorhood`.** Which of them close depends on rounding, before and
after. Over 9 values of `imu_acceleration_scale` that differ in the 12th digit, the
return to the start is closed in 8 runs and missed in 1 with either version (the
missed one ends 0.9 m from the others). The old one closes it at the first attempts
in 5 of them and about 20 keyframes later in 3, the new one in 7 and 1. The run
with the exact 9.80665 is one of the late ones now, hence 21 instead of 45 accepted
loops and a map pose 9 mm from the old reference.

These figures are for `keyframe_distance` 0.5 and `loop_max_rms` 0.05. The test
config moved to 1.5 later on 2026-12-28 and the loop stopped closing: all 27
verifications of the return ended at 52.8 to 72.8 mm RMS, above the gate (at 1.0 m
too). The normals were not the cause: 0.5 m gave the reference again to the last
digit. `loop_max_rms` 0.06 closes it at 1.5 m in 9 of 9 perturbed runs, within 23 mm
and 10.6 mrad of the reference; the exact 9.80665 gives map pose `-0.292246639
0.831975234 -0.159476000 0.063362762 0.145434278 1.264165732`, 178 keyframes, 24 of
35 accepted. Also tried at 1.5 m, one run each: 0.055 closes; 0.08 closes (9 of 9
runs) but accepts every verification; `loop_submap_keyframes` 1 closes, 4 and 6 do
not; `loop_search_radius` 3 does not. The product default stays 0.05.

### Preintegration covariance

- Preintegration covariance (fixed 2026-11-17): the per-sample noise is `Q(dv) = na²·dt`, `Q(dp) = ¼·na²·dt³` and `Q(dv,dp) = ½·na²·dt²` (a numpy Monte Carlo of the same recursion matches it within 0.35%; test `ImuPreintegrator.CovarianceOfStaticAccelNoiseMatchesContinuousModel`). The old `Q(dp) = na²·dt` without the cross term made the position variance about 1300 times too large. Correcting it alone with `kImuWeight` 0.01 moved `living_room_garden` to 0.98 m from the origin: the white-noise covariance is overconfident for the real IMU error (sample timing, no lever arm, bias drift). Swept with `bench_slam`: 0.003, 0.001, 0.0003 and 0.0001 all pass the gate (0.043 to 0.044 m); below about 0.0003 the first-round correction reaches the dead-reckoning level (21 mm), so the factor no longer helps. 0.003 was kept; where the failure starts between 0.003 and 0.01 was not measured.

## Known open issues (found 2026-11-14, not fixed)
Performance, as shares of a gprof run on `living_room_garden` taken before the timing fixes (the pipeline was single-threaded then; the two searches below run in parallel on oneTBB when `num_threads` != 1, see "Threads" above):
- 5-nearest search plus eigen-solve for surface normals, about 35%, because in mapping every scan computed all of its normals again. Fixed 2026-12-28: they are kept in the map ("Surface normals kept in the map" above).
- 1-nearest correspondence search, about 26%: per-point work on a read-only map; runs in parallel on oneTBB when `num_threads` != 1 (default 1).
- IMU factor numerical Jacobian, about 11% (measured before the manifold change). Fixed: the factor has an analytical jacobian. `se3Log` (`SE3.hh`) also calls `Transform::rotation()`, which runs an SVD, where `.linear()` would do; `ImuRegistration` now calls it once per `Align` (first-round correction) and the IMU factor no longer calls it.
- Deskew, about 10%: it rotates all 9600 points although about 11% survive the filters.

Estimator:
- Registration stops before converging: before the timing fixes the third round still moved the pose by 2 to 4 mm on average, and 8 rounds were needed to reach 0.4 mm. After the fixes, 2 rounds give the same final pose as 3 within about 1 mm on both recordings and are about 17% faster. One round, or one optimizer iteration per round, broke `living_room_garden` before the fixes; not re-measured since.
- Tilted start (read from the code, untested; both recordings start level): init scans go into the map in the raw sensor frame while the state takes roll and pitch from a single accelerometer sample.
- `SlamState` stores Euler angles (singular at ±90° pitch) and converts to and from a rotation matrix on every IMU sample.
- A scan is inserted into the map even when registration found no correspondences. There is no robust loss and no planarity check on the normals.
- LiDAR residuals have unit weight, the IMU factor is scaled by a hard-coded 0.003 (`kImuWeight`, see "Preintegration covariance" above), and the IMU noise parameters are not in the config.
- The pose is published per IMU sample although samples are processed in a burst per scan, and the map history (`MapStream`) grows without bound (`StreamMap` offsets are indexes into it, so any bounding or compaction must keep the epoch/offset contract: bump the epoch or keep offsets absolute).
- Not verified anywhere: a live sensor run, the `pi5` preset, the streaming RPCs (`GetTransformedScan`; `StreamMap` and `GetMap` are covered by `test_slam_server` with a real stub, `GetMapIncrements` is not), and the 50 ms IMU wait with an absent IMU stream outside unit tests.

## Repo layout gotchas

### Build and submodules

- Since msensor `837f063` (2026-12-23) the legacy global C++ names and the bare CMake target names are gone: use `msensor::` for both. mslam links `msensor::msensor`, `msensor::client` (the remote client, separate from `msensor::server`, which holds only the services), `msensor::mid360`, `msensor::config`, `msensor::scan_recorder`, `msensor::interface`, `msensor::lidar_proto` and `msensor::sensors_proto`. A bare name is not rejected by CMake: it becomes `-l<name>` without include directories and fails only at compile or link time. As a subproject msensor builds without `sensor_publisher`, OpenCV and libi2c (`MSENSOR_BUILD_PUBLISHER` is off).
- Since msensor `04196dc` (2026-12-29) a sensor server is read with one class per sensor (`RemoteLidar`, `RemoteImu`, `RemoteCamera` in `remote_sensors.hh`) on a `ServerConnection`; `SensorsRemoteClient` and `RemoteCameraClient` are gone. `main.cc` puts the LiDAR and the IMU on one connection and `CameraRelay` its camera on another: every `ServerConnection` is a connection of its own. `RemoteCamera` delivers a `CameraFrame` instead of the protobuf message, so `CameraRelay` reads the image size from the JPEG header (`msensor::jpegSize()`), and a frame that is not MJPEG arrives without bytes. The protocol and the `.pbscan` format did not change. Checked against a build with the old msensor: the four reference recordings are identical to the last digit. Live (`fab_loop` with the camera, playback at 2x), the TUM trajectory equals the synchronous replay in 7 of 7 runs with the old client and in 8 of 9 with the new one; in the other run the loop itself dropped 2 scans in a stall (`Dropped 2 scan(s) that were not processed in time`), not seen again.
- `third_party/` are submodules (`moptim` optimizer, `msensor` sensors/recorder, `robin-map`); `msensor` is maintained in-house (its recording/playback and gRPC code is fair game), `moptim`/`robin-map` are external. Submodules show as modified in git status.

### `SlamServer` RPCs

- `SlamServer` map RPCs: `StreamMap` is the cursor-based stream (contract in `grpc/slam.proto` and the readme: `(epoch, offset)`, first message an empty epoch chunk, reset announced at once). `GetMap` / `GetMapIncrements` are deprecated but unchanged. Each `StreamMap` handler copies at most 1024 chunk pointers out of the history (`MapStream`, `StreamCursor`) per acquisition of its mutex and never holds it while concatenating or writing; keep the SLAM-thread calls (`updateMapIncrement`, `reset`, ...) O(1). `reset()` bumps the epoch (non-zero, randomly seeded per process). Its tests build a real server on a unix socket (`RunningServer` in `test_slam_server.cc`).
- `SlamServer::GetStatus` (unary, `SlamStatus` in `grpc/slam.proto`) reports the SLAM server's link to its sensor server: `SensorLink` UNKNOWN (no source attached), NOT_APPLICABLE (`remote_scanner` is `local`), DISCONNECTED, CONNECTED_IDLE, STREAMING, plus the sensor address and the age in ms of the last scan and IMU sample (-1 = none yet). `src/main.cc` attaches a `RemoteSensorStatus` (over `msensor::ServerConnection::linkUp()` and the `lastSampleAge()` of the `RemoteLidar` and the `RemoteImu`) or a `LocalSensorStatus` with `SlamServer::setSensorStatus` (a `shared_ptr`, so a request in flight never outlives it; detached before `main` returns). `classifySensorLink()` (`include/mslam/slam/SensorStatus.hh`): not connected is DISCONNECTED; connected with both streams' last sample at most `kSensorStreamingMaxAge` (2 s) old is STREAMING; any other connected state is CONNECTED_IDLE (a paused `playback_publisher` is connected and silent, so it is idle, not disconnected). The log line in `main.cc` used to say "Connected to remote sensor server" right after the client was started, before any connection existed (gRPC connects lazily and retries every second); it now says "Connecting". Tests: `SlamServerTest.Status*`, `SensorLinkClassification.*`, `SlamServerStatus.IsServedOverTheWire`; the viewer side is `client/sensor_status.py` and `client/tests/test_sensor_status.py`.

### Viewers and Docker

- `client/` is a Python viewer (uv, `proto_gen/` generated from `grpc/slam.proto`; after a `.proto` change regenerate only `slam_pb2*` with the command in `client/README.md`, passing just `../grpc/slam.proto`, so the unrelated stubs do not change); `viewer/` is a TypeScript browser PLY viewer (`npm run dev`; run `npm ci`, `npm run build` and `npm test` in the devcontainer, since `node_modules/` is installed for Linux; tests are vitest `src/*.test.ts`, node environment).
- Docker builds: `deployment/Dockerfile` (SLAM), `deployment/DockerfileViewer`. The Dockerfile builds `gcc` by default; `pi5` is GCC (`MSLAM_CPU` `cortex-a76`, `MSLAM_WITH_TBB` ON) and the runtime stage installs `libtbb12` (the install rule skips `/usr/lib`, so the runtime package is needed). The Docker image itself and a run on a Pi 5 are not verified.
