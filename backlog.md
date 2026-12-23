# Backlog

- Map saving (dense and sparse). Dense, offline: `dense_cloud` (readme, "Dense
  point cloud from a trajectory").
- [x] Trajectory saving for offline dense reconstruction (2026-12-07:
  `bench_slam --tum`, `mslam -t`; see "Trajectory export" below)
- [ ] Per-sensor confidence and pose covariance (REQ-007.1 / 007.2): plan in
  "Per-sensor confidence and pose covariance" below, not started.
- [ ] LiDAR–IMU extrinsics of the Mid360: model the transform between the IMU
  and the LiDAR, and give the system a way to hold and carry it. See
  "LiDAR–IMU extrinsics (Mid360)" below; the model and the config key are done
  (2026-12-20, about 1 % on the first-round correction), carrying it with the
  recordings is not.
- [ ] Parameter server: services to get and set parameters, with an option to
  store them persistently. Not started.
- [ ] Model robot odometry (wheel odometry) as part of the optimization, as a
  new residual group beside `lidar` / `imu` (see "Adding a sensor" in
  `docs/arch.md` "Confidence"). Not started.
- [ ] Model GNSS as part of the optimization, as a new residual group, and
  decide how it enters the pose graph. Not started.
- [x] Cameras in the simulator, in recordings and in the Python viewer, with
  no change to the estimator. See "Cameras: simulator, recordings and viewer"
  below; done 2026-12-22, msensor's part merged 2026-12-23.

## Open issues (not fixed)

- Start, Stop and Reset return OK silently when no control is attached
  (`SlamServer.cc:660-684`), and the server starts before `setControl`.
  Step 5 left them as they are on purpose (a client that polls them before the
  loop is up gets OK and nothing happens); the new `SetPose` and `SetMode` return
  UNAVAILABLE in that case.
- `ResetImuPreintegration()` resets the preintegrator with
  `previous_state_`'s biases, which `ResetPose()` never clears
  (`Slam.cc:92-105`). After a Reset, the first window integrates with stale
  biases.
- `initScan` rebuilds the map's full point copy on every seed scan, only to
  log its size (`SlamPipeline.cc:220`).
- **Mode B (`imu_fusion: dead_reckoning`) diverges** on `full-house` and
  `full-house-fast`: they end 0.9 to 1.3 km from the start with the
  translation deskew off. With it on, the speed clamp fires about 250 times
  and the run still diverges. On `living_room_garden` mode B is fine. Also
  noted in AGENTS.md (IMU fusion mode).
  - Not investigated. A likely suspect [judgment]: its finite-difference
    velocity after a poor registration.
  - Mode B is not gated anywhere.
- **Seams of up to 137 mm** on `neighboorhood` with the test's 0.08 gate
  (scan 3574, about 171 s; scan 459). See Part A. The cause is not
  investigated.
  - With the default since 2026-12-08 (translation deskew, 0.05 gate) the
    largest of the 410 seams is 29.5 mm (median 0.10 mm). Where it is now was
    not looked at.
- Offline, `dense_cloud` translates the first scan after the seeds (and after
  a reset or a LiDAR-only scan) by the chord. The online run deskewed that
  scan by rotation only, so its pose is half a scan off for that one scan.
  A TUM row carries no per-scan mode, so this is accepted.
- The offline gyro bias is zero. The online estimate's run means are 3.7,
  4.7 and 5.8 mrad/s on `living_room_garden`, `full-house-fast` and
  `neighboorhood`. That is 0.2–0.3 mrad over a scan.
- `kMaxDeskewSpeed` (20 m/s) is an arbitrary bound. It never fired in mode A
  on any recording.
- The `neighboorhood` odometry pose (no loop closure) moves 1.6 m between
  off and on over the 214 m walk. There is no ground truth, so neither run
  is known to be better.
- Localization open items, collected on 2026-12-14 from the step results in
  `docs/localization_history.md` (the steps named below); none was
  investigated:
  - **Start-up transient** (Step 8): in the simulator the fifth tracked scan
    is 7.90 mm off with the sensor still, against a run p99 of 2.5 mm. The
    suspect is the IMU factor and the preintegration at the first tracked
    scans.
  - **`min_intensity` 50 makes the simulator start degenerate** (Step 8): the
    translation information is 0.0252 against the 0.03 gate. The simulator
    runs use `mslam_sim.jsonc` (`min_intensity` 0) for this reason. A sparse
    real start window could be refused the same way; the gate is set from
    Step 0b's real recordings only.
  - **Pose-graph mapping worse than odometry in the simulator** (Step 8):
    4.26 against 2.32 mm mean with `mslam_pose_graph.jsonc` and `mslam.jsonc`,
    but 0.75 against 0.67 mm with the simulator configs.
  - **A Lost pose usually cannot recover by itself** (Step 4e): outside the
    map the estimator keeps registering against a map it is not in, and the
    pose diverges (`full-house-fast` in the `full-house` map: 0.2 m at scan
    1000, 14 m at scan 1150). Back inside, the recover gates are never met, so
    the way back is a `SetPose`. The Lost and recover values are untuned.
  - **`GetMap` limit**: about 300,000 points in the readme and about 250k
    in `docs/engineering_notes.md`; not re-measured.

## Per-sensor confidence and pose covariance (plan, 2026-12-11)

**Status: Step 0 and Step 1 done (2026-12-14): the log and `bench_slam`, then
the `ISlamOutput` / gRPC part, the pose-graph adjoint and the viewer. Steps 2 to
5 are open.** Measurements in "Measured 2026-12-14" below; design in
`docs/arch.md`, "Confidence"; user guide in the readme, "Confidence". It covers
MSLAM-REQ-007.1 (compute a confidence) and 007.2 (expose it). Tags as in "Deskew": **[code]** read in the source,
**[computed]** derived, **[judgment]** opinion. Nothing here is measured yet.

### Where mslam is today [code]

- Nothing publishes a covariance or a confidence.
  - `Pose3D` is 6 numbers.
  - `GetStatus` reports the sensor link (streaming / idle / disconnected) and
    the age of the last scan and IMU sample: availability, not quality.
  - `GetCorrespondences` has a server handler, but nothing calls
    `SlamServer::updateCorrespondences`, so it never sends.
- Computed, but seen only offline (`bench_slam`, `--trajectory`):
  - `Slam::lastFit()`: final point-to-plane RMS and matched fraction;
  - `Slam::lastFirstRound()`: the first-round correction, i.e. the LiDAR
    innovation against the IMU prediction;
  - `Slam::registrationStats()`.
- `ImuPreintegrator::covariance()` (15×15) only whitens the factor. Then
  `kImuWeight` 0.003 multiplies the whitened residual (`ImuRegistration.cc`),
  so the IMU information is scaled by 0.003².

### Model

One scan's IMU-path problem (`ImuRegistration::Align`) has tangent dimension
n = 24: `[pose_j | v_j bg_j ba_j | v_i bg_i ba_i]`. Its cost has three
residual groups:

- **L, point-to-plane.** m_L ≈ 1000 residuals, unit weight. They touch only the
  6 pose columns. Row k of J is `−[n_kᵀ, (q_k × n_k)ᵀ]`.
- **I, preintegration.** 15 residuals, whitened by `chol(Σ_I⁻¹)` and multiplied
  by 0.003.
- **P, prior on `v_i, bg_i, ba_i`.** 9 residuals, also multiplied by 0.003.

Per group, at the final state (residuals already whitened and weighted as in
the cost):

```
H_s     = J_sᵀ J_s                     H = H_L + H_I + H_P   (24×24)
share_s = tr(H⁻¹ H_s)                  Σ_s share_s = 24      (state DOF each group determines)
χ²_s    = ‖r_s‖²,  ν_s = m_s − share_s Σ_s ν_s = m_L        (redundancy)
σ̂₀²     = χ²_tot / ν_tot                                     (variance factor of the scan)
ĉ_s     = (χ²_s / ν_s) / σ̂₀²                                 (consistency against the other groups)
P_pose  = σ̂₀² · [H⁻¹]_pose                                   6×6, [rho, omega], left increment
```

- `P_pose` is the pose block of `H⁻¹`: the marginal covariance. The inverse of
  the pose block of `H` would be the conditional one, which is too optimistic.
- **LiDAR localizability:** the eigenvalues and eigenvectors of the translation
  and the rotation 3×3 blocks of `H_L`, kept apart because metres and radians
  do not mix. Small eigenvalues mean unobservable directions, for example:
  - floor only: x, y and yaw;
  - a corridor along x: x.

Facts the design rests on [computed]:

- **The IMU groups have almost no redundancy per scan.**
  - `0 ⪯ H^-½ H_L H^-½ ⪯ I`, so `share_L ≤ rank(H_L) ≤ 6`.
  - Hence `ν_I + ν_P = 24 − share_I − share_P = share_L ≤ 6`.
  - So the consistency of the IMU groups is noise on a single scan: χ²/ν with
    ν = 6 has a relative standard deviation of √(2/6) ≈ 0.58. Only an
    accumulation over many scans says anything.
  - The LiDAR group's consistency is well determined (ν_L ≥ m_L − 6).
- **Only the ratio of the weights moves the estimate; the absolute scale sets
  the covariance.**
  - With unit-weight LiDAR residuals (an implied σ_L of 1 m), σ̂₀² ≈ RMS² of
    the final fit, so `P_pose ≈ RMS² · [H⁻¹]_pose`.
  - With the 13.2 mm final RMS of `living_room_garden`, `kImuWeight` 0.003
    corresponds to IMU sigmas about 4.4 times their white-noise model,
    relative to that LiDAR sigma (0.0132 / 0.003).
- **`P_pose` is a conditional covariance.** It is conditional on the previous
  pose, which is fixed in this problem, and on the map, which is treated as
  exact. It is the uncertainty of the scan-to-map step, not a global one. A
  global covariance needs a marginalisation prior carried from scan to scan
  (Step 5).
- **`P_pose` is optimistic.** Point residuals are correlated (shared map
  normals, a map built from the same sensor), so `H_L` is too large. The
  inflation this needs is to be measured (Step 3), not assumed.
- **The other two paths** (LiDAR-only and `dead_reckoning`) have only the L
  group, with n = 6: the same formulas with `H = H_L`.
- **Cost per scan:**
  - 21 multiply-adds per constraint to accumulate `H_L`, about 21k for 1000
    points;
  - one 24×24 factorisation;
  - two 3×3 eigen solves.

  That is microseconds, against about 1.6 ms per scan.

### Step 0: compute, report only (no pose may change)

- [x] A `RegistrationConfidence` struct
  (`include/mslam/slam/registration/RegistrationConfidence.hh`, math in
  `src/slam/registration/RegistrationConfidence.cc`):
  - a valid flag;
  - per group: residual count, χ², share, ν, ĉ;
  - σ̂₀² and `P_pose`;
  - the LiDAR translation and rotation information eigenvalues and
    eigenvectors, and the sensor-only σ per direction.
  - Done with sensor-centred reporting: the left increment turns about the map
    origin, so the printed σ and localizability are of the sensor itself
    (`P_s = B A P_pose Aᵀ Bᵀ`, `A = [[I, −[t]×], [0, I]]`, `B = diag(Rᵀ, Rᵀ)`);
    `pose_covariance` stays in `[rho, omega]`. H is built directly in the
    sensor-centred step, so it stays well conditioned 200 m from the origin.
    A degenerate H (LiDAR-only paths) is handled by an eigen decomposition:
    null directions (≤ 1e-12 of the largest eigenvalue) give `degenerate` and
    an infinite σ; the IMU path uses Cholesky (eigen fallback).
- [x] L group: `IcpWorkspace::informationAfter(delta)`, next to `fitAfter()`.
  It uses the same last-round constraints, moved by the same delta, so it
  describes exactly the fit `lastFit()` reports.
- [x] I and P groups: in `ImuRegistration::Align`, after the loop, build an
  `ImuPreintegrationFactor(preintegrator, kImuWeight)` and call its
  `residual()` and `jacobian()` at the final state.
  - The jacobian is written transposed (tangent-major).
  - The factor held in `Solver` is private; building a new one costs one copy
    of `PreintegratedImu`.
- [x] `Slam::lastConfidence()`, filled on all three paths. It is invalid when
  the last round found no constraints, as `lastFit()` is.
- [x] **Read-only:** nothing in the solve changes. The `bench_slam` poses must
  equal the current references to the last digit (`living_room_garden` with
  `mslam.jsonc` and with `mslam_pose_graph.jsonc`, odom and map), and the
  integration suites keep their bit-identity checks. Checked 2026-12-14
  against a baseline binary of the same toolchain: `bench_slam` poses (odom
  and map) at `--threads` 1 and 4, the self-localization pose and TUM file,
  the pose-graph TUM file and `--save-map` PLY byte for byte, and
  `register_scans` on `test/data/registration`.

### Step 1: expose

- [x] `mslam` log (`ConfidenceMonitor`, `include/mslam/slam/ConfidenceMonitor.hh`,
  owned by `SlamPipeline`): a startup info line saying what the number is,
  one debug line per registered scan, an info summary every 20 registered
  scans, an edge-triggered warning (since 2026-12-16 on the localizability,
  Step 1c; first on the LiDAR share below 5) and the run summary at exit
  (`src/main.cc`).
- [x] `bench_slam`:
  - a `confidence:` line: median and p90 of the `P_pose` σ along the worst
    translation and rotation axes (mm / mrad), the LiDAR share, ĉ_L, the
    smallest LiDAR translation eigenvalue, and how many scans have a LiDAR
    share below 5;
  - new `--trajectory` columns, appended at the end (`sigma_t_max_mm`,
    `sigma_r_max_mrad`, `lidar_share`, `imu_share`, `lidar_consistency`,
    `variance_factor`, `loc_t_min`). `dense_cloud`, `plot_imu_fusion.py` and
    `msim compare` all read the columns by name [code].
  - Done with `sigma0_mm` in place of `variance_factor` and `loc_r_min`
    added; the three readers were run on a new CSV.
- [x] `ISlamOutput::updateConfidence(const ScanConfidence &)`, with a default
  no-op like `updateGraphStatus`. It is called from `SlamPipeline` on the SLAM
  thread after `Update`.
  - Done as `updateConfidence(const ConfidenceStatus &)`: the latest scan and
    the last completed window (`ConfidenceStatus.hh`), and an empty status at
    a reset.
- [x] gRPC message `ScanConfidence`:
  - the stamp;
  - per sensor: share, consistency, localizability;
  - the 6×6 pose covariance, row-major, in `[rho, omega]` order of a left
    increment, with the frame named in the proto comment.

  It goes either in `SlamStatus` (the latest one, polled at 1 Hz, which shows
  one scan in 20) or in a new `StreamConfidence` stream (every scan); the owner
  decides. Regenerate only `slam_pb2*` in `client/`.
  - Decided 2026-12-14: `SlamStatus.confidence` (field 11) plus
    `SlamStatus.confidence_window` (12, the last window of 20 scans, so the
    1 Hz poll still sees the worst scans), absent until the first registered
    scan and after a reset. `ScanConfidence` also carries the localizability
    directions and the sensor-centred covariance.
- [x] Pose-graph mode: the covariance is computed in the odom frame. Publish it
  in the map frame, transformed by the adjoint of `T_map_odom`.
  (`leftIncrementAdjoint` / `transformPoseCovariance`, checked against a
  numerical perturbation.)
- [x] Optional: the Python viewer shows per-sensor bars and a covariance
  ellipsoid at the pose. (`client/confidence_status.py`,
  `client/confidence_panel.py`: the Confidence folder with an LED, the numbers,
  a "pose determined by" bar, the localizability, the last window and a 2 min
  plot, and a 3-sigma ellipsoid at the pose, x100 by default.)
- [x] Tests, on synthetic scenes (`test_registration_confidence`, 12 tests,
  0.25 s; and `SlamIntegration.EveryRegisteredScanHasAFiniteConfidence`, with
  the live loop and the 4-thread replay equal to the synchronous one bit for
  bit):
  - floor only: zero information in x, y and yaw. Corridor along x: zero in x
    only. Room: full rank.
  - `H_L` equals `JᵀJ` from central differences of the residuals, to 1e-6.
  - The shares sum to the tangent dimension, and the ν sum to the total
    redundancy.
  - Monte Carlo with independent Gaussian range noise on a synthetic plane
    scene: ĉ_L ≈ 1, and the sample covariance of the registered pose ≈
    `P_pose`. The noise is independent here, so no correlation inflation is
    expected.
  - Done with the noise along the surface normal: the sample variance is 0.82
    to 1.19 times the reported one per axis (150 trials), σ̂₀ 10.02 mm for
    10 mm. With range noise (along the ray) the floor's z came out at 0.44:
    a residual's variance is σ² cos² of the incidence, which differs per
    point, while σ̂₀² H⁻¹ assumes one variance. Real Mid360 data has that
    heteroscedasticity, so Step 3 has to cover it.
  - IMU path: `H_I` equals the numerical `JᵀJ` of `NumericalCostCentral`,
    which is already the factor's test reference.

### Measured 2026-12-14 (Step 0 and Step 1, log and bench_slam)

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
  planned; **the owner decides** whether to lower it or require persistence.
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
- Open: the number is optimistic and uncalibrated until Step 3; in mapping
  it is relative to the map built so far, so it says nothing about drift.

### Step 1b: named residual groups (done 2026-12-15)

- [x] The confidence works on a list of named groups (`GroupInformation`:
  name, J^T J, chi2, residual count; `confidence(groups, pose)`) instead of the
  fixed L / I / P members; the registrations supply `lidar`, `imu` and
  `imu_prior`. Per group also the **pose share** (the pose rows of
  diag(H⁻¹ H_s), summing to 6 over the groups) and the group's **own
  information** (translation and rotation eigenvalues with directions, sensor
  axes, absolute). A new sensor supplies its group only (`docs/arch.md`,
  "Adding a sensor"); the proto (`GroupConfidence`, the old
  `lidar_share` / `imu_share` / `lidar_consistency` fields reserved), the log
  and the viewer (one bar segment per group) take any name.
- [x] Equivalence with the fixed-group math of 4cd226f (`test/LegacyConfidence.hh`,
  `ConfidenceGroups.*MatchesTheFixedGroupImplementation`): about 1e-16 relative
  near the origin; 250 m out 4e-11 on the IMU path (centring on the
  information instead of the jacobian) and 8e-10 for a nearly singular
  corridor. `bench_slam --trajectory` on `living_room_garden`: every
  confidence column equal to 4cd226f's in every row at the printed precision;
  poses bit-identical. The median pose shares there: lidar 5.532, imu 0.468,
  imu_prior 0.000 (the prior moves the pose by almost nothing).

### Step 1c: review of PR #5 (done 2026-12-16)

- [x] The warning is keyed on the LiDAR localizability, not the LiDAR share
  (the owner's decision on the review's finding 5): it fires, edge-triggered,
  when at least 3 of the last 5 registered scans are below either gate of the
  localization start (`localization.init_min_translation_information` /
  `init_min_rotation_information`, 0.03 / 0.1 m² by default, read in every
  mode) or have no constraints, and clears when none of the last 5 is. The
  share stays in the log as information. `living_room_garden`: 11 weak scans
  (`mslam.jsonc`), against 89 scans with a LiDAR share below 5 before.
- [x] `ConfidenceWindow` per group (`GroupWindow`, field 21), the gates (22,
  23) and the weak count (24); 12, 13, 14 and 20 reserved. The viewer's LED
  uses the gates from the status.
- [x] Bounded `ConfidenceMonitor` (a ring of 20 samples, fixed run
  statistics, histogram medians in `mslam`'s exit line; `bench_slam` exact
  through its output), the server's immutable status snapshot,
  `GroupFrame::CentredAtPose`, one IMU factor object for the solver and the
  confidence, no confidence with a robust loss, golden values instead of the
  frozen legacy math, the viewer's LED red on invalid or degenerate scans in
  the window.

### Step 2: user-assigned confidence (opt-in; changes poses only when set)

- [ ] A config block (names open):

  ```jsonc
  "confidence": {
      "lidar": { "sigma": 0.0132 },     // m: scale of the reported covariance; prior mean of Step 4
      "imu":   { "sigma_scale": 4.4 }   // multiplies the preintegration sigmas (information / k²)
  }
  ```

  For the solve only the ratio σ_L / k matters, and it replaces `kImuWeight`
  (`kImuWeight = σ_L / k`).
- [ ] **Bit identity.** With the block absent, the solve uses the literal 0.003
  and unit LiDAR weight, with no arithmetic on them: `1 / (1 / 0.003)` need not
  equal 0.003. The poses then equal the references to the last digit.
- [ ] **Keep the LiDAR at unit weight in the solve.** LM damping need not be
  invariant to a global scale of the cost, so only the IMU weight changes, and
  σ_L only scales the reported covariance.
- [ ] `JsonConfig` rejects non-finite or non-positive values; add tests in
  `test_json_config`.

### Step 3: is the covariance honest? (simulator, macOS host)

- [ ] Record `two_rooms` in `msim` with `--range-noise` (and the IMU noise
  options), at 2 or 3 noise levels, plus ground truth (`--gt-log`). Run
  `bench_slam --trajectory` on each.
  - Compute the NEES of the scan-to-scan step,
    `e = se3Log(Δ_est⁻¹ Δ_gt)` with `Δ = T_{k−1}⁻¹ T_k`, against `P_pose`.
    Mean NEES / 6 is the inflation the correlated residuals need.
  - Mind the conventions: msim's `R = Rz Ry Rx`, and the 47.995 ms offset that
    `msim compare` applies.
  - The inflation should change little with the noise level if it is a
    correlation effect [judgment].
- [ ] A corridor scene (a long box in YAML). Along the corridor, check that:
  - the smallest LiDAR translation eigenvalue drops along its axis;
  - the LiDAR share falls toward 5 and the IMU share rises;
  - `P_pose` grows along the axis.
- [ ] Decide how to inflate: a fixed factor in the config, or a model of the
  correlation length (independent points per voxel) [judgment].
- **Acceptance** [judgment]:
  - mean NEES / 6 within [0.5, 2] after the chosen inflation on the noisy
    simulator runs;
  - the corridor is flagged by the localizability;
  - the poses are unchanged with the feature at its defaults.

### Step 4: adaptive weights (opt-in, research)

- [ ] Per group, put a Gamma prior on the precision factor w, with mean
  `w_user` and strength κ. The posterior mean is

  ```
  w = (κ + ν/2) / (κ / w_user + χ²/2)
  ```

  with χ² and ν accumulated over recent scans with a forgetting factor.
  - κ → ∞ keeps the user's value (today's behaviour). κ → 0 gives the
    variance-component estimate ν / χ².
  - Config: a `prior_strength` key per sensor. Absent means fixed.
- [ ] **Causal:** the weight of scan k comes from scans before k. Each scan is
  still one solve, deterministic, and identical live and in replay.
- [ ] Only the ratio w_I / w_L enters the solve. Because ν_I + ν_P ≤ 6 per
  scan, give the IMU groups a forgetting horizon of hundreds of scans.
- [ ] Measure on the recordings, `full-house-fast` included (first-round
  correction, final RMS, the return of `living_room_garden` to its start), and
  against `msim` ground truth.

### Step 5: later, out of this plan's scope

- Directional LiDAR weights (one per eigen-direction of `H_L`) for degenerate
  scenes.
- A window of N ≥ 3 states with a marginalisation prior. The covariance then
  carries from scan to scan: a global uncertainty, and an innovation
  covariance `S` for a χ² test of the first-round correction.
- Marginal covariances from the pose graph (blocks of the sparse `H⁻¹` of
  `PoseGraphOptimizer`) for the map-frame pose.
- New sensors (wheel odometry, GNSS) as new groups with the same per-group
  report.

### Risks

- Until Step 3, the covariance is optimistic and must not be presented as
  calibrated: the point residuals are correlated and the map is treated as
  exact.
- The covariance is in the `[rho, omega]` tangent of a left increment, while
  `Pose3D` carries Euler angles. A σ in roll / pitch / yaw needs the Jacobian
  of the Euler map, which is singular at ±90° pitch.
- Some scans have only the L group: the first scan after the seeds or after a
  reset, and every LiDAR-only scan.
- A wrong data association gives a confident but wrong `H_L`. Only ĉ_L, or an
  innovation test (Step 5), can show it.

### Open questions for the owner

- Should the confidence be a status field or a stream?
- Config key names. Is σ_L a configured value, or always estimated (σ̂₀)?
- Should the covariance also be published for the Euler parametrisation?

## LiDAR–IMU extrinsics (Mid360) (noted 2026-12-14)

**Status (2026-12-20): model, config key, TUM header line done; recordings,
precedence, `dense_cloud` warning, simulator and time offset not started.**
Model the transform `T_lidar_imu` between the Mid360's IMU and its LiDAR frame,
and capture it in the system: config, recordings, outputs and simulator. Tags
as in "Per-sensor confidence".

### Done (2026-12-20) [code]

- Optional top-level config key `imu_extrinsic` (`translation` m, `rotation`
  roll/pitch/yaw rad, `R = Rx*Ry*Rz`; the IMU's pose in the LiDAR frame;
  `ImuExtrinsic` in `IConfig.hh`, parsed in `JsonConfig.cc`, unknown keys and
  bad values refused, a translation component above 10 m refused as a likely
  millimetre value). Readme "IMU extrinsic".
- `ImuToLidar` (`include/mslam/slam/ImuExtrinsic.hh`): converts each sample at
  ingestion (`SlamPipeline::pushImu`, `DenseCloudBuilder::pushImu`; reset with
  the pipeline). The state stays in the LiDAR frame (the first option under
  "Model" below), so nothing downstream changed.
- `# imu extrinsic = ...` line in the TUM header when set.
- Absent key: samples untouched; `bench_slam` poses and `--tum` files
  byte-identical to the binary before the change (`mslam.jsonc` and
  `mslam_pose_graph.jsonc` on `living_room_garden`). A zero block gives the same
  poses as no block.
- Tests: `test_imu_extrinsic` (9: zero extrinsic, rotation, centripetal,
  tangential, a rigid motion with rotation and offset to 1e-3 m/s^2, reset,
  gaps, bad input, the factory),
  `SlamPipelineImuExtrinsic.ConvertsEverySampleAsImuToLidarDoes` (also fails if
  the pipeline's reset does not reset the converter), config, print, TUM header
  and `DenseCloudParameters` cases.
- Set in `config/mslam.jsonc` and `deployment/config/mslam.jsonc` (the live
  Mid-360 configs). Not in the `test/integration/` configs: the simulator ones
  would add a lever arm the simulator does not have, and the Mid-360 ones keep
  the references in AGENTS.md (the measured gain is small, below).

### Where mslam is today [code]

- The IMU frame is taken to be the LiDAR frame: identity rotation, no lever
  arm and no time offset (`docs/arch.md` "Frames" and "Deskew",
  `docs/study_manual.md` 3.1). The following assume it:
  - the preintegration factor and dead reckoning;
  - the gravity alignment at start (roll and pitch from one accel sample);
  - the online deskew (rotation and translation);
  - `dense_cloud`'s offline deskew.
- Nothing holds an extrinsic:
  - msensor's `Header` has only `timestamp` and `sequence_number`;
  - a `.pbscan` holds only scans and IMU samples (`RecordingEntry`);
  - the mslam config has no key for it;
  - msensor never calls the Livox install attitude
    (`SetLivoxLidarInstallAttitude`);
  - msim emulates the same identity (`simulator/readme.md`).
- The unmodelled lever arm is one of the errors `kImuWeight` (0.003) absorbs
  (the comment above it in `ImuRegistration.cc`; AGENTS.md "Preintegration
  covariance").

### Model

- Choose the frame of the state [judgment]:
  - Keep the LiDAR as the body frame and move the IMU measurements into it.
    Every output, map and TUM file stays in the frame it is in today.
  - Or estimate in the IMU frame, as FAST-LIO does, and move the points.
- With a lever arm `r` (the IMU's position in the LiDAR frame), the specific
  force at the LiDAR origin is the measured one MINUS `ω̇ × r + ω × (ω × r)`
  (`p_I = p_L + R r`, so `a_I = a_L + R (ω̇ × r + ω × (ω × r))`; this line said
  "plus" until 2026-12-20, and the wrong-sign control below confirms minus).
  - `ω̇` has to come from differentiating the gyro, which is noisy.
    `ImuToLidar` uses the backward difference, which is the derivative over the
    interval `Slam::Predict` holds the sample for; over a preintegration window
    the term telescopes to the change of `ω × r`, so the noise does not
    accumulate. Measured at rest it adds 0.02 to 0.03 m/s² RMS per sample.
  - The rotation part only rotates the gyro and the accel.
- Deskew:
  - the rotation part conjugates the gyro increment by `R_lidar_imu`;
  - the translation part needs the LiDAR origin's velocity. That is the state
    velocity if the state is in the LiDAR frame, else `v + ω × r`.
- Optional: a LiDAR–IMU time offset, which also shifts the scan/IMU pairing
  (`ImuScanSynchronizer`).
- Absent or identity must give bit-identical poses: check `bench_slam` against
  the current references and the integration suites.

### Capture it in the system

- **Config:** an optional extrinsic block in the mslam config (rotation and
  translation, perhaps a time offset). Absent means identity. Reject bad
  values at startup (REQ-008).
- **Recordings and protocol:** carry the extrinsic with the data, so a
  `.pbscan` replays with the values it was recorded with. For example, a
  sensor-description message in msensor:
  - the sensor server serves it;
  - `remote_recorder` writes it at the head of the recording;
  - `playback_publisher` and msim serve it back.
  - Old recordings have none, so they mean identity.
- **Precedence:** decide whether the config or the recording wins, and warn on
  a mismatch.
- **Outputs:**
  - a line in the TUM header (`TumExportInfo`, `tumHeaderLines()`);
  - a `dense_cloud` warning on a mismatch, as it does for the deskew mode.
- **Simulator:** a non-identity extrinsic option in msim. That gives a known
  truth to test against.

### Values and calibration

- Livox gives the IMU's position in the point-cloud frame in the Mid-360 user
  manual: (11.0, 23.29, -44.12) mm, rotation identity [from memory; the same
  offset, negated as the LiDAR's position in the IMU frame, is in FAST-LIO's
  `config/mid360.yaml` (`extrinsic_T: [-0.011, -0.02329, 0.04412]`, checked
  2026-12-19); the manual itself not read]. The sensor stream does not carry
  it and there is no per-unit calibration.
- Size of the effect at `|r|` = 5 cm [computed]: the centripetal term is
  0.05 m/s² at 1 rad/s and 0.2 m/s² at 2 rad/s. That is large against the
  2 mm/s² accel bias the estimator finds on `living_room_garden`.
- Optional: estimate or check it from a recording, by an offline calibration
  or by refining it online. Validate it in the simulator first.

### Measured (2026-12-19 / 2026-12-20) [measured]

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

### Still open

- Carry the extrinsic with recordings and the sensor protocol, the precedence
  rule, the `dense_cloud` mismatch warning (see "Capture it in the system").
- msim with a non-identity extrinsic: a ground truth for the modelled and
  unmodelled cases (the only checks so far are synthetic unit tests and the
  real recordings above, which have no ground truth).
- LiDAR–IMU time offset.
- Online estimation or an offline calibration check of `r`.

## Cameras: simulator, recordings and viewer (plan, 2026-12-22)

Goal: msim renders a camera and serves it with the msensor protocol, a
`.pbscan` can hold the images next to the scans and the IMU, and the Python
viewer shows them. **Out of scope: any use of images by the estimator.** The
poses of every existing recording must stay equal to the last digit.

One step at a time, in this order.

### What is there today [code]

- msensor has the whole live path: `ICamera`, `CameraService.getCameraFrame`
  (`proto/camera.proto`), an OpenCV and a simulated driver. The service always
  answers MJPEG (JPEG quality 85 unless configured), whatever the enum allows;
  its queue is 1 frame by default and 8 at most
  (`grpc/camera_service.cc`, `kCameraQueueLimits`).
- `RecordingEntry` (`proto/recording.proto`) holds a scan or an IMU sample, no
  image. Its readers skip an entry of a kind they do not know
  (`recording_driver.cc`, the `default:` of the entry switch), so a new kind
  does not break older binaries.
- `CameraStreamReply` carries no intrinsics and no mounting pose.
- mslam has no camera code. `"camera"` in the configs is read by nothing.
- msim serves LiDAR and IMU and records both (`serve --record x.pbscan`).
  MuJoCo renders the `fab` scene in 1.5 ms per 640x480 frame (Mac, measured
  2026-12-22), so a camera fits in real time.

### Step 1: colour the `fab` scene (done 2026-12-22)

- [x] `color`, `colors`, `faces` and `floor_image` in the scene format
  (`simulator/src/msim/scene.py`). For drawing only: the ray casters and the
  intensity never read them. A scene without them gives the same MJCF.
- [x] `scenes/fab.yaml`: images projected from `fab.ply` on the faces the scan
  saw, its measured colours elsewhere. No people in the images.
- [x] Tests for the new keys. The `fab_loop` recording and its ground truth are
  byte-identical with and without the colours [measured].

### Step 2: a camera in msim (done 2026-12-22)

- [x] Camera model: pinhole, mounted on the sensor with a fixed offset and
  attitude; size, vertical field of view and rate configurable, off by default.
  Rendered from the pose at the frame's own time, on the same clock as the
  LiDAR and the IMU. Without it, a run is byte-identical to today.
- [x] `CameraService` in `streams.py`, with the behaviour of the real one: MJPEG,
  queue 1 / cap 8, at most 8 clients, UNAVAILABLE when the camera is off.
- [x] `msim check` also reports the camera's rate, sizes and sequence gaps.
- [x] Tests: a known scene seen from a known pose lands on the right pixels; the
  stream end to end; the same run twice gives the same images.
- Limits to document: no lens distortion, rolling shutter, motion blur or
  exposure, so it checks geometry, timing and plumbing, not robustness.
- Measured (Mac, `fab_loop`): 2.3 ms to render and 1.4 ms to encode a 640x480
  frame; 701 frames at 10.00 Hz, no gaps. Scans, IMU and ground truth are
  byte-identical with the camera off and on. Box edges land within 0.15 px of
  the documented intrinsics.
- Not checked: Linux (`MUJOCO_GL` egl / osmesa).

### Step 3: camera frames in `.pbscan` (done 2026-12-22, msensor PR #1 merged 2026-12-23)

- [x] msensor: `CameraStreamReply camera = 3;` in `RecordingEntry`. It is a wire
  format change in another repository, so mslam needs msensor `bfba2a3` or
  later.
- [x] msim: `serve --record` writes the frames when the camera is on.
- [x] Check: `bench_slam` on a recording with frames gives the pose of the same
  run without them, also with a binary built before the change.
- [x] msensor tools, needed to replay and to record real cameras:
  `playback_publisher` serves the recorded frames, `BusRecorder` and
  `remote_recorder` record them, `scan_checker` counts them.
  On a real sensor it is opt-in (`recording.camera`, `remote_recorder
  --camera`), because the files grow.
- Measured: `fab_loop` with frames is 197.0 MB against 182.7 MB (12 MB/min for
  640x480 at 10 Hz), and minus its 701 frames it is byte-identical to the one
  without. `bench_slam` built before and after the change gives the same pose
  to the last digit on both; `living_room_garden` equals its reference. Playback
  to `remote_recorder --camera`: every received entry byte-identical, 0 lost.
- Since msensor `24dbd8b` (2026-12-23) `OpenCvCamera` stamps frames on the
  host's wall clock [code]; before, it used the steady clock. A Mid360 follows
  that clock only when the host is its PTP master, so image and scan stamps are
  comparable only then. Not checked on hardware here; to check before an
  algorithm uses the images.
- Open: two servers can listen on the same port without an error, because gRPC
  sets `SO_REUSEPORT` (seen with msim). `grpc.so_reuseport` 0 would refuse the
  second one.
- mslam's unit tests pass, and its integration tests with msensor `bfba2a3`.
- Not checked: real hardware.

### Step 4: camera image in the Python viewer (done 2026-12-22)

- [x] `client/`: read `getCameraFrame` from the sensor server directly
  (`--camera host:port`), in its own thread, newest frame only, with the
  reconnection and the state LED of the other streams. No change to
  `slam.proto` or to `SlamServer`.
- [x] Show the image in the side panel, with its age and rate; nothing appears
  without `--camera`.
- [x] Tests with a fake camera server; a run against msim.
- Not covered: with `"remote_scanner": "local"` there is no sensor server to
  read from. That needs a relay in `SlamServer`.
- Measured: msim, live `mslam` (`mslam_sim.jsonc`) and the viewer together on
  `fab_loop`: camera 10.0 Hz, age at most 0.1 s, all 1459 scans registered,
  position error mean 5.5 mm, max 28.3 mm, final 11.5 mm. The viewer uses about
  7 % of a core with the camera, 1 % without (M3 Pro, no SLAM server).
- Not checked: a throttled browser, the viewer's Docker image, a real camera.

### Step 5: camera relay in SlamServer (done 2026-12-23)

- [x] `"camera": true` with a remote sensor server: `CameraRelay` forwards its
  frames on the SLAM server's port and `GetStatus.camera` reports the feed; the
  viewer needs only the SLAM server (readme, "Sensor link status").
- [x] Tests with a fake sensor server (`test/test_camera_relay.cc`).
- Open: an on-board camera with `"remote_scanner": "local"` (mslam drives only
  the Mid360 there, and links no camera driver).
- Measured (`fab_loop` with frames, playback at 2x into a live `mslam`): the TUM
  trajectory is bit-identical to the synchronous replay with the camera off, on,
  on with one viewer, and on with clients that connect and disconnect 2599 times
  plus two that never read; 701 of 701 frames relayed, byte-identical.
- Open, older than the relay: msensor's clients (LiDAR, IMU and camera) leave
  gRPC's reconnect backoff at its default, up to 2 min [code]. With the sensor
  server away for 25 s the LiDAR came back after 1 to 5 s, but after 15 to 19 s
  in 2 of 12 runs before this change and 3 of 12 with it. To fix in msensor.
- The viewer's Docker image crashed at start since the viewer shows images:
  `opencv-python` needs `libxcb`, which the slim image lacks. Fixed with
  `opencv-python-headless`; checked with the image against a live `mslam`.
- Not checked: a real camera, the `pi5` preset.

### Later, not in this plan

- Intrinsics and the camera's mounting pose: where they live (protocol,
  recording or config). Same question as for the IMU extrinsic ("Capture it in
  the system"). Needed before any algorithm uses the images, and to draw the
  image in the 3D view at the sensor's pose.
- Camera loop closure: the camera proposes a candidate and a relative pose, the
  LiDAR verification of `LoopCloser` accepts it. First with AprilTags on the
  columns, then with image features.
- Moving people and vehicles in msim (time-aware ray caster).
- `fab` with `config/mslam.jsonc`: the height bounces. Suspect [judgment, not
  verified]: `min_intensity` 5 drops the floor (about 4 at the grazing angle
  the Mid360 sees it from 1.2 m) and the scene has no roof.
