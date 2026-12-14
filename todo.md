# TODO

- Map saving (dense and sparse). Dense, offline: `dense_cloud` (readme, "Dense
  point cloud from a trajectory").
- [x] Trajectory saving for offline dense reconstruction (2026-12-07:
  `bench_slam --tum`, `mslam -t`; see "Trajectory export" below)
- [ ] Per-sensor confidence and pose covariance (REQ-007.1 / 007.2): plan in
  "Per-sensor confidence and pose covariance" below, not started.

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
    in AGENTS.md; not re-measured.

## Per-sensor confidence and pose covariance (plan, 2026-12-11)

**Status: not started.** It covers MSLAM-REQ-007.1 (compute a confidence) and
007.2 (expose it). Tags as in "Deskew": **[code]** read in the source,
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

- [ ] A `RegistrationConfidence` struct:
  - a valid flag;
  - per group: residual count, χ², share, ν, ĉ;
  - σ̂₀² and `P_pose`;
  - the LiDAR translation and rotation information eigenvalues and
    eigenvectors, and the sensor-only σ per direction.
- [ ] L group: `IcpWorkspace::informationAfter(delta)`, next to `fitAfter()`.
  It uses the same last-round constraints, moved by the same delta, so it
  describes exactly the fit `lastFit()` reports.
- [ ] I and P groups: in `ImuRegistration::Align`, after the loop, build an
  `ImuPreintegrationFactor(preintegrator, kImuWeight)` and call its
  `residual()` and `jacobian()` at the final state.
  - The jacobian is written transposed (tangent-major).
  - The factor held in `Solver` is private; building a new one costs one copy
    of `PreintegratedImu`.
- [ ] `Slam::lastConfidence()`, filled on all three paths. It is invalid when
  the last round found no constraints, as `lastFit()` is.
- [ ] **Read-only:** nothing in the solve changes. The `bench_slam` poses must
  equal the current references to the last digit (`living_room_garden` with
  `mslam.jsonc` and with `mslam_pose_graph.jsonc`, odom and map), and the
  integration suites keep their bit-identity checks.

### Step 1: expose

- [ ] `bench_slam`:
  - a `confidence:` line: median and p90 of the `P_pose` σ along the worst
    translation and rotation axes (mm / mrad), the LiDAR share, ĉ_L, the
    smallest LiDAR translation eigenvalue, and how many scans have a LiDAR
    share below 5;
  - new `--trajectory` columns, appended at the end (`sigma_t_max_mm`,
    `sigma_r_max_mrad`, `lidar_share`, `imu_share`, `lidar_consistency`,
    `variance_factor`, `loc_t_min`). `dense_cloud`, `plot_imu_fusion.py` and
    `msim compare` all read the columns by name [code].
- [ ] `ISlamOutput::updateConfidence(const ScanConfidence &)`, with a default
  no-op like `updateGraphStatus`. It is called from `SlamPipeline` on the SLAM
  thread after `Update`.
- [ ] gRPC message `ScanConfidence`:
  - the stamp;
  - per sensor: share, consistency, localizability;
  - the 6×6 pose covariance, row-major, in `[rho, omega]` order of a left
    increment, with the frame named in the proto comment.

  It goes either in `SlamStatus` (the latest one, polled at 1 Hz, which shows
  one scan in 20) or in a new `StreamConfidence` stream (every scan); the owner
  decides. Regenerate only `slam_pb2*` in `client/`.
- [ ] Pose-graph mode: the covariance is computed in the odom frame. Publish it
  in the map frame, transformed by the adjoint of `T_map_odom`.
- [ ] Optional: the Python viewer shows per-sensor bars and a covariance
  ellipsoid at the pose.
- [ ] Tests, on synthetic scenes (`test/SyntheticScene.hh`):
  - floor only: zero information in x, y and yaw. Corridor along x: zero in x
    only. Room: full rank.
  - `H_L` equals `JᵀJ` from central differences of the residuals, to 1e-6.
  - The shares sum to the tangent dimension, and the ν sum to the total
    redundancy.
  - Monte Carlo with independent Gaussian range noise on a synthetic plane
    scene: ĉ_L ≈ 1, and the sample covariance of the registered pose ≈
    `P_pose`. The noise is independent here, so no correlation inflation is
    expected.
  - IMU path: `H_I` equals the numerical `JᵀJ` of `NumericalCostCentral`,
    which is already the factor's test reference.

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
