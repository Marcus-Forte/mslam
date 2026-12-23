# mslam study manual

An onboarding guide to the theory behind mslam and to where each part lives in
the code. Written on 2026-12-11 from the code at commit `8ebe4e4` and corrected
on 2026-12-23. Figures are the 2026-12-08 references unless marked otherwise.
`AGENTS.md` is updated with every change and stays authoritative; this file is
not, so check a figure there before relying on it.

## 1. What mslam is

A LiDAR-inertial SLAM system in C++20 for the Livox Mid360, which is a LiDAR
with a built-in 6-axis IMU.

- **Front end (odometry), once per scan:**
  1. Pair the IMU samples with the scan by timestamp.
  2. Integrate the IMU forward and preintegrate it.
  3. Deskew the scan.
  4. Downsample it.
  5. Register it against a local voxel map. The point-to-plane ICP terms and
     an IMU preintegration factor are solved together in one
     Levenberg–Marquardt (LM) problem over pose, velocity, gyro bias and accel
     bias.
  6. Insert the scan into the map and publish.
- **Back end (optional, `slam.strategy: pose_graph`):** keyframes, loop
  closures checked by ICP, and a sparse pose-graph optimizer. Its correction
  `T_map_odom` is applied to the outputs only and never fed back into the
  odometry.
- **Localization (optional, `slam.mode: localization`):** the same front end
  against a frozen map made earlier; see section 15.
- **I/O:** a gRPC server (pose, scans, map and keyframe streams,
  Start/Stop/Reset, status), a Python live viewer, a TypeScript PLY viewer,
  offline tools and a MuJoCo simulator.

Related systems (similar ideas, not shared code): the map follows KISS-ICP (the
paper is `docs/inspirations/2209.15397v2.pdf`). The tight LiDAR–IMU coupling
resembles FAST-LIO2 and LIO-SAM. Unlike them, each scan is solved as a small
two-state least-squares problem, not with an iterated EKF or a full factor
graph.

| Quantity | Value |
|---|---|
| Mid360 scan | 9600 points at 200,000 pts/s, so 48 ms per scan and 5 µs per point |
| IMU | about 200 Hz; accel in g (scaled by `imu_acceleration_scale` 9.80665), gyro in rad/s |
| Points per scan after filtering | about 1000 (integration config) |
| Requirement REQ-005 | at most 48 ms per scan |
| Measured | `living_room_garden`, 1129 scans, 1 thread: 1759 ms total, about 1.6 ms per scan |

## 2. Repository map

```
src/main.cc               live binary: config, sensors, gRPC server, runner, signals, exports
src/slam/                 estimator, pipeline, live loop, preprocessing, deskew, preintegration,
                          gRPC server, files and trajectories
src/slam/registration/    the two scan-to-map registrations, their workspace, the trust numbers
src/slam/posegraph/       keyframes, loop closure, optimizer, back end
src/slam/localization/    initial alignment and the localization state machine
src/map/                  the voxel hash map and the frozen localization map
src/config/               JSON configuration and its validation
src/utils/                threads (oneTBB), timing
include/mslam/...         headers, same folders; much of the math is inline here: SE3.hh, SO3.hh,
                          SE3Manifold.hh, PointDistance.hh, DeskewMath.hh
src/register_scans.cc     offline whole-cloud registration
src/dense_cloud.cc        offline dense cloud from recording + trajectory
grpc/slam.proto           the SLAM service
test/                     GTest units, bench_slam.cc, bench_threads.py, integration/, data/ (LFS)
third_party/moptim        in-house nonlinear least-squares library (manifolds, costs, LM)
third_party/msensor       in-house drivers, gRPC sensor services, .pbscan recording/replay
third_party/robin-map     hash map
client/ viewer/ simulator/  Python viewer (viser), TS PLY viewer, MuJoCo simulator (msim)
docs/arch.md              architecture; readme.md: user guide; AGENTS.md: rules and references;
                          docs/engineering_notes.md: the detail behind them; backlog.md: open work
```

Runtime layering (strict; each layer only knows the one below):

```
SlamServer (gRPC, ISlamOutput) <---publishes--- SlamPipeline <---feeds--- SlamRunner (live loop)
                                                     |                         ^
                                                     v                         | ISlamControl
                                                   Slam (estimator, no I/O)    | (Start/Stop/Reset)
                                                     |                         |
                                                   IMap (VoxelHashMap)     SlamServer
```

`bench_slam` and the integration tests drive `SlamPipeline` directly, so
offline and live runs execute the same code.

## 3. Mathematical foundations

### 3.1 Frames

- **Sensor frame.** The LiDAR's. Without `imu_extrinsic` in the config the IMU
  frame is taken to be the same. With it, each IMU sample is converted on arrival
  to what an IMU at the LiDAR origin would have measured (`ImuToLidar`), so
  everything after that point works in the LiDAR frame. A LiDAR–IMU time offset
  is not modelled.
- **Odom frame.** The frame of the drifting odometry. Its origin is the sensor
  at start. Roll and pitch come from gravity; yaw is 0.
- **Map frame.** The odom frame corrected by the pose graph:
  `p_map = T_map_odom · p_odom`.
- Gravity is `g = (0, 0, −9.80665)`.

### 3.2 Rotation representations in the code

| Where | Representation |
|---|---|
| `SlamState` (public pose, `Pose3D`) | Euler `(rx, ry, rz)`, `R = Rx(rx)·Ry(ry)·Rz(rz)`; extraction `rx = atan2(−R12, R22)`, `ry = asin(R02)`, `rz = atan2(−R01, R00)`. Singular at `ry = ±90°`. |
| Optimizer | 3×3 matrix (`SE3Manifold` storage `[R \| t]`, 12 doubles, column-major) |
| TUM export, `PoseQuat` | unit quaternion |
| IMU code | `Exp`/`Log` on SO(3) |

### 3.3 Lie groups

The SO(3) maps, with `W = [ω]×` and `θ = |ω|`:

```
Exp(ω) = I + (sin θ/θ) W + ((1 − cos θ)/θ²) W²
Log(R) = the axis-angle vector of R
```

On SE(3) the tangent vector is `ξ = [ρ, ω]`, **translation first** (`SE3.hh`):

```
Exp(ξ) = [ Exp(ω) | V ρ ],    V = I + ((1−cos θ)/θ²) W + ((θ − sin θ)/θ³) W²
```

**The step convention used everywhere is the left increment:**
`T ← Exp(δ) · T` (`SE3Manifold::plus`, and the pose-graph optimizer). For a
transformed point `q = T p`, a step moves it by `δq ≈ ρ + ω × q`. Every
Jacobian must be taken with respect to this left step at zero. A
right-increment Jacobian (`T ← T Exp(δ)`) compiles, runs and gives wrong
results silently.

Other tools that appear in the code:
- the **right Jacobian** `Jr(φ)`, in the preintegration;
- the **inverse left Jacobian** `Jl⁻¹(ξ)` of SE(3) (Barfoot, eq. 7.86), in the
  pose graph;
- the **adjoint** in `[ρ, ω]` order: `Ad(T) = [[R, [t]×R], [0, R]]`.

### 3.4 Nonlinear least squares on manifolds

Every estimator in mslam minimises a cost of the form `Σ‖Wₖ rₖ(x)‖²`:

- **Gauss–Newton:** `(JᵀJ) δ = −Jᵀr`.
- **LM:** `(JᵀJ + λD) δ = −Jᵀr`. If the cost drops, accept the step and
  decrease λ; otherwise reject it and increase λ.
- **On a manifold:** the state is updated with `x ← x ⊞ δ` (the manifold's
  `plus`), and `J` is the derivative with respect to `δ` at 0.
- **Whitening:** `W = L` with `LᵀL = Σ⁻¹`, i.e. the square root of the
  information matrix.
- **Robust loss (pose graph only):** Huber on the Mahalanobis norm
  `e = √(rᵀΩr)` with threshold `k = 1.345`, solved by iteratively reweighted
  least squares with weight `min(1, k/e)`.

Adding one cost term per sensor to the same problem is Bayesian fusion: with
independent Gaussian errors, the negative log of the posterior is the sum of
the sensors' whitened squared residuals. Linearised at the solution, each
sensor contributes an information matrix `H_s = J_sᵀ Σ_s⁻¹ J_s`, the
information adds (`H = Σ H_s`), and the posterior covariance is about `H⁻¹`.
mslam's trust numbers are the LiDAR's part of this, `H_L⁻¹`, reduced to two
standard deviations (`docs/arch.md`, "Trust in the pose").

`moptim` is the in-house solver. mslam uses these concepts from it:
- `IManifold` (`plus`), `EuclideanManifold`, `ProductManifold`;
- `AnalyticalCost<Model>`: per element, the model supplies a residual and a
  **transposed** Jacobian (tangent-major);
- `FusedCost`: several costs evaluated in one dispatch;
- `LevenbergMarquardt` (`addCost`, `optimize(x)`);
- `ExecutionContext` (threads, used only for large costs);
- "speculative linear systems": a speedup that does not change the result by a
  single bit.

### 3.5 Surface normals by PCA

Take the 5 nearest map neighbours of a map point and form their covariance
`C = (1/k) Σ (p − μ)(p − μ)ᵀ`. The normal is the eigenvector of the smallest
eigenvalue (`NormalEstimator::fromNeighbors()`). There is **no planarity check** on the eigenvalue
ratio.

## 4. Sensor data model (msensor)

- **Scan.**
  - `header.timestamp` is the time of the **first** point, in integer ns.
  - Points are `(x, y, z, intensity)` in the sensor frame. **Points carry no
    timestamps**: point `i` is taken to be at `t0 + i/points_per_second`.
  - A beam with no return is written as `(0, 0, 0)` with intensity 0 and kept,
    so that the index-to-time mapping holds.
  - The driver assembles a scan from packets (`accumulate_scan_count`). A lost
    packet makes the later points' times wrong; `bench_slam` prints a
    `scan timing:` audit for this.
- **Mid360 scan pattern.** Non-repetitive: 4 beams, about 181 rev/s in azimuth,
  and an elevation that nods between −7° and 52° with a period of about 102 ms
  that is not locked to the scans. Each 48 ms scan therefore covers about half
  a nod, so a point's time is tied to its elevation. Motion distortion
  consequently shows up as a pose error that alternates from scan to scan, not
  as a steady lag.
- **Recordings.** `.pbscan` files hold a protobuf stream of scans and IMU
  samples. Seven Mid360 recordings are in `test/data/` (Git LFS).
  `living_room_garden` is the correctness gate: it returns to its start, so the
  final position must be within 0.1 m of the origin.
- **Tools.** `playback_publisher` serves a recording over the sensor gRPC
  protocol; `remote_recorder` records one; the simulator `msim` serves the same
  protocol.

## 5. One scan through the pipeline

The entry point is `SlamPipeline::processSyncedScan`
(`src/slam/SlamPipeline.cc`):

```
1. sync_.take(scan, window)        ImuScanSynchronizer: IMU samples with t ≤ t_end (+ a split sample)
2. for each sample: Slam::Predict  dead reckoning of state_ + ImuPreintegrator::integrate; publish pose
3. processScan:
   a. first 10 scans → initScan    seed the map at the identity pose (range filter only)
   b. PoseGraphPublisher::applyLatestResult   pick up T_map_odom, re-send map if it changed
   c. makeDeskewMotion             gyro bias, R^T v at t_end, "translate" flag, from slam_.state()
   d. Preprocessor::process        select raw points → deskew → voxel filter (+ intensity)
   e. Slam::Update                 registration (IMU path / dead-reckoning mode / LiDAR-only)
   f. transform scan by T_odom_scan; PoseGraphBackend::onScan (keyframe mini maps)
   g. recordScan                   ScanRecord for the TUM export
   h. map_->addScan, prune; publish transformed scan + map increment (map frame if corrected)
```

Measured time per stage, `living_room_garden`, 1 thread, translation deskew
(minimum of 3 runs):

| Stage | ms | Notes |
|---|---|---|
| total | 1759 | |
| preprocess | 315 | deskew 218, filter 96.5 |
| register | 1342 | search 466, **normals 688**, assembly 9.5, solve 155, other 20.8 |
| map insert | 13.8 | |
| predict | 12.7 | |

At 4 threads the total falls to 970 ms. The pose is identical bit for bit at
every thread count.

## 6. Time convention and synchronisation (`docs/arch.md`, "Time convention")

- A scan covers `[t0, t_end]`, with `t_end = t0 + (N−1)/pps`. **A scan is
  registered at `t_end`**, its last point.
- **IMU samples belong to a scan by timestamp, never by arrival.** A scan takes
  the samples with `t ≤ t_end` that no earlier scan used.
- If `t_end` falls between two samples, the synchroniser emits a copy of the
  later sample re-stamped to `t_end`. It is integrated over `[t_last, t_end]`;
  the real sample later covers `[t_end, t_sample]`. Every IMU interval is
  integrated exactly once.
- The IMU clock in `Slam` keeps running across scans. It is re-seeded only:
  - at start-up;
  - after a backwards step or a gap of more than 1 s;
  - after the seed scans;
  - after a LiDAR-only registration.
- In the live loop, `SlamRunner` holds a scan until the IMU covers `t_end`, for
  at most 50 ms. Scans are never reordered.
- Why this matters: before these rules were in place, the mean first-round
  correction (§12) on `living_room_garden` was 12.8 mm / 1.60 mrad.
- Integration holds differ: `Predict` and the preintegrator hold each sample
  **backward** over its interval, while the deskew holds it **forward**. This
  is an open point (`backlog.md`, "Gyro hold convention").

## 7. IMU prediction (`Slam::Predict`)

```
gravity alignment (first valid sample): roll = atan2(f_y, hypot(f_x, f_z)), pitch = atan2(−f_x, f_z), yaw = 0, v = 0
a_w = R · (s·f̃) + g − R · b_a                 (f̃ raw specific force, s = 9.80665)
p  += v dt + ½ a_w dt²
v  += a_w dt
R   = R · Exp((ω̃ − b_g) dt)                    (then re-extracted to Euler)
```

**Why the prediction must use the factor's model.** An early version added the
body rates to the Euler angles and used the raw gyro and accelerometer, while the
preintegrator composed rotations on SO(3) and subtracted the biases. The
predicted pose is not cosmetic: it is the first guess of the registration and
decides which map point each scan point is matched with.
- In fast rotation the guess was off by more than the correspondence gate
  (0.15 m then), the registration locked onto wrong matches, and the bad pose
  went into the map that the next scans were registered against.
- A living-room recording ended 12.3 m below its start, falling where the
  rotation was fastest (scans 800 to 930). With the prediction on SO(3) and the
  biases subtracted it ended level, at 0.00 m. LiDAR-only was level all along,
  which is what pointed at the IMU path.
- `Slam.PredictIntegratesRotationOnSo3` fails on the old behaviour.

## 8. IMU preintegration (`ImuPreintegration.hh/.cc`)

Background: Lupton & Sukkarieh; Forster et al., T-RO 2017. The measurements
between states `i` and `j` are integrated in the frame of `i`. The result then
does not depend on the pose or velocity of `i` and can be reused at every
relinearisation. A change of bias is handled with first-order Jacobians.

```
ω_k = ω̃_k − b̄_g,   a_k = s·ã_k − b̄_a          (b̄ = bias at the linearisation point)
Δp ← Δp + Δv dt + ½ ΔR a_k dt²
Δv ← Δv + ΔR a_k dt
ΔR ← ΔR Exp(ω_k dt)
```

The residual has 15 components (`preintegrationResidual`). With `δb = b_i − b̄`:

```
r_R  = Log( (ΔR·Exp(J_R_bg δb_g))ᵀ R_iᵀ R_j )
r_v  = R_iᵀ(v_j − v_i − g Δt) − (Δv + J_v_bg δb_g + J_v_ba δb_a)
r_p  = R_iᵀ(p_j − p_i − v_i Δt − ½ g Δt²) − (Δp + J_p_bg δb_g + J_p_ba δb_a)
r_bg = b_g,j − b_g,i ;   r_ba = b_a,j − b_a,i
```

**Covariance.** It is propagated as `Σ ← F Σ Fᵀ + Q` in the order
`[δR, δv, δp, b_g, b_a]`.
- Per-step accel noise: `Q(δv) = na²·dt`, `Q(δp) = ¼·na²·dt³`, cross term
  `½·na²·dt²`. This was fixed on 2026-11-17; before, the position variance was
  about 1300 times too large.
- Default noise densities (not configurable): gyro 1e-3 rad/s/√Hz, accel
  1e-2 m/s²/√Hz, bias random walks 1e-4 and 1e-3.
- The factor is whitened with `chol(Σ⁻¹)`.

**Weighting.** The whitened factor is then multiplied by
**`kImuWeight = 0.003`** (`ImuRegistration.cc`). The same 0.003 also scales the
prior on the previous state's velocity and biases (§13).
- Why: the white-noise model is overconfident for the real IMU error (sample
  timing, no lever arm, bias drift). With the corrected `Q` and weight 0.01,
  `living_room_garden` ended 0.98 m from its start.
- Weights from 0.003 down to 0.0001 pass the gate. Below about 0.0003 the
  factor stops helping (the first-round correction rises to the dead-reckoning
  level).
- What the number means: the point-to-plane residuals have unit weight, which
  implies a LiDAR sigma of 1 m. Only the ratio of the weights moves the
  estimate. Relative to the measured LiDAR fit (final RMS 13.2 mm on
  `living_room_garden`), 0.003 corresponds to IMU sigmas about 4.4 times their
  white-noise model, not 333 times. The point residuals are correlated, so the
  LiDAR side is itself overcounted, and the true ratio is not known.

The analytical Jacobian (`ImuPreintegrationFactor::jacobian`) has its
derivation in the source comment. `AnalyticalJacobianMatchesCentralDifferences`
checks it against central differences to 1e-6.

## 9. Deskew (`Deskew.hh/.cc`, `docs/arch.md` "Deskew")

**Problem.** The 9600 points of a scan are taken over 48 ms while the sensor
moves. Each point must be expressed in the sensor frame at `t_end`.

**Model** (translation mode, the default of a config file since 2026-12-08).
With `τ_i = t_end − t_i`:

```
q_i = R_endᵀ R_i p_i − v_end,body · τ_i
```

- `R_endᵀ R_i` comes from integrating the bias-corrected gyro across the scan.
  Each sample is held as a zero-order hold, and the rotation is integrated on
  SO(3).
- `v_end,body = Rᵀv` is taken from the IMU-predicted state at `t_end`; it
  assumes constant velocity over the scan.
- Point offsets are integer nanoseconds, `llround(i·1e9/pps)`, the same formula
  as the synchroniser's `t_end`.

**Order of operations:** select the raw points (drop misses and points that are
too close; `selectRawPoints`), deskew the selection (`deskewSelected`), then
voxel-filter.

**When the scan is only rotated, not translated.** `translate` is true only if
the previous scan went through the IMU path. It is false for the first scan
after the seeds, after a reset and after a LiDAR-only scan. Speed is clamped at
20 m/s.

**Rotation-only mode** (`"deskew_translation": false`) leaves `v·τ` in the
points: 53 mm for the first point at 1.1 m/s. Each pose's translation then lags
its rotation by about half a scan.

**Measured effect** (rotation-only → translation):
- `living_room_garden` mean first-round correction: 9.0 → 4.5 mm.
- Simulator `two_rooms`: mean position error against ground truth
  18.7 → 2.3 mm.
- Plane thickness with ground-truth poses: 6.26 → 0.04 mm.

## 10. Preprocessing

`VoxelFilter`:
- `voxel_hash` keeps the **first** point of each voxel; `voxel_grid` keeps the
  centroid.
- Then an intensity test (`min_intensity`).
- The range test (`min_distance_to_center`) runs on the raw points in
  translation mode.

The first 10 scans (`kInitScans`) are seed scans. They go into the map at the
identity pose with only the range filter: no deskew, no downsampling, not
registered.

## 11. Map (`VoxelHashMap`, `IMap.hh`)

- **Key:** `floor(p / resolution)`. Each voxel holds at most
  `max_points_per_voxel` points: the first ones that arrive, never replaced.
  Storage is one contiguous pool behind a `tsl::robin_map`.
- **Nearest-neighbour search** visits `(2r+1)³` voxels, with
  `r = map.search_radius` (default 1). The true nearest neighbour is guaranteed
  only within `r · resolution`. With the default 0.1 m that is less than the
  0.2–0.3 m correspondence gate, and `Slam` warns about it at startup.
- **Pruning** by range or voxel count is optional (`max_range`, `max_voxels`;
  both 0 = off).
- **Thread contract:** the neighbour queries must be safe for concurrent
  readers.
- Compared with KISS-ICP: the same voxel-hash idea, but mslam uses
  point-to-plane, a fixed gate and an IMU prior instead of point-to-point with
  an adaptive threshold and a constant-velocity model.

## 12. Scan-to-map registration (`IcpWorkspace`, `PointToPlaneRegistration`)

The ICP loop is an outer loop of `reg_iterations` rounds. Each round:
1. For every source point, find the nearest map point within
   `max_correspondence_distance`.
2. Estimate the normal of each matched map point (5-NN PCA, cached while the map
   does not change: within one scan while mapping, for the whole run against a
   frozen map).
3. Run `optimizer_iterations` LM steps.
4. Re-transform the source cloud with the new pose.

Residual and Jacobian (`PointDistance.hh`, `Point3PlaneDistance`), with
`d = n·m`:

```
r = d − nᵀ q,   q = T p
∂r/∂ρ = −n,   ∂r/∂ω = −(q × n)          (left increment)
```

- Residuals have unit weight and **no robust loss**.
- Early exit: after four rounds that each moved the pose by less than 0.1 mm
  and 0.1 mrad. With 3 rounds (the integration config) it never fires.

**Diagnostics to learn to read:**
- **First-round correction:** `|se3Log(T_after_round0 · T_prior⁻¹)|`, i.e. how
  wrong the prior was. This is the innovation. A large value means the IMU
  prediction and the scan disagree in time or frame.
- **Final RMS and matched fraction:** the last round's constraints evaluated at
  the final pose (`fitAfter`).

On AVX+FMA builds `Point3PlaneDistance` is hand-written scalar code. It
reproduces the Eigen code's operation order exactly (bit-identical) and is 2.6
times faster. Do not "simplify" it.

## 13. The coupled LiDAR-inertial solve (`ImuRegistration`, the default)

```
x = [ T_j | v_j b_g,j b_a,j | v_i b_g,i b_a,i ]      ambient 30, tangent 24 (SE3 × R^18)
T_i fixed (previous registered pose = gauge of this 2-state problem)

F(x) = Σ_k (d_k − n_kᵀ T_j p_k)²                                 ~1000 terms, unit weight
     + ‖0.003 · L · r_imu(T_i, x)‖²                               15 terms
     + ‖0.003 · diag(1/σ) · ([v_i, b_i] − [v_i, b_i]_prev)‖²      9 terms, σ = 0.05 m/s, 3e-4 rad/s, 1e-2 m/s²
```

- Both costs are fused into one `moptim::FusedCost` and solved by LM inside the
  ICP loop.
- Estimating `v_i, b_i` (and not only `x_j`) is what makes the biases
  observable.
- Initial guess: the pose comes from dead reckoning; the velocity and biases
  come from the previous state.

**Interpretation.** This is a two-state window **without marginalisation**.
Information from older scans reaches the current estimate only through:
- the map;
- the prior *mean* on `v_i, b_i`, whose sigmas are fixed.

No covariance is carried from scan to scan. The trust numbers of a scan are
therefore conditional on the map: they say how well this scan was placed against
it, not how far it has drifted, and they are not calibrated (`docs/arch.md`,
"Trust in the pose"; `backlog.md`, "Sensor weights and a calibrated
covariance").

**Other paths in `Slam::Update`:**
- **Mode B, `imu_fusion: dead_reckoning`:** the IMU only seeds a pose-only
  point-to-plane registration. Velocity becomes `(p_k − p_{k−1})/dt`; the
  biases stay at zero. For illustration only; it diverges on `full-house` and
  `full-house-fast`.
- **LiDAR-only:** taken when no IMU time was integrated. Registration starts
  from the current state, then `ResetImuPreintegration` sets the velocity to
  zero and re-seeds the IMU clock.

## 14. Pose-graph back end (`src/slam/posegraph/`, `docs/arch.md`)

**Keyframes** (`KeyframeSelector`). A new keyframe opens after 0.5 m or
0.26 rad of motion (optionally also after a time interval). Keyframe 0 is the
seed scans at the identity pose; it is the gauge and never moves.

Each keyframe has two clouds:
- **view:** everything it saw. Used only by loop verification.
- **owned mini map:** only voxels no earlier keyframe owns. Ownership is
  decided in the odom frame, which never changes. The published map is this
  cloud, so each voxel appears once.

**Edges:**
- **Odometry edge** from each keyframe's predecessor:
  `Z = T_odom,a⁻¹ · T_odom,b`, with information from sigmas 0.05 m / 0.01 rad.
- **Loop edge** (`LoopCloser`):
  1. Take the nearest keyframe within 2 m that is at least 10 keyframes older.
  2. Build the target: its view plus ±2 neighbouring views.
  3. Register with `ScanSequenceRegistration` (ICP, 0.2 m gate, 20 rounds,
     single-threaded).
  4. Accept if RMS ≤ 0.05 m and matched fraction ≥ 0.6.
  5. Add a Huber-robust edge with sigmas 0.02 m / 0.005 rad.

**Optimizer** (`PoseGraphOptimizer.cc`): sparse LM, `SimplicialLDLT`.

```
r = Log(Z⁻¹ T_i⁻¹ T_j)            ∂r/∂δ_j = Jl⁻¹(r) · Ad((T_i Z)⁻¹),   ∂r/∂δ_i = −∂r/∂δ_j
(H + λ diag H) δ = −b,   T_k ← Exp(δ_k) T_k  (k ≥ 1),  accept if cost drops
```

**Output side:**
- `T_map_odom = T_kf · T_kf,odom⁻¹` of the newest keyframe.
- Each scan's map pose is `(poses[k] · poses_odom[k]⁻¹) · T_odom_scan`. The
  correction is constant within a keyframe and jumps at keyframe boundaries
  ("seams", printed by `bench_slam`).

**Threads.** `synchronous: true` runs the back end inline, deterministically,
for replays. Otherwise one worker thread consumes sealed keyframes and
publishes an immutable `PoseGraphResult` via `shared_ptr`.

**Reference figures:** `living_room_garden`, 31 of 31 loops accepted, map pose
0.0444 m from the origin. `neighboorhood` (a 214 m walk): 45 of 48 loops
accepted, correction 0.888 m.

## 15. Localization in a saved map

`slam.mode: localization` runs the same front end against a map that is loaded
and frozen: nothing is inserted, there is no back end, and the pose is in that
map's frame. What is new is the start and the supervision
(`src/slam/localization/`):

1. **`InitialAligner`.** From a rough pose and a window of still scans, it scores
   candidate poses on a coarse map, refines the best with ICP on the coarse and
   then the fine map, and refuses a result that fits badly, is ambiguous or leaves
   a direction free.
2. **`Localizer`.** A state machine: Initializing, Tracking, Lost,
   WaitingForPose. It decides from each scan's fit whether the estimator may run.

The mode can change while running (`SetMode`). Guide: readme, "Localization";
design: `docs/arch.md`, "Localization" and "Switching modes".

## 16. Outputs and interfaces

- **`grpc/slam.proto`:**
  - `GetPose` (stream), `GetTransformedScan`;
  - `StreamMap`: cursor `(epoch, offset)`, like a Kafka offset; resumable; a
    reset bumps the epoch;
  - `StreamKeyframes`: keyframe clouds sent once; only poses are re-sent after
    an optimisation;
  - `GetStatus`: sensor link and camera state, mode, strategy, keyframe and loop
    counts, localization status, trust;
  - `Start` / `Stop` / `Reset`, `SetPose`, `SetMode`;
  - `GetMap` / `GetMapIncrements`: deprecated.
- **TUM export** (`bench_slam --tum`, `mslam -t`): one row per scan at `t_end`,
  in the map frame. The header records the deskew mode.
- **`dense_cloud`:** rebuilds a full-resolution PLY from a recording plus a
  trajectory, using the same deskew code. Use the same deskew mode as the run
  that produced the trajectory; mixing modes is the largest error source.
- **`register_scans`:** registers whole clouds offline; useful for checking
  registration in isolation.
- **Trust:** in the log, in `GetStatus` and the viewer, and per scan in
  `bench_slam --trajectory`, next to the fit numbers (final RMS, matched fraction,
  first-round correction).

## 17. Concurrency and determinism (the house rules)

- Only the SLAM thread touches `Slam`, the maps and the pipeline. gRPC threads
  only set atomic flags or read immutable published data. A reset is applied
  between scans.
- **Results must be bit-identical** at any thread count, and between live and
  replay runs.
  - Parallel loops (oneTBB `ParallelExecutor`: the correspondence search, the
    normal estimation) may write only their own index's slot. Compaction and
    cache insertion stay sequential, in the original order.
  - A pose that differs between thread counts, or between the live and the
    synchronous replay, is **a bug, not noise**.
- `bench_slam` poses are compared to the last digit for refactors. Compare
  timings as minima over interleaved runs, because the host is noisy.

## 18. Build, test, validate

```
cmake --preset gcc && cmake --build --preset build-gcc        # dev container (GCC 16); build runs clang-format
ctest --preset gcc                                            # unit tests
ctest --preset gcc-integration                                # replays of recordings (need LFS data)
build/gcc/test/bench_slam test/integration/mslam.jsonc test/data/living_room_garden.pbscan 1
    [--threads n] [--deskew-translation on|off] [--imu-fusion ...] [--strategy pose_graph]
    [--tum out.tum] [--trajectory out.csv] [--save-map map.ply]
python3 test/bench_threads.py --run new=build/gcc/test/bench_slam --threads 1 4 0 --rounds 3 <recording>
```

How to judge a change:
1. Final pose against the current reference (`AGENTS.md`, "Current
   references").
2. Mean first-round correction.
3. Final RMS and matched fraction.
4. `living_room_garden` within 0.1 m of the origin.
5. The integration suites (live = synchronous bit for bit; 4 threads = 1
   thread).

ASan/UBSan builds are documented in `docs/engineering_notes.md`. TSan does not run in the
aarch64 container.

## 19. Simulator (`simulator/`, host only)

`msim` (MuJoCo) emulates the Mid360 and its IMU. It uses the measured scan
pattern, a reflectivity model, misses written as `(0,0,0)`, a 200 Hz IMU and
specific force in g. It serves the same gRPC protocol, so mslam connects to it
as to a real sensor.
- Scenes are YAML floor plans.
- Range and IMU noise are optional (`--range-noise`, `--imu-accel-noise`,
  `--imu-gyro-noise`; all 0 by default).
- `--gt-log` writes ground truth; `msim compare` compares it with a
  `bench_slam --trajectory` CSV.
- **It is the only ground truth available**; the real recordings have none.

## 20. Known limitations (stated in the repo or visible in the code)

**Estimator**
- No robust loss in the front end and no planarity check on normals.
- A scan is inserted into the map even when registration fails.
- `kImuWeight = 0.003` is hard-coded, and the IMU noise parameters are not
  configurable.
- The state uses Euler angles, which are singular at ±90° pitch.
- A tilted start is untested: the seed scans go into the map in the raw sensor
  frame, while roll and pitch come from a single accel sample.
- No LiDAR–IMU time offset.
- The trust numbers are not calibrated (plan in `backlog.md`).
- Mode B diverges on two recordings (not investigated).

**Performance**
- Normals are recomputed for every scan: 688 of the 1342 ms of registration on
  `living_room_garden`. Caching them in the map is still open.

**Back end**
- Almost every keyframe verifies a loop candidate at room scale.
- Views overlap in memory.
- After a correction, owned voxels can overlap by the size of the correction.

**Server**
- The map history grows without bound.
- A per-scan deadline (REQ-005) is not enforced.

## 21. Study plan with exercises

**Week 1 — geometry and the optimizer**
1. Derive `∂(d − nᵀ Exp(δ)T p)/∂δ` at 0 and compare with `PointDistance.hh`.
   Then derive it for a right increment and see where the two differ.
2. Read `test_se3_manifold.cc` and `SE3.hh`. Show that `se3Log ∘ se3Exp = id`
   for small angles, and work out why `V` is needed.
3. Read `PoseGraphOptimizer.cc` and check `linearizeEdge` against
   `test_pose_graph_optimizer`.

**Week 2 — IMU**
4. Implement the preintegration recursion in numpy for a static IMU with noise,
   and verify the `Q(δp)` term by Monte Carlo
   (`ImuPreintegrator.CovarianceOfStaticAccelNoiseMatchesContinuousModel` does
   the same).
5. Read the end of section 7, then `Slam::Predict`. Explain why the prediction
   and the factor must share one model.
6. Run `bench_slam` with `--imu-fusion dead_reckoning` and compare the
   first-round corrections (`test/plot_imu_fusion.py`).

**Week 3 — time and deskew**
7. Work through the time convention with `test_imu_scan_sync.cc`: when is a
   split sample emitted, and why does nothing get integrated twice?
8. Run `--deskew-translation off` and `on`, and compare the `deskew:` and
   `registration:` lines.
9. Compute the deskew error by hand for 1.5 m/s and 0.5 rad/s, at 10 m range,
   over 48 ms.

**Week 4 — system**
10. Run `--strategy pose_graph --tum` on `living_room_garden`, build a
    `dense_cloud`, and open it in `viewer/`.
11. Run `bench_threads.py`; read `Parallel.hh` and the determinism rule.
12. Replay through `playback_publisher` and watch it live in `client/`.
13. On the macOS host, record `long_corridor` in `msim` and watch the first-round
    correction, the matched fraction and the localizability (`loc_t`) along the
    corridor.

## 22. Glossary

| Term | Meaning |
|---|---|
| odom / map frame | drifting odometry frame / loop-corrected frame |
| `t_end` | time of a scan's last point; where it is registered |
| seed scans | the first 10 scans, at the identity pose |
| first-round correction | pose change of the first ICP round; measures how wrong the prior was |
| keyframe view / owned mini map | everything a keyframe saw / voxels it owns |
| seam | jump in the loop correction at a keyframe boundary |
| epoch / offset | `StreamMap` cursor |
| gate | `max_correspondence_distance` |
| preintegration | IMU motion between two states, summarised in the frame of the first |

## 23. References

- Vizzo et al., *KISS-ICP*, RA-L 2023 (`docs/inspirations/2209.15397v2.pdf`).
- Forster, Carlone, Dellaert, Scaramuzza, *On-Manifold Preintegration for
  Real-Time Visual-Inertial Odometry*, T-RO 2017.
- Lupton & Sukkarieh, *Visual-Inertial-Aided Navigation for High-Dynamic
  Motion…*, T-RO 2012.
- Barfoot, *State Estimation for Robotics* (SE(3) Jacobians; cited in the code).
- Solà, Deray, Atchuthan, *A micro Lie theory for state estimation in
  robotics*, 2018.
- Rusinkiewicz & Levoy, *Efficient Variants of the ICP Algorithm*, 2001; Chen &
  Medioni 1992 (point-to-plane).
- Grisetti et al., *A Tutorial on Graph-Based SLAM*, 2010.
- Madsen, Nielsen, Tingleff, *Methods for Non-Linear Least Squares Problems*
  (LM).
- For comparison: Xu et al., *FAST-LIO2*, T-RO 2022; Shan et al., *LIO-SAM*,
  IROS 2020.
