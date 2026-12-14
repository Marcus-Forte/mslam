# mslam Requirements

- **MSLAM-REQ-001 — Operating modes:** The system shall support three modes: (a) local, with the sensor read in-process through an in-memory interface (`remote_scanner: "local"`); (b) remote, with the sensor read through a service client (`remote_scanner: "<host>:<port>"`); (c) replay of a recorded `.pbscan` file served by a separate `playback_publisher` process and read through the remote client.
- **MSLAM-REQ-002 — Sensor processing:** The system shall estimate 6-DoF pose from LiDAR scans, optionally aided by IMU data, and support configured scan filtering, downsampling, and deskewing.
- **MSLAM-REQ-003 — Map and pose output:** The system shall maintain a map representation and publish pose, transformed-scan, and map-increment updates through its gRPC server.
- **MSLAM-REQ-004 — Remote interface:** The gRPC interface shall provide the full-map query, pose/scan/map-increment streams, and Start, Stop, and Reset controls. Control calls shall not race the SLAM processing loop.
- **MSLAM-REQ-005 — Per-scan deadline:** For every scan in local and remote modes, the full processing time, from dequeue through IMU prediction, preprocessing, pose optimization, map update, and publishing to the server, shall not exceed one sensor sampling interval (48 ms for the Mid360 at the configured `accumulate_scan_count`). No scan shall be dropped because the previous scan overran. Per-scan total time shall be logged so this can be verified.
- **MSLAM-REQ-006 — Non-interference:** Logging and the gRPC server (including any number of attached clients and the full-map query) shall not cause any scan to miss the MSLAM-REQ-005 deadline. Logging at the shipped default level shall not perform blocking I/O on the processing path.
- **MSLAM-REQ-007 — Pose accuracy:** On reference recordings with a ground-truth trajectory, at every scan, position error shall be no greater than 0.05 m and orientation error no greater than 5 degrees.

    - **MSLAM-REQ-007.1 — Confidence observability:** The system shall implement a method to compute the confidence level in the estimates. This is also be known as **Covariance**.
    - **MSLAM-REQ-007.2 — Confidence interface:** The system shall expose the confidence level via an interface (e.g gRPC or logging).

- **MSLAM-REQ-008 — Configuration:** The system shall load sensor selection, source, logging level, preprocessing, map, and optimizer settings from the JSON configuration (`-c`), and Mid360 settings, including scan accumulation count, from the adjacent `publisher_config.json`. Invalid configuration shall be rejected at startup.
- **MSLAM-REQ-009 — Map accuracy:** On reference recordings with a ground-truth map or surfaces, the published map (full-map query and accumulated increments) shall have an error no greater than 0.05 m for every point, including after Reset and re-mapping. That is, the total registration error of a ground-truth point cloud target from a source scanned map shall be smaller than 0.05m
- **MSLAM-REQ-010 — Localization:** The system shall localize against a previously built map without modifying it. Given a map file and an approximate start pose, it shall align the first still window of scans to the map, refuse an ambiguous or under-constrained start rather than guess, and then report the sensor pose in the map's frame for every scan with a tracking state (Initializing, Tracking, Lost, WaitingForPose). The mode shall be switchable between mapping and localization at runtime through the gRPC interface, and a new start pose shall be accepted the same way.

## Known gaps (current code)

- **MSLAM-REQ-005/006:** The total per-scan time is not measured or checked. The logger is synchronous (stdout), the shipped config uses `debug`, and the SLAM thread copies data to the server under mutexes.
- **MSLAM-REQ-004:** `GetCorrespondences` is declared but never published, and Start/Stop/Reset are unsynchronized with the SLAM loop.
- **MSLAM-REQ-007:** No ground-truth data exists. The only check is a final-position loop-closure offset of 0.1 m, with no rotation check (heading ends about 0.49 rad off on `living_room_garden`).
- **MSLAM-REQ-009:** No ground-truth map exists and map error is not measured. Map accuracy is also bounded by voxel resolution (`map.resolution` is 0.05 m in the shipped config but 0.5 m in the integration test config) and by map points inherited from pose error.
- **MSLAM-REQ-010:** Accuracy is checked only against the noise-free simulator (`test/localization_truth.py --check`); on real recordings there is no ground truth, only self-localization and one cross-session pair (`test_slam_localization`). A Lost pose usually cannot recover by itself: the way back is a new start pose (`SetPose`).
