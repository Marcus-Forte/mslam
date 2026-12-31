# mslam on Raspberry Pi 5 and Jetson Orin Nano Super

Three benchmarks: the first of 2026-12-27, a second of 2026-12-28 after the
surface normals moved into the map, and a third of 2026-12-30 on saving runs with
their raw data (last chapter). This is a copy of the
[shared report](https://claude.ai/artifact/UXeoL2twX6EZe1eVHC2sux).

Both boards run mslam faster than real time, and the Raspberry Pi 5 matches or beats the Jetson in most cases. With 3 threads each, the Jetson needs 32% to 52% more time at 25W and 10% to 21% more in MAXN_SUPER. Only with all six cores in MAXN_SUPER does it catch up.

The problem to fix is a setting, not the hardware. The live config drops 5% to 7% of the scans on every board, because `pose_graph.synchronous` is true. Setting it to false removed every drop.

## Setup

Both boards ran the same mslam commit (`f921377`) in Docker, on recordings with identical checksums.

| | Raspberry Pi 5 | Jetson Orin Nano Super |
|---|---|---|
| CPU | 4 × Cortex-A76 | 6 × Cortex-A78AE |
| CPU clock | 2.4 GHz | 1.34 GHz in 25W mode (the default), 1.73 GHz in MAXN_SUPER |
| Memory | 8 GB | 8 GB, shared with the GPU |
| System | Debian 13, Docker 29.10 | Ubuntu 24.04 (L4T R39.2), Docker 29.1 |
| CMake preset | `pi5` | `jetson-orin-nano` |

mslam runs on the CPU only, so the Jetson's GPU plays no part in these numbers.

Three recordings were used, each with a scan every 48 ms:

| Recording | Scans | Length | Config |
|---|---|---|---|
| `living_room_garden` | 1129 | 54 s | `test/integration/mslam.jsonc` (test) and `config/mslam.jsonc` (live) |
| `full-house` | 2219 | 107 s | `test/integration/mslam.jsonc` |
| `neighboorhood` | 5954 | 286 s | `test/integration/mslam_neighborhood.jsonc` |

The image follows `deployment/Dockerfile` and adds `bench_slam` and the replay server, which the deployment image leaves out. It was built on a Mac with GCC 16 and copied to the boards. `bench_slam` was patched, outside the repository, to log the time of every scan.

## Replay speed

With 3 threads on every board, the Pi is the fastest on every recording. With all six cores, the Jetson in MAXN_SUPER ties with it on the live config and is 10% faster outdoors.

![Extra time the Jetson needs compared with the Raspberry Pi 5](board_benchmarks/replay_time_pi_vs_jetson.png)

*`bench_slam`, fastest run of each setting: 2 to 5 runs each, 1 run for `neighboorhood`.*

The replay times behind the chart, in seconds:

| Workload | Length | Pi 5, 3 threads | Jetson 25W, 3 threads | Jetson MAXN_SUPER, 3 threads | Pi 5, 4 threads | Jetson 25W, 6 threads | Jetson MAXN_SUPER, 6 threads |
|---|---|---|---|---|---|---|---|
| `full-house`, test config | 106.5 | 3.96 | 6.02 | 4.79 | 3.83 | 4.92 | 3.90 |
| `living_room_garden`, test config | 54.2 | 2.18 | 3.28 | 2.63 | 1.99 | 2.68 | 2.11 |
| `living_room_garden`, live config | 54.2 | 19.4 | 27.6 | 22.8 | 17.6 | 21.1 | 17.5 |
| `neighboorhood`, outdoor config | 285.8 | 109.2 | 143.9 | 120.2 | 100.3 | 107.6 | 90.3 |

Every run in this table took about half the recording's length or less. MAXN_SUPER is 19% to 27% faster than 25W.

![Mean time per scan by number of threads](board_benchmarks/time_per_scan_by_threads.png)

*`bench_slam`, fastest of 2 to 5 runs per point.*

On one thread the Pi is 1.45 times faster than the Jetson at 25W, with a clock 1.79 times higher. The Jetson does more work per clock cycle but loses on frequency.

Only the neighbour search and the normal estimation use several threads. Preprocessing and the solver do not, which is why extra threads soon stop helping.

## Time per scan against the 48 ms budget

Almost every scan fits the budget. Nearly all the exceptions are scans with a loop closure in the pose graph, which took up to 1.4 s at each board's fastest setting.

| Workload | Board, threads | Median | 95% | 99% | Longest | Scans over 48 ms |
|---|---|---|---|---|---|---|
| `living_room_garden`, test config | Pi, 4 | 1.7 ms | 2.3 ms | 2.6 ms | 8 ms | 0 of 1129 |
| | Jetson 25W, 6 | 2.3 ms | 3.1 ms | 4.0 ms | 8 ms | 0 of 1129 |
| | Jetson MAXN_SUPER, 6 | 1.8 ms | 2.4 ms | 2.8 ms | 7 ms | 0 of 1129 |
| `living_room_garden`, live config | Pi, 4 | 11.8 ms | 16.9 ms | 135 ms | 300 ms | 31 of 1129 |
| | Jetson 25W, 6 | 13.8 ms | 18.6 ms | 173 ms | 406 ms | 31 of 1129 |
| | Jetson MAXN_SUPER, 6 | 11.5 ms | 15.5 ms | 141 ms | 330 ms | 31 of 1129 |
| `neighboorhood`, outdoor config | Pi, 4 | 13.2 ms | 27.3 ms | 40.1 ms | 991 ms | 51 of 5954 |
| | Jetson 25W, 6 | 13.3 ms | 28.3 ms | 42.4 ms | 1383 ms | 50 of 5954 |
| | Jetson MAXN_SUPER, 6 | 11.2 ms | 24.7 ms | 35.3 ms | 1136 ms | 49 of 5954 |

The live and outdoor configs set `pose_graph.synchronous` to true, so the loop closures run inside the scan loop. That does no harm in an offline replay, but it does in a live run, as the next section shows.

The Jetson at 25W has little room to spare outdoors. With 3 threads, 141 of the 5954 scans went over 48 ms, 92 of them by at most 15 ms and without a loop closure. With 6 threads it was 50.

## Real-time replay

The live config drops 5% to 7% of the scans on every board, and none once `pose_graph.synchronous` is false. Here `living_room_garden` was played at normal speed into the real `mslam` program, with 4 threads on every board.

| Config | Measure | Pi 5 | Jetson 25W | Jetson MAXN_SUPER |
|---|---|---|---|---|
| Live config, `synchronous: true` (as committed) | Scans dropped, of 1129 | 51 | 83 | 73 |
| | CPU cores used, mean | 1.1 | 2.1 | 2.1 |
| Live config, `synchronous: false` | Scans dropped, of 1129 | 0 | 0 | 0 |
| | CPU cores used, mean | 1.2 | 2.3 | 2.2 |
| Test config, no pose graph | Scans dropped, of 1129 | 0 | 0 | 0 |
| | CPU cores used, mean | 0.2 | 0.4 | 0.4 |

With `synchronous: true`, each loop closure runs inside the scan loop and stalls it for several scans. On every setup the trajectory has 31 gaps, and each one starts right after one of the 31 loop closures.

The dropped scans moved the trajectory by up to 18 mm along the way, but the final position stayed within 0.3 mm. Without drops, the live trajectory equals the offline replay exactly, on all 1129 scans.

## Correctness

All 97 offline runs gave the same pose for the same config and recording, to the last printed digit. Board, power mode and thread count made no difference.

- All four reference poses in `AGENTS.md` are matched exactly.
- `living_room_garden` ends 45 mm from its start with the test config, inside the 100 mm limit.
- `full-house` ends 13 mm from its start.

This also confirms the `pi5` and `jetson-orin-nano` presets on the real boards, which `AGENTS.md` still lists as not verified.

## Power, temperature and memory

Neither board overheated. The Pi reached 78 °C without throttling, and the Jetson stayed at or below 52 °C.

| Measure | Pi 5 | Jetson 25W | Jetson MAXN_SUPER |
|---|---|---|---|
| Idle power | 1.7 W | 5.0 W | 5.0 W |
| Real-time replay, live config without drops | 3.4 W | 5.7 W | 5.7 W |
| Offline replay of `full-house`, all cores | 5.5 W | 7.2 W | 8.4 W |
| Highest temperature | 78 °C | 50 °C | 52 °C |
| Peak memory of `mslam`, real-time, live config | 74 MB | 103 MB | 105 MB |

The power figures compare workloads on one board, not one board with the other. The Pi's value is the sum of its power chip's outputs, without conversion losses or USB devices. The Jetson's is the input power of the whole module.

The offline replay of `neighboorhood` peaked at 1.3 GB on both boards. That includes the 748 MB recording, which the replay maps into memory.

## Recommendations

1. Set `pose_graph.synchronous` to false in `config/mslam.jsonc` for live runs. It is the default, and the final trajectory was the same.
2. Use MAXN_SUPER on the Jetson, with `num_threads` at 6 if nothing else needs the CPU.
3. On the Pi, 3 threads instead of 4 cost only 3% to 10% more time and leave a core free for other work.

## Limits of these measurements

- The sensor data came from recordings. In the real-time test the replay server ran on the same board, and no LiDAR, camera or viewer was connected.
- `neighboorhood` ran once per setting. The other workloads ran 2 to 5 times, and repeats differed by less than 5%.
- The real-time figures come from one clean run per config. An earlier pair of runs with a faulty start gave 50 drops on the Pi and 84 on the Jetson at 25W.
- The images were built on a Mac, so build times on the boards are unknown.
- The Pi's cooling and the room temperature were not recorded.

## Second benchmark: stored surface normals (28 December 2026)

mslam now computes the surface normal of a map point once and keeps it in the map. Before, every scan computed all of its normals again. The replays take 12% to 37% less time indoors and 7% to 10% less outdoors, on both boards.

With the live config of 28 December, which uses a single thread, neither board dropped a scan in the real-time replay. In the offline replay, the slowest scan took 33 ms on the Pi and 36 ms on the Jetson in MAXN_SUPER, for a scan every 48 ms. In 25W mode it took 42 ms; before, 39 scans went over the 48 ms there.

### What was compared

The version of the first benchmark (`f921377`) and the new one (`e45be3b`) ran in turns on the same day, on the same recordings and with the same configs. Each board got an image built with its own CMake preset, `pi5` or `jetson-orin-nano`. GCC 16 generates identical machine code for the two.

- The Jetson ran in MAXN_SUPER first and in 25W mode after that.
- `config/mslam.jsonc` has changed since the first benchmark: a 2 cm voxel filter instead of 1 cm, 1 thread instead of 4, and `pose_graph.synchronous` set to false. It is called the current live config here, and the earlier one the first live config.

### Where the time went

![Mean time per scan by stage, before and after](board_benchmarks/time_per_stage_before_after.png)

*`bench_slam` on 28 December 2026, fastest unthrottled run of each version.*

The search for the nearest points is now the largest part, at about two thirds of the time. It became 0.9 to 1.4 ms slower per scan, which takes back a little of the gain.

### Replay speed, before and after

The gain is largest on one thread, because the normals were computed in parallel and weighed less with more threads. The table gives the replay time in seconds, before → after:

| Workload | Threads | Pi 5 | Jetson 25W | Jetson MAXN_SUPER |
|---|---|---|---|---|
| `full-house`, test config | 1 | 7.20 → 4.73 (−34%) | 10.70 → 6.79 (−37%) | 8.36 → 5.34 (−36%) |
| | 3 | 3.96 → 3.00 (−24%) | 6.04 → 4.55 (−25%) | 4.81 → 3.62 (−25%) |
| | all | 3.59 → 2.88 (−20%) | 4.94 → 4.00 (−19%) | 3.87 → 3.14 (−19%) |
| `living_room_garden`, test config | 1 | 3.97 → 2.71 (−32%) | 5.85 → 3.84 (−34%) | 4.59 → 3.05 (−34%) |
| | 3 | 2.17 → 1.68 (−23%) | 3.29 → 2.51 (−24%) | 2.62 → 2.02 (−23%) |
| | all | 2.00 → 1.59 (−20%) | 2.67 → 2.18 (−18%) | 2.10 → 1.78 (−16%) |
| `living_room_garden`, test config with pose graph | 4 | 3.64 → 3.19 (−12%) | 5.52 → 4.68 (−15%) | 4.42 → 3.78 (−14%) |
| `living_room_garden`, first live config | 3 | 19.3 → 15.7 (−18%) | 27.8 → 22.1 (−21%) | 22.4 → 18.4 (−18%) |
| | all | 17.7 → 14.8 (−16%) | 21.2 → 18.0 (−15%) | 17.6 → 14.8 (−16%) |
| `living_room_garden`, current live config | 1 | 30.4 → 23.4 (−23%) | 40.6 → 29.9 (−26%) | 33.1 → 24.5 (−26%) |
| | 4 | 15.0 → 12.3 (−18%) | 18.4 → 14.7 (−20%) | 15.1 → 12.2 (−19%) |
| `neighboorhood`, outdoor config | 3 | 111.0 → 102.0 (−8%) | 143.1 → 128.5 (−10%) | 119.4 → 109.3 (−8%) |
| | all | 105.6 → 97.2 (−8%), throttled | 108.0 → 100.8 (−7%) | 90.6 → 84.3 (−7%) |

"All" means 4 threads on the Pi and 6 on the Jetson.

- **Outdoors, loop closing hides half of the gain.** Without it, `neighboorhood` takes 15% to 18% less time. Different loops close with the new version, and closing them took 5 to 7 s longer.
- **The ranking of the boards is the same.** With 3 threads each, the Jetson in MAXN_SUPER still needs 7% to 21% more time than the Pi, and 26% to 52% more at 25W.

### Time per scan, before and after

With the current live config on one thread, every scan now fits the 48 ms budget, with about 12 ms or more to spare on the Pi and in MAXN_SUPER, and 6 ms at 25W:

| Workload | Board | Version | Median | 95% | 99% | Longest | Scans over 48 ms |
|---|---|---|---|---|---|---|---|
| `living_room_garden`, current live config, 1 thread | Pi 5 | before | 27.1 ms | 35.6 ms | 38.8 ms | 44 ms | 0 of 1129 |
| |  | after | 20.9 ms | 26.9 ms | 29.6 ms | 33 ms | 0 of 1129 |
| | Jetson 25W | before | 36.3 ms | 46.8 ms | 50.9 ms | 57 ms | 39 of 1129 |
| |  | after | 26.3 ms | 35.2 ms | 39.1 ms | 42 ms | 0 of 1129 |
| | Jetson MAXN_SUPER | before | 29.5 ms | 39.0 ms | 43.3 ms | 49 ms | 1 of 1129 |
| |  | after | 21.4 ms | 29.2 ms | 32.4 ms | 36 ms | 0 of 1129 |
| `neighboorhood`, outdoor config, 3 threads | Pi 5 | before | 14.5 ms | 30.7 ms | 38.7 ms | 1029 ms | 50 of 5954 |
| |  | after | 12.2 ms | 27.0 ms | 34.8 ms | 1165 ms | 49 of 5954 |
| | Jetson 25W | before | 18.2 ms | 41.2 ms | 55.3 ms | 1410 ms | 136 of 5954 |
| |  | after | 15.0 ms | 34.7 ms | 46.1 ms | 1566 ms | 53 of 5954 |
| | Jetson MAXN_SUPER | before | 15.1 ms | 35.8 ms | 49.3 ms | 1269 ms | 67 of 5954 |
| |  | after | 13.0 ms | 30.3 ms | 42.0 ms | 1394 ms | 48 of 5954 |

Stored normals do not shorten the loop closures. The outdoor config of the first benchmark runs them inside the scan loop, and the longest one still took more than a second.

### Real-time replay, before and after

Setting `synchronous` to false still removes every drop, and the new version needs less CPU. `living_room_garden` was played at normal speed into the real `mslam` program, once before and twice after:

| Config | Measure | Pi 5 | Jetson 25W | Jetson MAXN_SUPER |
|---|---|---|---|---|
| Current live config, 1 thread, `synchronous: false` | Scans dropped, of 1129 | 0 → 0 | 0 → 0 | 0 → 0 |
| | CPU cores used, mean | 0.70 → 0.55 | 0.97 → 0.88 | 0.90 → 0.87 |
| | Power, mean | 3.5 → 3.2 W | 5.2 → 5.0 W | 5.3 → 5.0 W |
| First live config, 4 threads, `synchronous: false` | Scans dropped, of 1129 | 0 → 0 | 0 → 0 | 0 → 0 |
| | CPU cores used, mean | 1.19 → 0.92 | 2.25 → 1.79 | 2.21 → 1.76 |
| First live config, 4 threads, `synchronous: true` | Scans dropped, of 1129 | 50 → 45 and 49 | 82 → 77 and 78 | 75 → 63 and 64 |
| | CPU cores used, mean | 1.10 → 0.88 | 2.09 → 1.68 | 2.04 → 1.68 |
| Test config, no pose graph | Scans dropped, of 1129 | 0 → 0 | 0 → 0 | 0 → 0 |
| | CPU cores used, mean | 0.23 → 0.20 | 0.43 → 0.34 | 0.42 → 0.34 |

With the current live config, the Jetson turns the saving into a lower clock instead of idle time. In MAXN_SUPER its cores averaged about 0.9 GHz after the change and 1.07 GHz before.

### Correctness of the new version

The poses changed by at most a few millimetres, except outdoors, and again do not depend on the board, the power mode or the thread count. All 118 offline runs of the new version gave the same pose for the same config and recording, to the last printed digit.

- All four current reference poses in `AGENTS.md` are matched exactly.
- `living_room_garden` ends 44 mm from its start with the test config, inside the 100 mm limit, and `full-house` ends 14 mm from its start.
- On `neighboorhood`, 21 loops were accepted instead of 45, and the final position in the map moved by 9 mm.
- Without drops, the live trajectory still equals the offline replay exactly, on all 1129 scans.

### Temperature and memory

**The Pi overheats under a long full load.** It has no fan that the system can see. With the old and new replays back to back it reached 86 °C and slowed itself down. Those runs were left out and repeated, each after cooling to about 60 °C.

The outdoor replay on 4 threads throttled even then, for about half of its length. The old version needed 105.6 s there, against 100.3 s in the first benchmark, which did not throttle. In the real-time replays the Pi stayed at or below 77 °C and did not throttle. The Jetson never passed 52 °C.

The normals need more memory. With the current live config, `mslam` peaked at 84 MB instead of 73 MB on the Pi, and at up to 113 MB instead of 103 MB on the Jetson. The offline replay of `neighboorhood` peaked at 1.4 GB instead of 1.3 GB.

### Updated recommendations

1. Keep the current live config for indoor runs. One thread and `synchronous: false` gave no drops on either board, also at 25W.
2. Use 3 threads or more outdoors. One thread was not measured there, and with 3 threads 1% of the scans already take longer than about 35 ms on the Pi and 42 to 46 ms on the Jetson.
3. Give the Pi a fan if it has to run under full load for more than a minute or two.

### Limits of the second benchmark

- The Jetson's two power modes were measured one after the other, not in turns.
- `neighboorhood` ran once per version and setting. The other offline cases have 1 to 3 unthrottled runs per version, and the fastest run counts.
- The outdoor replays used the outdoor config of the first benchmark. The file in the repository has other keyframe settings since then.
- As before, the sensor data came from recordings, with no LiDAR, camera or viewer connected.

## Third benchmark: saving runs on the Pi 5 (30 December 2026)

The Pi 5 stores the raw sensor data of a run on its SD card without losing a sample and without slowing the SLAM. A power cut during a run costs about the last second of it, because `mslam` syncs the raw data once a second. Before that change it cost 4 to 31 s, or everything in the first 20 s, and our tools then usually refused the file.

### What was measured

`test/bench_runs.py` ran the real `mslam` (preset `pi5`, in Docker) with the replay server and a client that reads what the viewer reads. After each run every sample in `recording.pbscan` was compared with the source.

- Recording: `living-room-with-camera` (LiDAR, IMU, camera, 63 s, 3.5 MB/s). The ten-minute run plays it ten times in a row; it ends where it starts.
- Config: the live config of that day (2 threads, `synchronous: false`). Outdoors: `mslam_neighborhood.jsonc` with `synchronous: false`.
- Card: 128 GB SanDisk, 76 MB/s in a stream, 730 synced 4 KB writes a second.

### Results

| Run with raw data | Raw samples lost | Scans dropped by the SLAM | Time per scan, median / longest | Stop |
|---|---|---|---|---|
| 1 min, without raw data (2 runs) | - | 1 of 1250 | 12 / 28 ms | 1.1 and 1.4 s |
| 1 min (2 runs) | 0 | 1 of 1250 | 12 / 29 ms | 1.1 s |
| 2 times real speed, 7 MB/s | 0 | 1 of 1312 | 13 / 24 ms | 1.2 s |
| 4 times real speed, 14 MB/s | 0 | 358 of 1312 | 14 / 27 ms | 1.0 s |
| 8 times real speed, 28 MB/s | 0 | 863 of 1312 | 15 / 32 ms | 1.1 s |
| 1 min, other programs keep the card busy (2 runs) | 0 | 1 and 3 of 1250 | 21 / 81 ms | 29 and 35 s |
| 10 min, 2.2 GB (before the sync) | 0 | 10 of 13120 | 13 / 45 ms | 38 s |
| Outdoors, 5 min, 2.3 million map points (before the sync) | 0 | 3 of 5954 | 12 / 52 ms | 14 s |

The last two rows were measured before the sync was added. The other runs gave about the same figures before and after it, except Stop at 2 to 8 times real speed: it had taken 2.4 to 3.5 s. Now the data is on the card already.

- **Stop after ten minutes** waited 33 s for the pose graph, which was 60 keyframes behind, and wrote for 5 s.
- **Stop on a busy card** also waits for what the other programs have written (`syncfs()`).
- **40 short runs** of 0.2 to 3 s back to back were all saved and complete. Stop took 0.2 s, at most 0.3 s. Memory, threads and open files did not grow.
- **20 kills** (SIGKILL) on a busy card, 2 to 5 s after Start: what was in the `recording.pbscan` could be read each time. What still waited in memory was lost, and one file was still empty.
- **On a full disk** the run goes on, Stop reports it, and the raw data up to then is readable.

### Power cuts

A power cut during a run leaves only its raw data, because the other files are written at Stop. The cut was simulated: `mslam` wrote to an ext4 of its own in a file, which was shut down without a flush (`EXT4_IOC_SHUTDOWN`) and mounted again. Linux writes new data to the card only after about 30 s, so `mslam` now has the file synced once a second.

| Cut after | Lost without the sync | The file ended | Lost with the sync |
|---|---|---|---|
| 6 s | all of it | empty | 1.2 s |
| 20 s | all of it | empty | 1.1 s |
| 30 s | 21 s | within an entry | 0.2 s |
| 40 s | 11 s | at a whole entry | 1.3 s |
| 50 s | 26 s | within an entry | 0.6 s |
| 60 s | 20 s | within an entry | 0.4 s |
| 75 s | 24 s | within an entry | 0.3 s |
| 90 s | 4 s | within an entry | 0.4 s |
| 120 s | 12 s | within an entry | 0.2 s |

Four more cuts without the sync lost 24 to 31 s, and all four files ended within an entry. Twenty more with it, after 8 to 12 s, lost at most 1.1 s, 0.6 s in the median. Three of the twenty files ended within an entry.

- **The tools read such files now.** They stop before the first damaged entry and warn. Before, `bench_slam` refused a file that ended within an entry, and `playback_publisher` aborted on it. Now `bench_slam --save-run`, `dense_cloud` and `playback_publisher` read those four files and 13 from the cuts with the sync, and every whole scan became a pose.
- **On a busy card a cut costs more.** One sync took 0.2 s on the free card, but up to 13 s while other programs kept writing to it. It runs beside the writing, so no sample was lost meanwhile.
- **While a run is being saved**, eight cuts cost at most 0.4 s of its raw data. Without the sync, five of twelve cost all of it. None of these runs has a `run.json`, so a half-saved run does not pass for a complete one.
- **After a run was saved**, seven cuts lost nothing.

### The log can stop the SLAM

`mslam` writes its log on the SLAM thread. With the log in a file on the busy card, one line took 7.2 s, 481 of 1251 scans were dropped, and the SLAM lost its way. The raw data still had every scan and IMU sample. With the log going through Docker (`json-file`), as deployed, two runs under the same load had no stall.

### Limits of the third benchmark

- The queue and the sync were part of `mslam` then. They are in msensor's `ScanRecorder` now, and that version has not run on the Pi yet. On a Mac, in Docker, the same tests gave the same picture: twelve cuts during a run cost at most 1.0 s, and no sample was lost at 1 to 8 times real speed, on a busy disk, or while the disk stood still for 10 s.
- The sensor data came from recordings, not from a LiDAR.
- Four or five of the simulated power cuts ran at the same time on the one card, with and without the sync.
- The deployed containers kept running. Two of them restarted once a minute because no LiDAR was connected.
- The Pi reached 82 °C in the ten-minute run.
