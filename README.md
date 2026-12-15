# F1TENTH Autonomous Racing — Group 5 (`Track5_F1Tenth.fbx`)

> **YouTube Demo Video:** https://youtu.be/DQJyYNOOk6M

Complete ROS 2 Humble + AutoDRIVE Simulator implementation, evidence logs, videos, and ROSBags for **Group 5 (`Track5_F1Tenth.fbx`)**, covering:
1. **Mapping (SLAM + Exact Map-Frame Grid)**
2. **Global Path Planning (Centering-Weighted Dijkstra)**
3. **Path Smoothing (Douglas-Peucker + PCHIP + Local Safety Refinement)**
4. **Control (Pure Pursuit + Smith Command-History Latency Prediction + Feedforward Speed PID)**
5. **Bonus Multi-Agent Run (2 Autonomous Cars Racing Track 5 Simultaneously for 10 Consecutive Laps)**

---

## Verified Performance Summary

| Test | Laps Completed | All Lap Times (s) | Best Lap | Collisions | Evidence |
|---|---:|---|---:|---:|---|
| **Test 1 — 10-Lap Stability (1 Car, Clean Replay)** | **10 / 10** | `28.450`, `28.300`, `28.300`, `28.500`, `28.500`, `28.200`, `28.300`, `28.300`, **`28.150`**, `28.250` | **`28.150 s`** | **0** (`min clr = 0.177 m`, `RMS CTE = 0.106 m`) | [`evidence/test1_1car_10laps_run.log`](evidence/test1_1car_10laps_run.log) · [`videos/07_control_1car_10laps.mp4`](videos/07_control_1car_10laps.mp4) · [`rosbags/track5_test1_10laps_20261215_015528/`](rosbags/track5_test1_10laps_20261215_015528/) |
| **Test 1 — Initial 10-Lap Run (1 Car)** | **10 / 10** | `28.500`, **`28.250`**, `28.300`, `30.050`, `28.550`, `28.450`, `28.550`, `28.350`, `28.600`, `28.500` | **`28.250 s`** | **0** | [`evidence/test1_run.log`](evidence/test1_run.log) · [`videos/04_control_and_laps.mp4`](videos/04_control_and_laps.mp4) |
| **Test 2 — Fastest Lap (1 Car)** | **5 / 5** | `21.250`, **`20.900 ★`**, `20.950`, `20.950`, `21.000` | **`20.900 s`** | **0** | [`evidence/test2_run.log`](evidence/test2_run.log) · [`rosbags/track5_test2_fastest_lap_20261214_234545/`](rosbags/track5_test2_fastest_lap_20261214_234545/) |
| **Bonus — 2-Car Race (5 Laps)** | **5 / 5 each** | Car 1 (`f1tenth_1`): `28.450`, `28.700`, **`28.400`**, `28.550`, `28.550`<br>Car 2 (`f1tenth_2`): `23.650`, `25.200`, **`25.050`**, `25.100`, `25.150` | **`25.050 s`** / **`28.400 s`** | **0** (`min gap = 1.951 m`) | [`evidence/test_2cars_run.log`](evidence/test_2cars_run.log) · [`videos/05_two_cars_race.mp4`](videos/05_two_cars_race.mp4) |
| **Bonus — 2-Car Full 10-Lap Screencast** | **10 / 10 each** | Car 1 (`f1tenth_1`): `29.650`, `28.650`, `28.600`, `28.500`, `28.500`, `28.550`, `28.500`, **`28.450`**, `28.550`, `44.200`<br>Car 2 (`f1tenth_2`): `27.500`, `27.550`, `27.350`, `27.400`, `27.400`, `27.400`, **`27.300`**, `27.350`, `27.550`, `27.400` | **`27.300 s`** / **`28.450 s`** | **0** | [`evidence/test_2cars_10laps_run.log`](evidence/test_2cars_10laps_run.log) · [`videos/06_screencast_2cars_10laps_hud.mp4`](videos/06_screencast_2cars_10laps_hud.mp4) |

---

## Videos (Showing Speed, Every Lap Time, and Fastest Lap)
- **YouTube Demo Video:** https://youtu.be/DQJyYNOOk6M
- [`videos/01_mapping.mp4`](videos/01_mapping.mp4) — Progressive LiDAR occupancy mapping and zero-drift `0.05 m/px` Track 5 map
- [`videos/02_path_planning.mp4`](videos/02_path_planning.mp4) — Euclidean distance transform wall-clearance field and centering-weighted Dijkstra planning
- [`videos/03_path_smoothing.mp4`](videos/03_path_smoothing.mp4) — Douglas-Peucker simplification + PCHIP spline smoothing and curvature profile comparison
- [`videos/04_control_and_laps.mp4`](videos/04_control_and_laps.mp4) — Telemetry replay showing speed, throttle, steering, **all 10 Test 1 lap times**, and **Test 2 fastest lap (`20.900 s`)**
- [`videos/05_two_cars_race.mp4`](videos/05_two_cars_race.mp4) — 2-car simultaneous race trajectory & inter-vehicle separation (`1.951 m` min gap)
- [`videos/06_screencast_2cars_10laps_hud.mp4`](videos/06_screencast_2cars_10laps_hud.mp4) — Full 1080p live AutoDRIVE Unity recording of **10 laps with 2 cars** overlaid with synced live speed (`m/s`), all 10 lap times, and fastest lap highlights (`27.300 s`, `28.450 s`, `20.900 s`)
- [`videos/07_control_1car_10laps.mp4`](videos/07_control_1car_10laps.mp4) — Complete 1-car **10-lap stability run** (`28.150 s` best, `0.177 m` min wall clearance, `0.106 m` RMS CTE, 0 collisions)

---

## 1. Mapping (10 pts)
- **Exploration (`scripts/slam_explorer.py`):** Reactive Follow-the-Gap + Disparity Extender (`half_w = 0.45 m`, safety bubble `0.48 m`) using a 3-ray minimum filter so thin chicane barrier tips on Track 5 are never blurred. Explored `377.2 m` cleanly and saved `maps/start_pose.json`.
- **Crisp Zero-Drift Mapping (`scripts/build_track5_exact_map.py`, `maps/`):** Built `Track5_Map.pgm` via `slam_toolbox` (`218 × 359 @ 0.05 m/px`), `Track5_FullLidarMap.pgm` from the full-circuit LiDAR occupancy buildup, and a razor-sharp zero-drift `map`-frame occupancy grid `Track5_ExactMap.pgm` (`260 × 400 @ 0.05 m/px`, origin `[-6.5, -10.0, 0]`) rasterized cleanly from Track 5 collider geometry and flood-filled — verified with **`0.0000 m` median error** against live LiDAR scans ([`evidence/track5_exact_check.png`](evidence/track5_exact_check.png)).
- **Virtual Loop Barrier (`scripts/make_walled_map.py`):** Added virtual start/finish and inner C-island planning barriers in [`maps/Track5_ExactMap_clean_walled.pgm`](maps/Track5_ExactMap_clean_walled.pgm) so global planning traverses the entire circuit loop.

![Track 5 Crisp Map & Live LiDAR Verification](evidence/track5_exact_check.png)

## 2. Global Path Planning (10 pts)
- **Implementation (`code/global_planner_node.py`):**
  - Inflates occupied and unknown cells by `robot_radius = 0.40 m`.
  - Computes distance-to-obstacle map via Euclidean Distance Transform and applies a centering penalty `centering_weight / (dist_cells + 0.1)` (`centering_weight = 14.0`) to 8-connected Dijkstra transitions.
  - Plans from `(0.650, 7.660)` to `(-0.650, 7.660)` yielding `676` raw waypoints in [`waypoints/raw_path.csv`](waypoints/raw_path.csv).

## 3. Path Smoothing (10 pts)
- **Implementation (`code/path_smoother_node.py`):**
  - Simplifies staircase Dijkstra points with Douglas-Peucker (`simplify_epsilon = 0.15 m`).
  - Interpolates with `scipy.interpolate.PchipInterpolator` (`points_per_meter = 10.0`) to guarantee $C^1$ monotonicity without polynomial overshoot.
  - Iteratively refines any points violating `safety_radius = 0.18 m`, producing `386` waypoints in [`waypoints/smoothed_path.csv`](waypoints/smoothed_path.csv) (closed cleanly across the start/finish bridge to `398` points with only a `3°` joint kink).
- **Evidence Plot:** [`evidence/track5_path_comparison.png`](evidence/track5_path_comparison.png)

## 4. Control & 2-Car Multi-Agent Extension (10 pts + Bonus)
- **Steering & Latency Compensation (`code/pid_controller_node.py`):**
  - Cross-correlation of `/imu` yaw rate vs `/autodrive/f1tenth_1/steering_command` measured a **`~0.35–0.45 s` round-trip bridge + actuator transport delay** and `~8.3 Hz` `/ips` updates.
  - Implemented **Smith command-history forward prediction** (`pipeline_delay_sec = 0.35 s` + `pose_age`, sub-stepped across recent steering history in `_lookup_steer_at`) paired with Pure Pursuit (`wheelbase_m = 0.33`, `min_lookahead_m = 0.80–0.85`, `max_steering_rate = 10.0`).
  - Measured RMS cross-track error is `0.115 m` (Test 1) and `0.126 m` (Test 2 at `~1.83 m/s` median speed).
- **Longitudinal Speed Control:**
  - Curvature-lookahead velocity profiling (`speed_lookahead_m = 1.0`, `curvature_gain = 0.8`) paired with calibrated throttle feedforward (`0.056–0.058` per m/s) and positive `min_throttle` (`0.055–0.070`) eliminates low-speed `STALE_TIMEOUT` stall lockups.
- **2-Car Multi-Agent Track 5 Setup:**
  - Unity Editor scene builder [`code/unity_scripts/SetupTrack5_2Cars.cs`](code/unity_scripts/SetupTrack5_2Cars.cs) + [`code/autodrive_f1tenth_2cars/`](code/autodrive_f1tenth_2cars/) extends the AutoDRIVE ROS 2 bridge for simultaneous `f1tenth_1` (`V1`) and `f1tenth_2` (`V2`) control and TF broadcasting.

---

## ROSBags (10 pts)
Detailed per-topic message breakdowns and ROS 2 replay commands are documented in [`rosbags/README.md`](rosbags/README.md):

| ROSBag | Duration | Size | Total Msgs | Key Topics Recorded | Result |
|---|---:|---:|---:|---|---|
| [`rosbags/track5_test1_10laps_20261215_015528/`](rosbags/track5_test1_10laps_20261215_015528/) | `283.8 s` | `22.7 MiB` | `41,240` | `/lidar` (`2,136`), `/ips`, `/imu`, `/throttle_command`, `/steering_command`, `/tf` | **1-car 10/10 laps**, best **`28.150 s`**, 0 collisions |
| [`rosbags/track5_test2_fastest_lap_20261214_234545/`](rosbags/track5_test2_fastest_lap_20261214_234545/) | `118.7 s` | `11.7 MiB` | `20,223` | `/lidar` (`1,106`), `/ips`, `/imu`, `/throttle_command`, `/steering_command`, `/tf` | **5/5 laps**, fastest **`20.900 s`**, 0 collisions |
| [`rosbags/track5_2cars_10laps_20261215_002230/`](rosbags/track5_2cars_10laps_20261215_002230/) | `302.0 s` | `10.4 MiB` | `82,120` | Dual-car (`f1tenth_1` & `f1tenth_2`) `/ips`, `/imu`, `/throttle_command`, `/steering_command`, `/tf` | **2 cars × 10/10 laps**, 0 collisions |
| [`rosbags/track5_2cars_20261215_000626/`](rosbags/track5_2cars_20261215_000626/) | `143.8 s` | `4.5 MiB` | `36,945` | Dual-car `/ips`, `/imu`, `/throttle_command`, `/steering_command`, `/tf` | **2 cars × 5/5 laps**, `1.951 m` min gap |
