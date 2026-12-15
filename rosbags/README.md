# ROS 2 Bags — Track 5 (`Track5_F1Tenth.fbx`, ROS 2 Humble SQLite3 `.db3`)

All runs were recorded live from the AutoDRIVE Simulator (`F1TENTH_Track5` and `F1TENTH_Track5_2Cars`) using `ros2 bag record` in ROS 2 Humble (`sqlite3` storage format).

---

## Summary Table

| ROSBag Directory | Test / Configuration | Duration | Size | Total Messages | Best Lap / Result |
|---|---|---:|---:|---:|---|
| [`track5_test1_10laps_20261215_015528/`](track5_test1_10laps_20261215_015528/) | **Test 1 — 1-Car 10-Lap Stability** | `283.8 s` | `22.7 MiB` | `41,240` | **10/10 laps**, best **`28.150 s`**, 0 collisions (`min clr = 0.177 m`, `RMS CTE = 0.106 m`) |
| [`track5_test2_fastest_lap_20261214_234545/`](track5_test2_fastest_lap_20261214_234545/) | **Test 2 — 1-Car Fastest Lap** | `118.7 s` | `11.7 MiB` | `20,223` | **5/5 laps**, best **`20.900 s ★`**, 0 collisions |
| [`track5_2cars_10laps_20261215_002230/`](track5_2cars_10laps_20261215_002230/) | **Bonus — 2-Car Full 10-Lap Race** | `302.0 s` | `10.4 MiB` | `82,120` | **10/10 laps each** — Car 1 best **`28.450 s`**, Car 2 best **`27.300 s`**, 0 collisions |
| [`track5_2cars_20261215_000626/`](track5_2cars_20261215_000626/) | **Bonus — 2-Car 5-Lap Demo Race** | `143.8 s` | `4.5 MiB` | `36,945` | **5/5 laps each** — Car 1 best **`28.400 s`**, Car 2 best **`25.050 s`** (`min gap = 1.951 m`) |

---

## Detailed Topic Breakdown per Bag

### 1. `track5_test1_10laps_20261215_015528/` (`22.7 MiB`, `283.8 s`, `41,240` msgs)
1-car full 10-lap stability run (`track5_pid_test1.yaml`, 0 collisions, 2,136 LiDAR scans):
- `/autodrive/f1tenth_1/lidar` (`sensor_msgs/msg/LaserScan`): `2,136` msgs
- `/autodrive/f1tenth_1/ips` (`geometry_msgs/msg/Point`): `2,136` msgs
- `/autodrive/f1tenth_1/imu` (`sensor_msgs/msg/Imu`): `2,136` msgs
- `/autodrive/f1tenth_1/throttle_command` (`std_msgs/msg/Float32`): `5,668` msgs
- `/autodrive/f1tenth_1/steering_command` (`std_msgs/msg/Float32`): `5,668` msgs
- `/tf` (`tf2_msgs/msg/TFMessage`): `23,496` msgs

### 2. `track5_test2_fastest_lap_20261214_234545/` (`11.7 MiB`, `118.7 s`, `20,223` msgs)
1-car high-speed 5-lap run (`track5_pid_test2.yaml`, fastest lap `20.900 s`, 1,106 LiDAR scans):
- `/autodrive/f1tenth_1/lidar` (`sensor_msgs/msg/LaserScan`): `1,106` msgs
- `/autodrive/f1tenth_1/ips` (`geometry_msgs/msg/Point`): `1,106` msgs
- `/autodrive/f1tenth_1/imu` (`sensor_msgs/msg/Imu`): `1,106` msgs
- `/autodrive/f1tenth_1/throttle_command` (`std_msgs/msg/Float32`): `2,369` msgs
- `/autodrive/f1tenth_1/steering_command` (`std_msgs/msg/Float32`): `2,370` msgs
- `/tf` (`tf2_msgs/msg/TFMessage`): `12,166` msgs

### 3. `track5_2cars_10laps_20261215_002230/` (`10.4 MiB`, `302.0 s`, `82,120` msgs)
2 simultaneous autonomous cars (`f1tenth_1` Black + `f1tenth_2` Cyan) completing **10/10 laps each**:
- `/autodrive/f1tenth_1/ips` (`geometry_msgs/msg/Point`): `3,691` msgs
- `/autodrive/f1tenth_1/imu` (`sensor_msgs/msg/Imu`): `3,691` msgs
- `/autodrive/f1tenth_1/steering_command` (`std_msgs/msg/Float32`): `6,039` msgs
- `/autodrive/f1tenth_1/throttle_command` (`std_msgs/msg/Float32`): `6,039` msgs
- `/autodrive/f1tenth_2/ips` (`geometry_msgs/msg/Point`): `3,694` msgs
- `/autodrive/f1tenth_2/imu` (`sensor_msgs/msg/Imu`): `3,691` msgs
- `/autodrive/f1tenth_2/steering_command` (`std_msgs/msg/Float32`): `5,487` msgs
- `/autodrive/f1tenth_2/throttle_command` (`std_msgs/msg/Float32`): `5,487` msgs
- `/tf` (`tf2_msgs/msg/TFMessage`): `44,301` msgs

### 4. `track5_2cars_20261215_000626/` (`4.5 MiB`, `143.8 s`, `36,945` msgs)
2-car 5-lap showcase run (`min gap = 1.951 m`, 0 collisions):
- `/autodrive/f1tenth_1/ips` (`1,591`), `/imu` (`1,591`), `/steering_command` (`2,869`), `/throttle_command` (`2,869`)
- `/autodrive/f1tenth_2/ips` (`1,592`), `/imu` (`1,591`), `/steering_command` (`2,870`), `/throttle_command` (`2,870`)
- `/tf` (`tf2_msgs/msg/TFMessage`): `19,102` msgs

---

## How to Inspect or Replay Any Bag (ROS 2 Humble)

```bash
# Inspect topics and message statistics
ros2 bag info rosbags/track5_test1_10laps_20261215_015528

# Replay telemetry & LiDAR into RViz2 or PlotJuggler
ros2 bag play rosbags/track5_2cars_10laps_20261215_002230
```
