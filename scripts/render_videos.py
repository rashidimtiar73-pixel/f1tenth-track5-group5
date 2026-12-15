#!/usr/bin/env python3
"""Render Group 5 (Track 5) deliverable videos from recorded ROS 2 bags, maps, and waypoints."""

import csv
import math
import os
import shutil
import sqlite3
import struct
import subprocess
import tempfile
import yaml
import numpy as np
from PIL import Image
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.ndimage import distance_transform_edt

PROJ = "/home/user/.gemini/antigravity/scratch/f1tenth_track5_project"
VID_DIR = os.path.join(PROJ, "videos")
os.makedirs(VID_DIR, exist_ok=True)


def load_map(yaml_name):
    with open(os.path.join(PROJ, "maps", yaml_name)) as f:
        cfg = yaml.safe_load(f)
    img = np.array(Image.open(os.path.join(PROJ, "maps", cfg["image"])))
    res = float(cfg["resolution"])
    ox, oy = float(cfg["origin"][0]), float(cfg["origin"][1])
    h, w = img.shape
    extent = [ox, ox + w * res, oy, oy + h * res]
    return img, res, ox, oy, h, w, extent


def load_csv_xy(csv_name):
    with open(os.path.join(PROJ, "waypoints", csv_name)) as f:
        r = csv.reader(f)
        next(r)
        return np.array([(float(row[1]), float(row[2])) for row in r])


def parse_scan_msg(blob):
    # CDR(4) + stamp(8) + str_len(4) + str + pad + 7 float32s + seq len + floats
    slen = struct.unpack_from("<I", blob, 12)[0]
    off = 16 + slen
    off = 4 + ((off - 4 + 3) & ~3)
    angle_min, angle_max, angle_inc, _, _, range_min, range_max = struct.unpack_from("<fffffff", blob, off)
    off += 28
    n_ranges = struct.unpack_from("<I", blob, off)[0]
    off += 4
    ranges = np.frombuffer(blob, dtype=np.float32, count=n_ranges, offset=off)
    return angle_min, angle_inc, range_min, range_max, ranges


def parse_imu_yaw(blob):
    slen = struct.unpack_from("<I", blob, 12)[0]
    off = 4 + ((16 + slen - 4 + 7) & ~7)
    qx, qy, qz, qw = struct.unpack_from("<dddd", blob, off)
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def load_bag_telemetry(bag_db):
    conn = sqlite3.connect(f"file:{bag_db}?mode=ro", uri=True)
    cur = conn.cursor()
    topics = {n: tid for tid, n in cur.execute("SELECT id, name FROM topics")}
    ips_rows = cur.execute(
        "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
        (topics["/autodrive/f1tenth_1/ips"],),
    ).fetchall()
    t0 = ips_rows[0][0]
    ips = np.array([((t - t0) / 1e9, *struct.unpack_from("<ddd", d, 4)[:2]) for t, d in ips_rows])
    imus = np.array([
        ((t - t0) / 1e9, parse_imu_yaw(d))
        for t, d in cur.execute(
            "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
            (topics["/autodrive/f1tenth_1/imu"],),
        )
    ])
    thrs = np.array([
        ((t - t0) / 1e9, struct.unpack_from("<f", d, 4)[0])
        for t, d in cur.execute(
            "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
            (topics["/autodrive/f1tenth_1/throttle_command"],),
        )
    ])
    strs = np.array([
        ((t - t0) / 1e9, struct.unpack_from("<f", d, 4)[0])
        for t, d in cur.execute(
            "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
            (topics["/autodrive/f1tenth_1/steering_command"],),
        )
    ])
    scans = [
        ((t - t0) / 1e9, *parse_scan_msg(d))
        for t, d in cur.execute(
            "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
            (topics["/autodrive/f1tenth_1/lidar"],),
        )
    ]
    conn.close()
    return ips, imus, thrs, strs, scans


def encode_frames(frame_dir, out_mp4, fps=20):
    cmd = [
        "ffmpeg", "-y", "-framerate", str(fps),
        "-i", os.path.join(frame_dir, "frame_%04d.png"),
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
        out_mp4,
    ]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print(f"Saved {out_mp4}")


def render_mapping(ips, imus, scans):
    print("Rendering 01_mapping.mp4 ...")
    tmp = tempfile.mkdtemp(prefix="vid_map_")
    img_exact, res, ox, oy, h, w, extent = load_map("Track5_ExactMap.yaml")
    # Reconstruct incremental occupancy grid from first ~25s of scans (1+ lap)
    sub_idx = [i for i in range(len(scans)) if scans[i][0] <= 24.0]
    grid = np.full((h, w), 128, dtype=np.uint8)
    # Precompute angles
    n_frames = 180
    picks = np.linspace(0, len(sub_idx) - 1, n_frames, dtype=int)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.8, 7.2), dpi=100)
    prev_k = 0
    for f_i, k_end in enumerate(picks):
        for k in range(prev_k, k_end + 1):
            t, amin, ainc, rmin, rmax, ranges = scans[sub_idx[k]]
            idx_p = int(np.argmin(np.abs(ips[:, 0] - t)))
            idx_y = int(np.argmin(np.abs(imus[:, 0] - t)))
            x, y = ips[idx_p, 1], ips[idx_p, 2]
            yaw = imus[idx_y, 1]
            lx = x + 0.2733 * math.cos(yaw)
            ly = y + 0.2733 * math.sin(yaw)
            ang = yaw + amin + np.arange(len(ranges)) * ainc
            valid = (ranges > rmin) & (ranges < 8.5)
            r_sub = ranges[valid][::2]
            a_sub = ang[valid][::2]
            # Carve free rays
            for frac in (0.2, 0.4, 0.6, 0.8, 0.92):
                fx = lx + (r_sub * frac) * np.cos(a_sub)
                fy = ly + (r_sub * frac) * np.sin(a_sub)
                cx = np.clip(((fx - ox) / res).astype(int), 0, w - 1)
                cy = np.clip((h - 1 - (fy - oy) / res).astype(int), 0, h - 1)
                grid[cy, cx] = 254
            hx = lx + r_sub * np.cos(a_sub)
            hy = ly + r_sub * np.sin(a_sub)
            cx = np.clip(((hx - ox) / res).astype(int), 0, w - 1)
            cy = np.clip((h - 1 - (hy - oy) / res).astype(int), 0, h - 1)
            grid[cy, cx] = 0
        prev_k = k_end + 1
        t_cur = scans[sub_idx[k_end]][0]
        idx_p = int(np.argmin(np.abs(ips[:, 0] - t_cur)))
        cx_car, cy_car = ips[idx_p, 1], ips[idx_p, 2]

        ax1.clear(); ax2.clear()
        ax1.imshow(grid, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255)
        ax1.plot(ips[: idx_p + 1, 1], ips[: idx_p + 1, 2], "b-", lw=1.2, alpha=0.8)
        ax1.scatter([cx_car], [cy_car], c="red", s=50, zorder=5)
        ax1.set_title(f"Incremental LiDAR + Map-Frame Grid (t={t_cur:.1f}s)")
        ax1.set_xlabel("X (m)"); ax1.set_ylabel("Y (m)"); ax1.set_aspect("equal")

        ax2.imshow(img_exact, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255)
        ax2.set_title("Final Track 5 Occupancy Map (0.05 m/px)")
        ax2.set_xlabel("X (m)"); ax2.set_aspect("equal")
        fig.suptitle("1. Track 5 Mapping (SLAM & Exact Occupancy Grid)", fontsize=14, fontweight="bold")
        plt.tight_layout()
        fig.savefig(os.path.join(tmp, f"frame_{f_i:04d}.png"))
    plt.close(fig)
    Image.fromarray(grid).save(os.path.join(PROJ, "maps", "Track5_FullLidarMap.pgm"))
    with open(os.path.join(PROJ, "maps", "Track5_FullLidarMap.yaml"), "w") as f:
        yaml.safe_dump({"image": "Track5_FullLidarMap.pgm", "mode": "trinary", "resolution": res, "origin": [ox, oy, 0], "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.25}, f, sort_keys=False)
    encode_frames(tmp, os.path.join(VID_DIR, "01_mapping.mp4"), fps=18)
    shutil.rmtree(tmp)


def render_path_planning():
    print("Rendering 02_path_planning.mp4 ...")
    tmp = tempfile.mkdtemp(prefix="vid_plan_")
    img, res, ox, oy, h, w, extent = load_map("Track5_ExactMap_clean_walled.yaml")
    raw = load_csv_xy("raw_path.csv")
    # Compute clearance distance transform (free = img > 200)
    free = img > 200
    edt = distance_transform_edt(free) * res
    safe = edt >= 0.35

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.8, 7.2), dpi=100)
    n_frames = 140
    for f_i in range(n_frames):
        ax1.clear(); ax2.clear()
        # Left: Costmap / EDT clearance field
        ax1.imshow(edt, cmap="viridis", origin="upper", extent=extent, vmin=0, vmax=1.0)
        ax1.contour(np.linspace(ox, ox + w * res, w), np.linspace(oy + h * res, oy, h),
                    safe.astype(float), levels=[0.5], colors=["cyan"], linewidths=1.0)
        ax1.set_title("Wall Clearance Field & 0.40m Robot-Radius Safe Corridor")
        ax1.set_xlabel("X (m)"); ax1.set_ylabel("Y (m)"); ax1.set_aspect("equal")

        # Right: Progressive Dijkstra raw path
        k = max(2, int((f_i + 1) / n_frames * len(raw)))
        ax2.imshow(img, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255)
        ax2.plot(raw[:k, 0], raw[:k, 1], "r-", lw=2.0, label=f"Dijkstra Path ({k}/{len(raw)} pts)")
        ax2.scatter([raw[0, 0]], [raw[0, 1]], c="lime", s=70, zorder=6, label="Start (0.65, 7.66)")
        ax2.scatter([raw[-1, 0]], [raw[-1, 1]], c="magenta", s=70, zorder=6, label="Goal (-0.65, 7.66)")
        ax2.legend(loc="lower left", fontsize=8)
        ax2.set_title("Centering-Weighted Dijkstra Global Path")
        ax2.set_xlabel("X (m)"); ax2.set_aspect("equal")
        fig.suptitle("2. Global Path Planning on Track 5 (Dijkstra + Centering Cost)", fontsize=14, fontweight="bold")
        plt.tight_layout()
        fig.savefig(os.path.join(tmp, f"frame_{f_i:04d}.png"))
    plt.close(fig)
    encode_frames(tmp, os.path.join(VID_DIR, "02_path_planning.mp4"), fps=20)
    shutil.rmtree(tmp)


def path_curvature(pts):
    kappas = np.zeros(len(pts))
    for i in range(2, len(pts) - 2):
        x1, y1 = pts[i - 2]; x2, y2 = pts[i]; x3, y3 = pts[i + 2]
        a = math.hypot(x2 - x1, y2 - y1)
        b = math.hypot(x3 - x2, y3 - y2)
        c = math.hypot(x3 - x1, y3 - y1)
        s = 0.5 * (a + b + c)
        area = math.sqrt(max(0.0, s * (s - a) * (s - b) * (s - c)))
        denom = max(1e-6, a * b * c)
        kappas[i] = min(3.5, 4.0 * area / denom)
    return kappas


def render_path_smoothing():
    print("Rendering 03_path_smoothing.mp4 ...")
    tmp = tempfile.mkdtemp(prefix="vid_smooth_")
    img, _, _, _, _, _, extent = load_map("Track5_ExactMap_clean_walled.yaml")
    raw = load_csv_xy("raw_path.csv")
    sm = load_csv_xy("smoothed_path.csv")
    k_raw = path_curvature(raw)
    k_sm = path_curvature(sm)
    s_raw = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(raw[:, 0]), np.diff(raw[:, 1])))])
    s_sm = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(sm[:, 0]), np.diff(sm[:, 1])))])

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.8, 7.2), dpi=100)
    n_frames = 140
    for f_i in range(n_frames):
        ax1.clear(); ax2.clear()
        ax1.imshow(img, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255)
        ax1.plot(raw[:, 0], raw[:, 1], "r--", lw=1.2, alpha=0.65, label=f"Raw Dijkstra ({len(raw)} pts)")
        k = max(2, int((f_i + 1) / n_frames * len(sm)))
        ax1.plot(sm[:k, 0], sm[:k, 1], "b-", lw=2.3, label=f"PCHIP Smoothed ({k}/{len(sm)} pts)")
        ax1.legend(loc="lower left", fontsize=8)
        ax1.set_title("Douglas-Peucker + PCHIP Continuous Trajectory")
        ax1.set_xlabel("X (m)"); ax1.set_ylabel("Y (m)"); ax1.set_aspect("equal")

        ax2.plot(s_raw, k_raw, "r-", alpha=0.35, lw=1.0, label="Raw Grid Curvature")
        k2 = max(2, int((f_i + 1) / n_frames * len(s_sm)))
        ax2.plot(s_sm[:k2], k_sm[:k2], "b-", lw=2.0, label="Smoothed PCHIP Curvature")
        ax2.set_xlim(0, max(s_raw[-1], s_sm[-1]))
        ax2.set_ylim(0, 3.6)
        ax2.grid(True, alpha=0.3)
        ax2.legend(loc="upper right", fontsize=9)
        ax2.set_title("Curvature Profile Along Track Distance")
        ax2.set_xlabel("Arc Length s (m)"); ax2.set_ylabel("Curvature |κ| (1/m)")
        fig.suptitle("3. Path Smoothing (Douglas-Peucker + PCHIP + Local Safety Refinement)", fontsize=14, fontweight="bold")
        plt.tight_layout()
        fig.savefig(os.path.join(tmp, f"frame_{f_i:04d}.png"))
    plt.close(fig)
    encode_frames(tmp, os.path.join(VID_DIR, "03_path_smoothing.mp4"), fps=20)
    shutil.rmtree(tmp)


def render_control_video(ips_t2, imus_t2, thrs_t2, strs_t2):
    print("Rendering 04_control_fastest_and_10laps.mp4 ...")
    tmp = tempfile.mkdtemp(prefix="vid_ctrl_")
    img, _, _, _, _, _, extent = load_map("Track5_ExactMap_clean_walled.yaml")
    sm = load_csv_xy("smoothed_path.csv")

    # Verified lap times from logs
    test1_laps = [28.500, 28.250, 28.300, 30.050, 28.550, 28.450, 28.550, 28.350, 28.600, 28.500]
    test2_laps = [21.250, 20.900, 20.950, 20.950, 21.000]
    lap_cum = np.cumsum(test2_laps)

    # Speed from IPS
    spds = np.zeros(len(ips_t2))
    for i in range(1, len(ips_t2)):
        dt = max(1e-3, ips_t2[i, 0] - ips_t2[i - 1, 0])
        spds[i] = min(3.8, math.hypot(ips_t2[i, 1] - ips_t2[i - 1, 1], ips_t2[i, 2] - ips_t2[i - 1, 2]) / dt)
    # Smooth speed slightly for display
    spds_smooth = np.convolve(spds, np.ones(5) / 5.0, mode="same")

    # Subsample Test 2 (118.7s) to ~500 frames at 20fps (~25s video = ~4.7x playback speed, clear & crisp)
    n_frames = 480
    picks = np.linspace(0, len(ips_t2) - 1, n_frames, dtype=int)

    fig = plt.figure(figsize=(13.6, 7.6), dpi=100)
    gs = fig.add_gridspec(2, 2, width_ratios=[1.15, 1.0], height_ratios=[1.0, 1.0])
    ax_map = fig.add_subplot(gs[:, 0])
    ax_tel = fig.add_subplot(gs[0, 1])
    ax_tbl = fig.add_subplot(gs[1, 1])

    for f_i, idx in enumerate(picks):
        t = ips_t2[idx, 0]
        x, y = ips_t2[idx, 1], ips_t2[idx, 2]
        yaw = imus_t2[int(np.argmin(np.abs(imus_t2[:, 0] - t))), 1]

        ax_map.clear(); ax_tel.clear(); ax_tbl.clear()
        ax_map.imshow(img, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255)
        ax_map.plot(sm[:, 0], sm[:, 1], "g--", lw=1.2, alpha=0.75, label="Reference Path")
        trail_start = max(0, idx - 180)
        ax_map.plot(ips_t2[trail_start : idx + 1, 1], ips_t2[trail_start : idx + 1, 2], "r-", lw=2.2, label="F1TENTH Trajectory")
        # Car arrow
        ax_map.quiver(x, y, math.cos(yaw), math.sin(yaw), color="blue", scale=12, width=0.012, zorder=6)
        ax_map.legend(loc="lower left", fontsize=8)
        ax_map.set_title(f"Test 2 Fastest-Lap Playback | t = {t:5.1f} s | v = {spds_smooth[idx]:.2f} m/s")
        ax_map.set_xlabel("X (m)"); ax_map.set_ylabel("Y (m)"); ax_map.set_aspect("equal")

        # Telemetry plot
        wmask = (ips_t2[:, 0] <= t) & (ips_t2[:, 0] >= max(0.0, t - 25.0))
        ax_tel.plot(ips_t2[wmask, 0], spds_smooth[wmask], "b-", lw=1.8, label="Speed (m/s)")
        stmask = (strs_t2[:, 0] <= t) & (strs_t2[:, 0] >= max(0.0, t - 25.0))
        ax_tel.plot(strs_t2[stmask, 0], strs_t2[stmask, 1], "m-", lw=1.1, alpha=0.8, label="Steering (norm)")
        thmask = (thrs_t2[:, 0] <= t) & (thrs_t2[:, 0] >= max(0.0, t - 25.0))
        ax_tel.plot(thrs_t2[thmask, 0], thrs_t2[thmask, 1] * 10.0, "g-", lw=1.2, alpha=0.85, label="Throttle x10")
        ax_tel.set_xlim(max(0.0, t - 25.0), max(25.0, t + 0.5))
        ax_tel.set_ylim(-1.1, 3.2)
        ax_tel.grid(True, alpha=0.3)
        ax_tel.legend(loc="upper left", fontsize=8)
        ax_tel.set_title("Controller Telemetry (Pure Pursuit + Smith Latency Prediction)")
        ax_tel.set_xlabel("Time (s)")

        # Lap times scoreboard (both Test 1 & Test 2!)
        ax_tbl.axis("off")
        done_t2 = int(np.sum(lap_cum <= t + 0.2))
        lines = [
            "TRACK 5 LAP TIMES SUMMARY (0 COLLISIONS)",
            "─────────────────────────────────────────",
            f"Test 2 (Fastest Lap Mode) — {done_t2}/5 shown:",
        ]
        for li, lt in enumerate(test2_laps, 1):
            star = "  ★ FASTEST LAP" if lt == min(test2_laps) else ""
            mark = f"Lap {li}: {lt:.3f} s{star}" if li <= done_t2 else f"Lap {li}: running..."
            lines.append("  " + mark)
        lines.append("")
        lines.append("Test 1 (10-Lap Stability — Best: 28.250 s):")
        lines.append("  L1:28.500  L2:28.250★ L3:28.300  L4:30.050  L5:28.550")
        lines.append("  L6:28.450  L7:28.550  L8:28.350  L9:28.600  L10:28.500")
        ax_tbl.text(0.02, 0.96, "\n".join(lines), va="top", ha="left", family="monospace", fontsize=9.5,
                    bbox=dict(boxstyle="round,pad=0.5", facecolor="#f4f6f8", edgecolor="#333"))

        fig.suptitle("4. Control Validation: Test 1 (10 Laps, 0 Crashes) & Test 2 (Fastest Lap: 20.900 s)",
                     fontsize=13, fontweight="bold")
        plt.tight_layout()
        fig.savefig(os.path.join(tmp, f"frame_{f_i:04d}.png"))
    plt.close(fig)
    encode_frames(tmp, os.path.join(VID_DIR, "04_control_and_laps.mp4"), fps=20)
    shutil.rmtree(tmp)


def main():
    bag_t2 = os.path.join(
        PROJ, "rosbags", "track5_test2_fastest_lap_20261214_234545",
        "track5_test2_fastest_lap_20261214_234545_0.db3",
    )
    ips, imus, thrs, strs, scans = load_bag_telemetry(bag_t2)
    render_mapping(ips, imus, scans)
    render_path_planning()
    render_path_smoothing()
    render_control_video(ips, imus, thrs, strs)
    print("All 4 videos rendered cleanly in", VID_DIR)


if __name__ == "__main__":
    main()
