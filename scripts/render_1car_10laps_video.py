#!/usr/bin/env python3
"""Render videos/07_control_1car_10laps.mp4 from the full 1-car 10-lap rosbag."""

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

PROJ = "/home/user/.gemini/antigravity/scratch/f1tenth_track5_project"
BAG = os.path.join(PROJ, "rosbags", "track5_test1_10laps_20261215_015528", "track5_test1_10laps_20261215_015528_0.db3")
OUT = os.path.join(PROJ, "videos", "07_control_1car_10laps.mp4")

LAPS = [28.450, 28.300, 28.300, 28.500, 28.500, 28.200, 28.300, 28.300, 28.150, 28.250]


def parse_imu_yaw(blob):
    slen = struct.unpack_from("<I", blob, 12)[0]
    off = 4 + ((16 + slen - 4 + 7) & ~7)
    qx, qy, qz, qw = struct.unpack_from("<dddd", blob, off)
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def main():
    with open(os.path.join(PROJ, "maps", "Track5_ExactMap_clean_walled.yaml")) as f:
        mcfg = yaml.safe_load(f)
    img = np.array(Image.open(os.path.join(PROJ, "maps", mcfg["image"])))
    res = float(mcfg["resolution"])
    ox, oy = float(mcfg["origin"][0]), float(mcfg["origin"][1])
    h, w = img.shape
    extent = [ox, ox + w * res, oy, oy + h * res]

    with open(os.path.join(PROJ, "waypoints", "smoothed_path.csv")) as f:
        r = csv.reader(f); next(r)
        sm = np.array([(float(row[1]), float(row[2])) for row in r])

    conn = sqlite3.connect(f"file:{BAG}?mode=ro", uri=True)
    cur = conn.cursor()
    topics = {n: tid for tid, n in cur.execute("SELECT id, name FROM topics")}

    ips_rows = cur.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/autodrive/f1tenth_1/ips"],)).fetchall()
    t0 = ips_rows[0][0]
    ips = np.array([((t - t0) / 1e9, *struct.unpack_from("<ddd", d, 4)[:2]) for t, d in ips_rows])
    imus = np.array([((t - t0) / 1e9, parse_imu_yaw(d)) for t, d in cur.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/autodrive/f1tenth_1/imu"],))])
    thrs = np.array([((t - t0) / 1e9, struct.unpack_from("<f", d, 4)[0]) for t, d in cur.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/autodrive/f1tenth_1/throttle_command"],))])
    strs = np.array([((t - t0) / 1e9, struct.unpack_from("<f", d, 4)[0]) for t, d in cur.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/autodrive/f1tenth_1/steering_command"],))])
    conn.close()

    spds = np.zeros(len(ips))
    for i in range(1, len(ips)):
        dt = max(1e-3, ips[i, 0] - ips[i - 1, 0])
        spds[i] = min(3.2, math.hypot(ips[i, 1] - ips[i - 1, 1], ips[i, 2] - ips[i - 1, 2]) / dt)
    spds = np.convolve(spds, np.ones(5) / 5.0, mode="same")
    lap_cum = np.cumsum(LAPS)

    tmp = tempfile.mkdtemp(prefix="vid_1c10_")
    n_frames = 360
    picks = np.linspace(0, len(ips) - 1, n_frames, dtype=int)

    fig = plt.figure(figsize=(13.6, 7.6), dpi=100)
    gs = fig.add_gridspec(2, 2, width_ratios=[1.12, 1.0], height_ratios=[0.95, 1.05])
    ax_map = fig.add_subplot(gs[:, 0])
    ax_tel = fig.add_subplot(gs[0, 1])
    ax_tbl = fig.add_subplot(gs[1, 1])

    for f_i, idx in enumerate(picks):
        t = ips[idx, 0]
        x, y = ips[idx, 1], ips[idx, 2]
        yaw = imus[int(np.argmin(np.abs(imus[:, 0] - t))), 1]

        ax_map.clear(); ax_tel.clear(); ax_tbl.clear()
        ax_map.imshow(img, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255)
        ax_map.plot(sm[:, 0], sm[:, 1], "g--", lw=1.1, alpha=0.65, label="PCHIP Reference")
        ax_map.plot(ips[: idx + 1, 1], ips[: idx + 1, 2], "r-", lw=1.2, alpha=0.85, label="Driven Path (All 10 Laps)")
        ax_map.quiver(x, y, math.cos(yaw), math.sin(yaw), color="blue", scale=11, width=0.013, zorder=6)
        ax_map.legend(loc="lower left", fontsize=8)
        ax_map.set_title(f"Test 1 Full 10-Lap Run | t = {t:5.1f} s | v = {spds[idx]:.2f} m/s")
        ax_map.set_xlabel("X (m)"); ax_map.set_ylabel("Y (m)"); ax_map.set_aspect("equal")

        wmask = (ips[:, 0] <= t) & (ips[:, 0] >= max(0.0, t - 30.0))
        ax_tel.plot(ips[wmask, 0], spds[wmask], "b-", lw=1.7, label="Speed (m/s)")
        stmask = (strs[:, 0] <= t) & (strs[:, 0] >= max(0.0, t - 30.0))
        ax_tel.plot(strs[stmask, 0], strs[stmask, 1], "m-", lw=1.0, alpha=0.8, label="Steering (norm)")
        thmask = (thrs[:, 0] <= t) & (thrs[:, 0] >= max(0.0, t - 30.0))
        ax_tel.plot(thrs[thmask, 0], thrs[thmask, 1] * 10.0, "g-", lw=1.1, alpha=0.85, label="Throttle x10")
        ax_tel.set_xlim(max(0.0, t - 30.0), max(30.0, t + 0.5))
        ax_tel.set_ylim(-1.0, 2.5)
        ax_tel.grid(True, alpha=0.3)
        ax_tel.legend(loc="upper left", fontsize=8)
        ax_tel.set_title("Speed & Control Commands (RMS CTE: 0.106 m | Min Wall Clr: 0.177 m)")
        ax_tel.set_xlabel("Time (s)")

        ax_tbl.axis("off")
        done = int(np.sum(lap_cum <= t + 0.4))
        best_so_far = min(LAPS[:done]) if done > 0 else None
        lines = [
            f"TEST 1 (1 CAR, 10 LAPS, 0 COLLISIONS) — {done}/10 LAPS",
            "──────────────────────────────────────────────────",
        ]
        for row in range(5):
            i1 = row; i2 = row + 5
            s1 = f"Lap {i1+1:2d}: {LAPS[i1]:6.3f}s" + ("★" if (i1 < done and abs(LAPS[i1] - best_so_far) < 1e-4) else " ") if i1 < done else f"Lap {i1+1:2d}:   ---   "
            s2 = f"Lap {i2+1:2d}: {LAPS[i2]:6.3f}s" + ("★" if (i2 < done and abs(LAPS[i2] - best_so_far) < 1e-4) else " ") if i2 < done else f"Lap {i2+1:2d}:   ---   "
            lines.append(f"  {s1}     |     {s2}")
        lines.append("──────────────────────────────────────────────────")
        btxt = f"{best_so_far:.3f} s" if best_so_far else "---"
        lines.append(f"  Test 1 Best Lap: {btxt}   |   Test 2 Fastest Lap: 20.900 s ★")
        ax_tbl.text(0.02, 0.95, "\n".join(lines), va="top", ha="left", family="monospace", fontsize=9.2,
                    bbox=dict(boxstyle="round,pad=0.5", facecolor="#f4f6f8", edgecolor="#333"))

        fig.suptitle("Test 1 Complete 10-Lap Stability Validation (Track 5, Zero Collisions)", fontsize=13, fontweight="bold")
        plt.tight_layout()
        fig.savefig(os.path.join(tmp, f"frame_{f_i:04d}.png"))
    plt.close(fig)

    subprocess.run([
        "ffmpeg", "-y", "-framerate", "20",
        "-i", os.path.join(tmp, "frame_%04d.png"),
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
        OUT,
    ], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    shutil.rmtree(tmp)
    print("Saved", OUT)


if __name__ == "__main__":
    main()
