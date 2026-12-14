#!/usr/bin/env python3
"""Render videos/05_two_cars_race.mp4 from the recorded 2-car Track 5 rosbag."""

import math
import os
import shutil
import sqlite3
import struct
import subprocess
import tempfile
import csv
import yaml
import numpy as np
from PIL import Image
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

PROJ = "/home/user/.gemini/antigravity/scratch/f1tenth_track5_project"
BAG = os.path.join(PROJ, "rosbags", "track5_2cars_20261215_000626", "track5_2cars_20261215_000626_0.db3")
OUT = os.path.join(PROJ, "videos", "05_two_cars_race.mp4")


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

    ips1_rows = cur.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/autodrive/f1tenth_1/ips"],)).fetchall()
    t0 = ips1_rows[0][0]
    ips1 = np.array([((t - t0) / 1e9, *struct.unpack_from("<ddd", d, 4)[:2]) for t, d in ips1_rows])
    ips2 = np.array([((t - t0) / 1e9, *struct.unpack_from("<ddd", d, 4)[:2]) for t, d in cur.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/autodrive/f1tenth_2/ips"],))])
    imu1 = np.array([((t - t0) / 1e9, parse_imu_yaw(d)) for t, d in cur.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/autodrive/f1tenth_1/imu"],))])
    imu2 = np.array([((t - t0) / 1e9, parse_imu_yaw(d)) for t, d in cur.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/autodrive/f1tenth_2/imu"],))])
    conn.close()

    c1_laps = [28.450, 28.700, 28.400, 28.550, 28.550]
    c2_laps = [23.650, 25.200, 25.050, 25.100, 25.150]
    c1_cum = np.cumsum(c1_laps)
    c2_cum = np.cumsum(c2_laps)

    x2i = np.interp(ips1[:, 0], ips2[:, 0], ips2[:, 1])
    y2i = np.interp(ips1[:, 0], ips2[:, 0], ips2[:, 2])
    sep = np.hypot(ips1[:, 1] - x2i, ips1[:, 2] - y2i)

    tmp = tempfile.mkdtemp(prefix="vid_2cars_")
    n_frames = 440
    picks = np.linspace(0, len(ips1) - 1, n_frames, dtype=int)

    fig = plt.figure(figsize=(13.6, 7.6), dpi=100)
    gs = fig.add_gridspec(2, 2, width_ratios=[1.15, 1.0], height_ratios=[1.0, 1.0])
    ax_map = fig.add_subplot(gs[:, 0])
    ax_sep = fig.add_subplot(gs[0, 1])
    ax_tbl = fig.add_subplot(gs[1, 1])

    for f_i, idx1 in enumerate(picks):
        t = ips1[idx1, 0]
        idx2 = int(np.argmin(np.abs(ips2[:, 0] - t)))
        x1, y1 = ips1[idx1, 1], ips1[idx1, 2]
        x2, y2 = ips2[idx2, 1], ips2[idx2, 2]
        yaw1 = imu1[int(np.argmin(np.abs(imu1[:, 0] - t))), 1]
        yaw2 = imu2[int(np.argmin(np.abs(imu2[:, 0] - t))), 1]

        ax_map.clear(); ax_sep.clear(); ax_tbl.clear()
        ax_map.imshow(img, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255)
        ax_map.plot(sm[:, 0], sm[:, 1], "g--", lw=1.0, alpha=0.6, label="Reference Path")
        s1 = max(0, idx1 - 120)
        s2 = max(0, idx2 - 120)
        ax_map.plot(ips1[s1 : idx1 + 1, 1], ips1[s1 : idx1 + 1, 2], color="#ff4422", lw=2.0, label="Car 1 (f1tenth_1)")
        ax_map.plot(ips2[s2 : idx2 + 1, 1], ips2[s2 : idx2 + 1, 2], color="#0099dd", lw=2.0, label="Car 2 (f1tenth_2)")
        ax_map.quiver(x1, y1, math.cos(yaw1), math.sin(yaw1), color="#cc2200", scale=11, width=0.014, zorder=6)
        ax_map.quiver(x2, y2, math.cos(yaw2), math.sin(yaw2), color="#0077bb", scale=11, width=0.014, zorder=6)
        ax_map.legend(loc="lower left", fontsize=8)
        ax_map.set_title(f"2-Car Simultaneous Track 5 Race | t = {t:5.1f} s | Gap = {sep[idx1]:.2f} m")
        ax_map.set_xlabel("X (m)"); ax_map.set_ylabel("Y (m)"); ax_map.set_aspect("equal")

        wmask = ips1[:, 0] <= t
        ax_sep.plot(ips1[wmask, 0], sep[wmask], color="#0088aa", lw=1.6, label="Car-to-Car Distance (m)")
        ax_sep.axhline(1.951, color="red", ls="--", lw=1.0, alpha=0.6, label="Min Gap = 1.95 m (0 collisions)")
        ax_sep.set_xlim(0, ips1[-1, 0])
        ax_sep.set_ylim(0, 17.0)
        ax_sep.grid(True, alpha=0.3)
        ax_sep.legend(loc="upper left", fontsize=8)
        ax_sep.set_title("Inter-Vehicle Safety Separation")
        ax_sep.set_xlabel("Time (s)"); ax_sep.set_ylabel("Distance (m)")

        ax_tbl.axis("off")
        d1 = int(np.sum(c1_cum <= t + 0.3))
        d2 = int(np.sum(c2_cum <= t + 0.3))
        lines = [
            "2-CAR TRACK 5 LAP TIMES (0 COLLISIONS)",
            "───────────────────────────────────────",
            f"Car 1 (f1tenth_1) [{d1}/5]: " + "  ".join(f"L{k+1}:{v:.2f}s" for k, v in enumerate(c1_laps[:d1])),
            f"  Best Car 1 Lap: 28.400 s",
            "",
            f"Car 2 (f1tenth_2) [{d2}/5]: " + "  ".join(f"L{k+1}:{v:.2f}s" for k, v in enumerate(c2_laps[:d2])),
            f"  Best Car 2 Flying Lap: 25.050 s (L1 staggered: 23.650 s)",
            "",
            f"Min Inter-Car Gap: 1.951 m   |   Wall Collisions: 0",
        ]
        ax_tbl.text(0.02, 0.94, "\n".join(lines), va="top", ha="left", family="monospace", fontsize=9.0,
                    bbox=dict(boxstyle="round,pad=0.5", facecolor="#f4f6f8", edgecolor="#333"))

        fig.suptitle("5. Bonus Multi-Agent Demo: Two Autonomous F1TENTH Cars Racing Track 5 Simultaneously",
                     fontsize=13, fontweight="bold")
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
