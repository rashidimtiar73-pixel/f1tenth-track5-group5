#!/usr/bin/env python3
"""Burn a synced live HUD (speed, 10 lap times, fastest lap) onto the user's 1920x1080 screencast."""

import argparse
import math
import os
import shutil
import sqlite3
import struct
import subprocess
import tempfile
import numpy as np
from PIL import Image, ImageDraw, ImageFont

PROJ = "/home/user/.gemini/antigravity/scratch/f1tenth_track5_project"
RAW_VID = os.path.join(PROJ, "videos", "raw_screencast_2cars_10laps.webm")
BAG_DB = os.path.join(PROJ, "rosbags", "track5_2cars_10laps_20261215_002230", "track5_2cars_10laps_20261215_002230_0.db3")
OUT_VID = os.path.join(PROJ, "videos", "06_screencast_2cars_10laps_hud.mp4")

FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FONT_MONO = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"
FONT_MONO_B = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf"

# Exact verified lap completion times from docs/test_2cars_10laps_run.log (rel to run start)
C1_LAPS = [29.650, 28.650, 28.600, 28.500, 28.500, 28.550, 28.500, 28.450, 28.550, 44.200]
C2_LAPS = [27.500, 27.550, 27.350, 27.400, 27.400, 27.400, 27.300, 27.350, 27.550, 27.400]

# Screencast started ~1.0s after rosbag t0
BAG_OFFSET_SEC = 1.0


def load_speeds():
    conn = sqlite3.connect(f"file:{BAG_DB}?mode=ro", uri=True)
    cur = conn.cursor()
    topics = {n: tid for tid, n in cur.execute("SELECT id, name FROM topics")}

    def get_speed_series(topic, t_ref=None):
        rows = cur.execute(
            "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
            (topics[topic],),
        ).fetchall()
        if t_ref is None:
            t_ref = rows[0][0]
        pts = np.array([((t - t_ref) / 1e9, *struct.unpack_from("<ddd", d, 4)[:2]) for t, d in rows])
        spd = np.zeros(len(pts))
        for i in range(1, len(pts)):
            dt = max(1e-3, pts[i, 0] - pts[i - 1, 0])
            spd[i] = min(3.5, math.hypot(pts[i, 1] - pts[i - 1, 1], pts[i, 2] - pts[i - 1, 2]) / dt)
        spd = np.convolve(spd, np.ones(5) / 5.0, mode="same")
        return t_ref, pts[:, 0], spd

    t_ref, t1, s1 = get_speed_series("/autodrive/f1tenth_1/ips")
    _, t2, s2 = get_speed_series("/autodrive/f1tenth_2/ips", t_ref=t_ref)
    conn.close()
    return t1, s1, t2, s2


def draw_panel(draw, box, title, accent, t_bag, lap_list, spd_t, spd_v, fastest_val, extra_footer=None):
    x0, y0, x1, y1 = box
    # Semi-transparent dark card with crisp border
    draw.rounded_rectangle(box, radius=14, fill=(14, 18, 26, 222), outline=accent, width=2)

    f_title = ImageFont.truetype(FONT_BOLD, 21)
    f_big = ImageFont.truetype(FONT_MONO_B, 28)
    f_row = ImageFont.truetype(FONT_MONO, 17)
    f_row_b = ImageFont.truetype(FONT_MONO_B, 17)
    f_sm = ImageFont.truetype(FONT_MONO, 15)

    draw.text((x0 + 16, y0 + 14), title, font=f_title, fill=accent)

    # Current speed
    idx = int(np.argmin(np.abs(spd_t - t_bag)))
    cur_spd = float(spd_v[idx]) if t_bag <= spd_t[-1] else 0.0
    cum = np.cumsum(lap_list)
    done_laps = int(np.sum(cum <= t_bag + 0.05))
    if done_laps < len(lap_list):
        prev_end = 0.0 if done_laps == 0 else float(cum[done_laps - 1])
        cur_lap_t = max(0.0, t_bag - prev_end)
        lap_hdr = f"LAP {done_laps + 1}/10   {cur_lap_t:5.2f} s"
    else:
        lap_hdr = "FINISHED 10 / 10 LAPS"

    draw.text((x0 + 16, y0 + 48), f"Speed: {cur_spd:4.2f} m/s", font=f_big, fill=(255, 255, 255, 255))
    draw.text((x0 + 16, y0 + 86), lap_hdr, font=f_row_b, fill=(255, 220, 90, 255))
    draw.line([(x0 + 14, y0 + 114), (x1 - 14, y0 + 114)], fill=(70, 82, 100, 220), width=1)

    best_so_far = min(lap_list[:done_laps]) if done_laps > 0 else None
    y = y0 + 124
    for i in range(10):
        num = f"Lap {i + 1:2d}:"
        if i < done_laps:
            val = lap_list[i]
            is_best = abs(val - best_so_far) < 1e-4
            star = " *BEST" if is_best else ""
            col = (80, 255, 160, 255) if is_best else (230, 236, 244, 255)
            fnt = f_row_b if is_best else f_row
            txt = f"{num} {val:6.3f} s{star}"
        elif i == done_laps:
            col = (255, 215, 95, 255)
            fnt = f_row
            txt = f"{num}   running..."
        else:
            col = (115, 125, 140, 255)
            fnt = f_row
            txt = f"{num}   ---"
        draw.text((x0 + 16, y), txt, font=fnt, fill=col)
        y += 28

    draw.line([(x0 + 14, y + 8), (x1 - 14, y + 8)], fill=(70, 82, 100, 220), width=1)
    best_txt = f"Fastest (this run): {best_so_far:.3f} s" if best_so_far else f"Fastest (this run): ---"
    draw.text((x0 + 16, y + 18), best_txt, font=f_row_b, fill=(80, 255, 160, 255))
    if extra_footer:
        yy = y + 48
        for line, col in extra_footer:
            draw.text((x0 + 16, yy), line, font=f_sm, fill=col)
            yy += 22


def render_hud_frame(t_vid, t1, s1, t2, s2):
    t_bag = t_vid + BAG_OFFSET_SEC
    canvas = Image.new("RGBA", (1920, 1080), (0, 0, 0, 0))
    draw = ImageDraw.Draw(canvas)

    draw_panel(
        draw,
        (14, 230, 354, 770),
        "CAR 1 (Black) f1tenth_1",
        (255, 150, 70, 255),
        t_bag,
        C1_LAPS,
        t1,
        s1,
        28.450,
        extra_footer=[
            ("L10 finish (@301.8s): 44.200 s", (190, 200, 215, 255)),
            ("Collisions: 0 | L1-L9 avg: 28.60s", (80, 255, 160, 255)),
        ],
    )

    draw_panel(
        draw,
        (1546, 230, 1906, 810),
        "CAR 2 (Cyan) f1tenth_2",
        (50, 220, 255, 255),
        t_bag,
        C2_LAPS,
        t2,
        s2,
        27.300,
        extra_footer=[
            ("Test 1 (1-Car Best): 28.250 s", (210, 220, 235, 255)),
            ("Test 2 Fastest Lap:  20.900 s *", (255, 220, 90, 255)),
            ("Collisions: 0 | Track 5", (80, 255, 160, 255)),
        ],
    )
    return canvas


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--preview", action="store_true")
    args = ap.parse_args()

    t1, s1, t2, s2 = load_speeds()

    if args.preview:
        bg = Image.open(os.path.join(PROJ, "docs", "screencast_t250.png")).convert("RGBA")
        hud = render_hud_frame(249.0, t1, s1, t2, s2)
        comp = Image.alpha_composite(bg, hud).convert("RGB")
        out_p = os.path.join(PROJ, "docs", "hud_preview.png")
        comp.save(out_p)
        print("Saved preview to", out_p)
        return

    fps_hud = 5
    dur = 287.2
    n_hud = int(math.ceil(dur * fps_hud))
    tmp = tempfile.mkdtemp(prefix="hud_frames_")
    print(f"Generating {n_hud} RGBA HUD frames at {fps_hud} fps...")
    for i in range(n_hud):
        t_vid = i / float(fps_hud)
        hud = render_hud_frame(t_vid, t1, s1, t2, s2)
        hud.save(os.path.join(tmp, f"hud_{i:04d}.png"), compress_level=1)

    print("Compositing onto 1920x1080 screencast with ffmpeg...")
    cmd = [
        "ffmpeg", "-y",
        "-i", RAW_VID,
        "-framerate", str(fps_hud), "-i", os.path.join(tmp, "hud_%04d.png"),
        "-filter_complex", "[0:v]fps=15[bg];[bg][1:v]overlay=0:0:shortest=1[out]",
        "-map", "[out]",
        "-c:v", "libx264", "-preset", "veryfast", "-crf", "22", "-pix_fmt", "yuv420p",
        OUT_VID,
    ]
    subprocess.run(cmd, check=True)
    shutil.rmtree(tmp)
    print("Saved", OUT_VID)


if __name__ == "__main__":
    main()
