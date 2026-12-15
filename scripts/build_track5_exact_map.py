#!/usr/bin/env python3
"""Build crisp, artifact-free Track5_ExactMap.{pgm,yaml} and walled variants from Track5_F1Tenth.fbx."""

import os
import re
import yaml
import numpy as np
from PIL import Image
from collections import deque
from scipy.ndimage import binary_dilation

FBX = "/home/user/AutoDRIVE/Assets/My Maps/Track5_F1Tenth.fbx"
PROJ = "/home/user/.gemini/antigravity/scratch/f1tenth_track5_project"
RES = 0.05
OX, OY = -6.5, -10.0
W, H = 260, 400


def parse_fbx_mesh(fbx_path, geom_id="12339260160"):
    verts, poly_idx = [], []
    in_geom = in_v = in_p = False
    with open(fbx_path, "r", errors="ignore") as f:
        for line in f:
            if f"Geometry: {geom_id}" in line:
                in_geom = True
            elif in_geom and "Vertices:" in line:
                in_v = True
                verts.extend(float(x) for x in re.findall(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", line.split("{", 1)[1]))
            elif in_v:
                if "}" in line:
                    verts.extend(float(x) for x in re.findall(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", line.split("}", 1)[0]))
                    in_v = False
                else:
                    verts.extend(float(x) for x in re.findall(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", line))
            elif in_geom and "PolygonVertexIndex:" in line:
                in_p = True
                poly_idx.extend(int(x) for x in re.findall(r"[-+]?\d+", line.split("{", 1)[1]))
            elif in_p:
                if "}" in line:
                    poly_idx.extend(int(x) for x in re.findall(r"[-+]?\d+", line.split("}", 1)[0]))
                    break
                poly_idx.extend(int(x) for x in re.findall(r"[-+]?\d+", line))
    pts = np.array(verts, dtype=np.float64).reshape(-1, 3) / 100.0
    # Convert FBX -> ROS (ROS_x = +FBX_Z, ROS_y = +FBX_X)
    ros_pts = np.column_stack([pts[:, 2], pts[:, 0], pts[:, 1]])
    return ros_pts, poly_idx


def main():
    pts, poly_idx = parse_fbx_mesh(FBX)
    occ = np.zeros((H, W), dtype=bool)

    # Extract polygon edges at collider mid-height (0.02..0.48m) and rasterize solid walls
    poly = []
    edges = []
    for idx in poly_idx:
        if idx < 0:
            poly.append(-idx - 1)
            for k in range(len(poly)):
                i0, i1 = poly[k], poly[(k + 1) % len(poly)]
                if 0.02 <= pts[i0, 2] <= 0.48 or 0.02 <= pts[i1, 2] <= 0.48:
                    edges.append((pts[i0, :2], pts[i1, :2]))
            poly = []
        else:
            poly.append(idx)

    # Vectorized edge interpolation (5 steps per edge, edges are ~0.05..0.3m)
    p0 = np.array([e[0] for e in edges])
    p1 = np.array([e[1] for e in edges])
    for u in (0.0, 0.25, 0.5, 0.75, 1.0):
        px = p0[:, 0] + u * (p1[:, 0] - p0[:, 0])
        py = p0[:, 1] + u * (p1[:, 1] - p0[:, 1])
        c = np.round((px - OX) / RES).astype(int)
        r = np.round(H - 1 - (py - OY) / RES).astype(int)
        m = (r >= 0) & (r < H) & (c >= 0) & (c < W)
        occ[r[m], c[m]] = True

    # Seal tiny 1px pinholes without over-thickening walls
    wall = binary_dilation(occ, structure=np.ones((2, 2), dtype=bool))

    # Flood-fill drivable interior starting at verified start straight (0.0, 7.66)
    sc = int(round((0.0 - OX) / RES))
    sr = int(round(H - 1 - (7.66 - OY) / RES))
    assert not wall[sr, sc], f"Seed pixel ({sr},{sc}) hit wall!"
    free = np.zeros((H, W), dtype=bool)
    q = deque([(sr, sc)])
    free[sr, sc] = True
    while q:
        r, c = q.popleft()
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < H and 0 <= nc < W and not wall[nr, nc] and not free[nr, nc]:
                free[nr, nc] = True
                q.append((nr, nc))

    grid = np.full((H, W), 205, dtype=np.uint8)
    grid[free] = 254
    grid[wall] = 0

    maps_dir = os.path.join(PROJ, "maps")
    Image.fromarray(grid).save(os.path.join(maps_dir, "Track5_ExactMap.pgm"))
    meta = {
        "image": "Track5_ExactMap.pgm",
        "mode": "trinary",
        "resolution": RES,
        "origin": [OX, OY, 0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.25,
    }
    with open(os.path.join(maps_dir, "Track5_ExactMap.yaml"), "w") as f:
        yaml.safe_dump(meta, f, sort_keys=False)

    # Also save crisp Track5_ExactMap_clean_walled (start/finish barrier at x=0.0, y=7.66 + center divider)
    walled = grid.copy()
    # Virtual start/finish wall at x=0.0 across y=[6.5, 9.0]
    cx0 = int(round((0.0 - OX) / RES))
    for wy in np.arange(6.4, 9.1, 0.02):
        ry = int(round(H - 1 - (wy - OY) / RES))
        for dc in (-1, 0, 1):
            if 0 <= ry < H and 0 <= cx0 + dc < W:
                walled[ry, cx0 + dc] = 0
    # Seal inner C-island opening (x=2.35, y=[1.9, 4.5]) for clean planning
    cx_c = int(round((2.35 - OX) / RES))
    for wy in np.arange(1.85, 4.55, 0.02):
        ry = int(round(H - 1 - (wy - OY) / RES))
        for dc in (-1, 0, 1):
            if 0 <= ry < H and 0 <= cx_c + dc < W:
                walled[ry, cx_c + dc] = 0
    for out_name in ("Track5_ExactMap_walled", "Track5_ExactMap_clean_walled"):
        Image.fromarray(walled).save(os.path.join(maps_dir, f"{out_name}.pgm"))
        m2 = dict(meta)
        m2["image"] = f"{out_name}.pgm"
        with open(os.path.join(maps_dir, f"{out_name}.yaml"), "w") as f:
            yaml.safe_dump(m2, f, sort_keys=False)

    print(f"Saved crisp Track5_ExactMap ({W}x{H}), free px={free.sum()}, wall px={wall.sum()}")


if __name__ == "__main__":
    main()
