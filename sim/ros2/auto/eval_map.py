"""Scores the robot's map (/out/map_layers.npz from mapper_node) against the truth, which the robot never sees. Truth traversability of a cell centre = no underbody shape within the robot's height band (floor to robot top + margin) in a footprint-sized box around it (odom -> world offset = start pose).
python3 eval_map.py MAP_LAYERS.npz OUT.json [PNG]"""
import os, sys, json, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../arm")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_world as W, sensors as S
START = (-2.8, 0.0)
def truth_blocked(org, res, n, half=(0.05, 0.05)):
    """True where the cell (inflated by `half` m) contains a shape inside the robot band z in [0.0, BASE_Z + ROBOT_TOP + CLEAR_MARGIN]"""
    ii, jj = np.meshgrid(np.arange(n[0]), np.arange(n[1]), indexing="ij"); cx = org[0] + (ii + 0.5) * res + START[0]; cy = org[1] + (jj + 0.5) * res + START[1]; blocked = np.zeros(n, bool); zmax = S.BASE_Z + S.ROBOT_TOP + S.CLEAR_MARGIN
    offs = [(dx, dy, z) for dx in (-half[0], 0, half[0]) for dy in (-half[1], 0, half[1]) for z in np.arange(0.01, zmax + 1e-9, 0.01)]
    for kind, c, R, h, nm in W.world_shapes():
        if nm == "floor": continue
        if c[2] - np.linalg.norm(h) > zmax or c[2] + np.linalg.norm(h) < 0: continue
        for dx, dy, z in offs:
            P = np.stack([cx + dx, cy + dy, np.full_like(cx, z)], -1).reshape(-1, 3) - c; q = P @ R           # = R.T @ p for each row
            if kind == "box": inside = (np.abs(q) <= h).all(1)
            else: inside = (np.hypot(q[:, 0], q[:, 1]) <= h[0]) & (np.abs(q[:, 2]) <= h[1])
            blocked |= inside.reshape(n)
    return blocked
if __name__ == "__main__":
    d = np.load(sys.argv[1]); org, res = d["org"], float(d["res"]); n = np.array(d["blocked"].shape); tb = truth_blocked(org, res, n)
    occ = d["blocked"]; free = d["passable"]; known = occ | free
    # only score the area that matters: under or near the car (world x -2.6..2.4, |y| < 1.2)
    ii, jj = np.meshgrid(np.arange(n[0]), np.arange(n[1]), indexing="ij"); wx = org[0] + (ii + 0.5) * res + START[0]; wy = org[1] + (jj + 0.5) * res + START[1]; roi = (wx > -2.6) & (wx < 2.4) & (np.abs(wy) < 1.2)
    r = {"cells_in_roi": int(roi.sum()), "known_share": float((known & roi).sum() / roi.sum()), "truth_blocked_share": float((tb & roi).sum() / roi.sum()),
         "free_marked_but_truth_blocked_cells": int((free & ~occ & tb & roi).sum()), "free_cells": int((free & ~occ & roi).sum()), "blocked_marked_but_truth_free_cells": int((occ & ~tb & roi).sum()), "blocked_cells": int((occ & roi).sum()),
         "swept_but_truth_blocked_cells": int((d["swept"] & tb & roi).sum())}
    r["unsafe_free_share"] = r["free_marked_but_truth_blocked_cells"] / max(r["free_cells"], 1); json.dump(r, open(sys.argv[2], "w"), indent=1); print(json.dumps(r, indent=1))
    if len(sys.argv) > 3:
        from PIL import Image
        img = np.zeros(tuple(n) + (3,), np.uint8); img[:] = (40, 40, 40); img[tb] = (120, 40, 40); img[free & ~occ] = (40, 140, 60); img[free & ~occ & tb] = (255, 200, 0); img[occ & ~tb] = (60, 90, 200); img[occ & tb] = (200, 80, 200); img[d["swept"]] = (240, 240, 240)
        Image.fromarray(np.flipud(img.transpose(1, 0, 2))).resize((n[0] * 4, n[1] * 4), Image.NEAREST).save(sys.argv[3])
