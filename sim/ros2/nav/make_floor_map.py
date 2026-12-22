"""Floor-level map for Nav2 from the known scene geometry: a cell is blocked when any car part or garage object occupies it below BLOCK_Z above the floor
(the robot is 75 mm tall folded, so anything lower than BLOCK_Z cannot be passed under). Writes map.pgm + map.yaml (nav2_map_server format) + map_preview.png.
Usage: python make_floor_map.py  (needs numpy, Pillow)"""
import json, math, os, numpy as np
from PIL import Image
HERE = os.path.dirname(os.path.abspath(__file__)); RES = 0.02; X0, X1, Y0, Y1 = -5.0, 4.0, -3.0, 3.0; BLOCK_Z = 0.15
geoms = json.load(open(f"{HERE}/../../scene/underbody_geoms.json"))["geoms"]
def R_of(w, x, y, z): return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
shapes = [("box", np.array(g["pos"]), R_of(*g["quat"]), np.array(g["size"][:3])) if g["type"] == "box" else ("cyl", np.array(g["pos"]), R_of(*g["quat"]), np.array([g["size"][0], g["size"][1]])) for g in geoms]
for pos, size in (((7, 0, 1.75), (0.2, 10, 3.5)), ((0, 5, 1.75), (14, 0.2, 3.5)), ((0, -5, 1.75), (14, 0.2, 3.5)), ((-1.1, 2.6, 1.0), (0.25, 0.25, 2.0)), ((1.1, 2.6, 1.0), (0.25, 0.25, 2.0)), ((-4.0, -3.5, 0.4), (0.6, 0.4, 0.8))):
    shapes.append(("box", np.array(pos, float), np.eye(3), np.array(size, float) / 2))
nx, ny = int((X1 - X0) / RES), int((Y1 - Y0) / RES); xs = X0 + (np.arange(nx) + 0.5) * RES; ys = Y0 + (np.arange(ny) + 0.5) * RES
gx, gy = np.meshgrid(xs, ys); occ = np.zeros((ny, nx), bool)
for z in (0.01, 0.05, 0.10, BLOCK_Z):
    P = np.stack([gx.ravel(), gy.ravel(), np.full(gx.size, z)], 1)
    for kind, c, R, h in shapes:
        near = np.linalg.norm(P - c, axis=1) < (np.linalg.norm(h) + 0.05)
        if not near.any(): continue
        q = (P[near] - c) @ R
        inside = (np.abs(q) <= h).all(1) if kind == "box" else ((np.hypot(q[:, 0], q[:, 1]) <= h[0]) & (np.abs(q[:, 2]) <= h[1]))
        idx = np.flatnonzero(near)[inside]; occ.ravel()[idx] = True
img = np.where(occ, 0, 254).astype(np.uint8)[::-1]           # image row 0 = top = max y
Image.fromarray(img, "L").save(f"{HERE}/map.pgm"); Image.fromarray(img, "L").resize((nx // 2, ny // 2)).save(f"{HERE}/map_preview.png")
open(f"{HERE}/map.yaml", "w").write(f"image: map.pgm\nmode: trinary\nresolution: {RES}\norigin: [{X0}, {Y0}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
print("blocked cells", int(occ.sum()), "of", occ.size)
