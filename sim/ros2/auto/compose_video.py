"""Composes the demo video from an Isaac autonomous run (RUN_DIR has vid_frames/, snap/, mission_path.csv):
 left: top-down plan view = the map the robot has built so far (green passable, red blocked, dark unknown) with the car's underbody footprint drawn for the viewer only (the robot does not know it), the robot's ESTIMATED pose (cyan) and its TRUE pose (white), the forward ToF cones and the path;
 right: chase camera (Isaac) and the up camera; bottom: stage of the mission and numbers.
python3 compose_video.py RUN_DIR OUT_FRAMES_DIR   (needs arm_world on PYTHONPATH)   then: ffmpeg -framerate 25 -i OUT/f_%05d.png -c:v libx264 -pix_fmt yuv420p out.mp4"""
import os, sys, glob, csv, math, numpy as np
from PIL import Image, ImageDraw, ImageFont
import arm_world as W
run, outd = sys.argv[1], sys.argv[2]; os.makedirs(outd, exist_ok=True)
def font(n):
    try: return ImageFont.load_default(size=n)
    except Exception: return ImageFont.load_default()
F, FS, FB = font(17), font(14), font(26)
rows = list(csv.DictReader(open(f"{run}/mission_path.csv"))); col = lambda k: np.array([float(r[k]) for r in rows])
T, GX, GY, GP, EX, EY, EP = (col(k) for k in ("t", "gt_x", "gt_y", "gt_yaw", "est_x", "est_y", "est_yaw")); EX = EX - 2.8; PH = [r["phase"] for r in rows]
SX = 2.8                                                                 # map (odom) frame -> world: x - SX (the robot starts at world x = -2.8)
snaps = sorted(glob.glob(f"{run}/snap/s_*.npz")); ST = np.array([int(os.path.basename(s)[2:-4]) for s in snaps]); keep = ST <= T[-1] + 5; snaps = [s for s, k in zip(snaps, keep) if k]; ST = ST[keep]
av = {nm: sorted(int(os.path.basename(f).rsplit("_", 1)[1][:-4]) for f in glob.glob(f"{run}/vid_frames/{nm}_??????.jpg")) for nm in ("chase", "up_camera_front")}
times = [t for t in av["chase"] if t / 10 <= T[-1]]                                # tenths of a second of sim time, one frame each
RES, ORGX, ORGY = 0.05, -1.5, -3.0; X0, X1, Y0, Y1 = -3.4, 3.2, -2.0, 2.0; PXM = 120.0; MW, MH = int((X1 - X0) * PXM), int((Y1 - Y0) * PXM)      # plan view: 792 x 480
def hull(P):
    P = sorted(map(tuple, P)); cr = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]); lo = []; up = []
    for p in P:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], p) <= 0: lo.pop()
        lo.append(p)
    for p in reversed(P):
        while len(up) >= 2 and cr(up[-2], up[-1], p) <= 0: up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]
FOOT = []                                                                # (polygon in world xy, is_tyre)
for kind, c, R, h, nm in W.world_shapes():
    if nm == "floor" or c[2] - np.linalg.norm(h) > 0.45 and not ("wheel" in nm or "tyre" in nm): continue
    if "wall" in nm or "post" in nm or "toolbox" in nm: continue
    if kind == "box": pts = [R @ np.array([a * h[0], b * h[1], k * h[2]]) + c for a in (-1, 1) for b in (-1, 1) for k in (-1, 1)]
    else: pts = [R @ np.array([h[0] * math.cos(a), h[0] * math.sin(a), k * h[1]]) + c for a in np.linspace(0, 2 * math.pi, 24, endpoint=False) for k in (-1, 1)]
    FOOT.append(([(p[0], p[1]) for p in hull([(q[0], q[1]) for q in pts])], "wheel" in nm or "tyre" in nm))
W2P = lambda x, y: ((x - X0) * PXM, (Y1 - y) * PXM)
def poly(c, s, pts, x, y, p): return [W2P(x + math.cos(p) * u - math.sin(p) * v, y + math.sin(p) * u + math.cos(p) * v) for u, v in pts]
BODY = [(0.30, 0.19), (0.30, -0.19), (-0.30, -0.19), (-0.30, 0.19)]
def plan(t, n):
    img = np.zeros((MH, MW, 3), np.uint8); img[:] = (24, 24, 30); k = np.searchsorted(ST, t / 10, side="right") - 1
    if k >= 0:
        d = np.load(snaps[k]); bl, pa = d["blocked"], d["passable"]; im = np.zeros(bl.shape + (3,), np.uint8); im[:] = (24, 24, 30); im[pa] = (46, 120, 80); im[bl] = (215, 70, 55)
        xs = X0 + (np.arange(MW) + 0.5) / PXM + SX; ys = Y1 - (np.arange(MH) + 0.5) / PXM; ii = np.clip(np.floor((xs - ORGX) / RES).astype(int), 0, bl.shape[0] - 1); jj = np.clip(np.floor((ys - ORGY) / RES).astype(int), 0, bl.shape[1] - 1)
        img = im[np.ix_(ii, jj)].transpose(1, 0, 2).copy()
    im_ = Image.fromarray(img).convert("RGBA"); ov = Image.new("RGBA", im_.size, (0, 0, 0, 0)); dr = ImageDraw.Draw(ov)
    for pg, tyre in FOOT:
        P = [W2P(a, b) for a, b in pg]
        if tyre: dr.polygon(P, outline=(255, 255, 255, 190), fill=(255, 255, 255, 45))
        else: dr.polygon(P, outline=(170, 190, 255, 70))
    nn = max(np.searchsorted(T, t / 10, side="right"), 1); i = nn - 1
    if nn > 2: dr.line([W2P(a, b) for a, b in zip(EX[:nn:2], EY[:nn:2])], fill=(255, 255, 255, 120), width=1)
    ex, ey, ep = EX[i], EY[i], EP[i]; gx, gy, gp = GX[i], GY[i], GP[i]
    for off in (0.0, math.radians(40), -math.radians(40)):                  # the three forward ToF cones (45 degrees wide, 1 m range)
        a0 = ep + off; sx_, sy_ = ex + 0.30 * math.cos(ep), ey + 0.30 * math.sin(ep); pts = [W2P(sx_, sy_)] + [W2P(sx_ + 1.0 * math.cos(a0 + q), sy_ + 1.0 * math.sin(a0 + q)) for q in np.linspace(-0.39, 0.39, 8)]; dr.polygon(pts, fill=(255, 220, 80, 28))
    dr.polygon(poly(0, 0, BODY, gx, gy, gp), outline=(255, 255, 255, 255), width=2); dr.polygon(poly(0, 0, BODY, ex, ey, ep), outline=(60, 210, 255, 255), width=3); dr.line([W2P(ex, ey), W2P(ex + 0.4 * math.cos(ep), ey + 0.4 * math.sin(ep))], fill=(60, 210, 255, 255), width=3)
    im_ = Image.alpha_composite(im_, ov).convert("RGB"); d2 = ImageDraw.Draw(im_)
    d2.text((W2P(-1.9, 1.75)[0], 4), "", font=FS); return im_, math.hypot(ex - gx, ey - gy), i
def cam(name, t, size):
    a = av[name]; k = np.searchsorted(a, t, side="right") - 1
    if k < 0: return Image.new("RGB", size, (20, 20, 20))
    im = Image.open(f"{run}/vid_frames/{name}_{a[k]:06d}.jpg").convert("RGB"); w, h = im.size; hh = int(w * size[1] / size[0]); y0 = max((h - hh) // 2, 0); return im.crop((0, y0, w, y0 + hh)).resize(size)
STAGES = [("wait", "Look around"), ("scan0", "Look around"), ("enter", "Drive in under the car"), ("explore", "Explore: build the map"), ("sweep", "Sweep the lanes")]
ORDER = ["Look around", "Drive in under the car", "Explore: build the map", "Sweep the lanes"]; STG = dict(STAGES)
dist = np.concatenate([[0], np.cumsum(np.hypot(np.diff(EX), np.diff(EY)))])
def label(dr, xy, text, w): dr.rectangle([xy[0], xy[1], xy[0] + w, xy[1] + 24], fill=(0, 0, 0)); dr.text((xy[0] + 8, xy[1] + 3), text, fill=(255, 255, 255), font=F)
for n, t in enumerate(times):
    pim, err, i = plan(t, n); cv = Image.new("RGB", (1280, 720), (10, 10, 14)); dr = ImageDraw.Draw(cv)
    dr.rectangle([0, 0, 1280, 40], fill=(0, 0, 0)); dr.text((12, 7), "Underbody inspection robot: building its own map and sweeping under a car (Isaac Sim)", fill=(255, 255, 255), font=font(21)); dr.text((1130, 9), f"t = {t / 10:6.0f} s", fill=(255, 255, 255), font=F)
    cv.paste(pim, (0, 64)); label(dr, (0, 40), "Top-down plan: the map the robot has built so far", MW)
    cv.paste(cam("chase", t, (480, 270)), (800, 64)); label(dr, (800, 40), "Chase camera: robot driving under the car", 480)
    cv.paste(cam("up_camera_front", t, (480, 270)), (800, 358)); label(dr, (800, 334), "Up camera: what the robot sees of the underbody", 480)
    ph = STG.get(PH[i], PH[i]); y = 560
    for s_ in ORDER:
        on = s_ == ph; dr.ellipse([14, y + 4, 28, y + 18], fill=(60, 210, 255) if on else (70, 70, 80)); dr.text((38, y), s_, fill=(255, 255, 255) if on else (130, 130, 140), font=F); y += 28
    dr.text((300, 548), f"Distance driven: {dist[i]:5.1f} m", fill=(255, 255, 255), font=F); dr.text((300, 578), f"Position error (cyan vs white): {err * 100:4.0f} cm", fill=(255, 255, 255), font=F)
    dr.text((300, 620), "Cyan: where the robot thinks it is   White: where it really is", fill=(200, 200, 210), font=FS); dr.text((300, 640), "Yellow cones: forward ToF sensors   White-filled: wheels / spare tyre", fill=(200, 200, 210), font=FS)
    dr.text((300, 660), "Faint blue outline: car underbody (shown for you only, not known to the robot)", fill=(200, 200, 210), font=FS); dr.text((300, 680), "Green: free   Red: obstacle   Dark: not yet seen", fill=(200, 200, 210), font=FS)
    cv.save(f"{outd}/f_{n:05d}.png")
print("frames", len(times))
